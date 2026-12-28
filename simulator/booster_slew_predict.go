package simulator

import (
	"log"
	"math"
	"slices"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

// -----------------------------------------------------------------------------
// Actuator-lag predictor for the boostback horizontal cutoff.
//
// Replaces the fixed +140 m/s proof-of-concept (see the old
// boostbackSlewDVxHack, now removed) with a real forward simulation of the
// attitude slew guidance is about to command. The +140 hack confirmed the
// mechanism; a long (12-20 s), full-slew prediction confirmed WHY a single
// constant could not track it (the actuator-lag Δv depends on how far the
// turn is and how the throttle gate reacts to that, both of which evolve
// through the burn) but also turned out to only be trustworthy for its own
// first ~2-3 seconds — validateSlewCheckpoints measured attitudeErr going
// from 1.2° at +2s to 157.9° at +12s on seed 1, i.e. the forward simulation
// itself (not just the real closed loop) diverges from what actually
// happens well before a 12-20 s horizon completes.
//
// That is not a reason to distrust the approach — it is the standard
// justification for a receding-horizon predictor. The OPERATIONAL predictor
// (predictImpactAfterSlew) therefore only looks slewOperatingHorizon ahead
// and replans every slewPredictionInterval from the real, current state, so
// it never has to rely on the part of its own forecast that is not yet
// validated. The long-horizon run survives separately as a DIAGNOSTIC mode
// (predictSlewDiagnostic) whose only job is finding where and why the
// forward simulation itself first departs from reality — see
// validateSlewCheckpoints for the control-chain breakdown that narrows that
// down (attitude error → gimbal command → gimbal actual → torque → alpha →
// omega), rather than just the final divergence.
// -----------------------------------------------------------------------------

const (
	// Shared by boostbackThrottle and its forward model.
	boostbackThrottleLimit = 0.60

	// slewPredictStep — dtPred, the predictor's own integration step, s.
	// VehicleAttitude.Update further subdivides this internally (≤0.01 s
	// per its own rule) for the rotational integration; this is only the
	// step at which the translational state (position/velocity/mass) and
	// the alignment-gated throttle are refreshed.
	slewPredictStep = 0.05

	// slewOperatingHorizon — how far ahead the OPERATIONAL predictor (the
	// one boostbackHorizontalVelocityToGain actually acts on) looks, s.
	// Chosen from validateSlewCheckpoints' own numbers: attitudeErr was
	// still ~1° at +2s and already 15-48° by +4-6s on seed 1, so this stays
	// inside the window the forward simulation has actually been shown to
	// track, rather than trusting it out to where it demonstrably does not.
	slewOperatingHorizon = 2.5

	// slewDiagnosticHorizon — the long forecast, kept ONLY for
	// predictSlewDiagnostic. Does not drive any guidance decision.
	slewDiagnosticHorizon = 20.0

	// slewAlignedAngleDeg, slewAlignedOmegaDeg — used only in diagnostic
	// mode to report how close the (long, untrusted-past-a-few-seconds)
	// forecast came to actually finishing the turn. The operational,
	// receding-horizon predictor does not need this at all: it never tries
	// to see the maneuver through to the end, only "where do things stand
	// slewOperatingHorizon from now if this continues."
	slewAlignedAngleDeg = 2.0
	slewAlignedOmegaDeg = 1.0

	// slewPredictionInterval — how often the OPERATIONAL predictor re-runs,
	// s of model time (20 Hz). Cheap at this horizon (2.5/0.05 = 50
	// substeps), so replanning this often costs little and keeps guidance
	// working from state that is at most one interval stale.
	slewPredictionInterval = 0.05

	// slewDiagnosticInterval — how often the long-horizon diagnostic
	// re-runs, s. Far less often than the operational predictor: it exists
	// to characterize where the forward simulation departs from reality,
	// not to drive any decision, and each run costs slewDiagnosticHorizon/
	// slewPredictStep = 400 substeps.
	slewDiagnosticInterval = 2.0
)

// slewCheckpointOffsets — how far into a predicted slew to snapshot state,
// s. Used only by the diagnostic predictor; the operational one does not
// record checkpoints (see predictPostSlewState's checkpointOffsets param).
var slewCheckpointOffsets = []float64{2, 4, 6, 8, 12}

// boostbackSlewResult is the state the predictor reaches at the end of its
// horizon (or earlier, if the diagnostic alignment criterion is met), plus
// how it got there.
type boostbackSlewResult struct {
	Position physics.Vec3
	Velocity physics.Vec3
	Mass     float64
	SlewTime float64
	Aligned  bool

	InitialErrorDeg    float64 // thrust-vs-target angle before any integration
	FinalErrorDeg      float64 // same angle where the loop stopped
	FinalOmegaErrorDeg float64 // |omega| where the loop stopped, °/s
}

// slewCheckpoint is a snapshot the DIAGNOSTIC predictor recorded at a fixed
// offset into its own forward simulation, kept around so that once the REAL
// flight reaches that same model time, validateSlewCheckpoints can compare
// the full predicted control chain against actual and report the first link
// where they diverge, not just the final state.
type slewCheckpoint struct {
	TargetElapsed float64
	Offset        float64

	Position    physics.Vec3
	Velocity    physics.Vec3
	Mass        float64
	Orientation physics.Quaternion
	Omega       physics.Vec3

	// Control-chain snapshot, all from the predictor's own cloned state at
	// this offset — see validateSlewCheckpoints for what each is compared
	// against on the real side.
	AttitudeErrDeg  float64 // thrust-vs-target angle
	CommandPitchDeg float64 // PD law's output before gimbal-rate limiting
	GimbalPitchDeg  float64 // actual gimbal deflection after rate limiting
	TorqueNorm      float64 // achieved control torque, N·m
	AlphaDeg        float64 // |angular acceleration| from Inertia+torque, °/s²
	Throttle        float64
	EngineCount     int
}

// predictPostSlewState forward-simulates "guidance commits to targetDir
// right now" using the SAME attitude dynamics as the real flight
// (VehicleAttitude.Update on a cloned attitude, not a second hand-rolled
// integrator), plus a simplified translational/mass propagation.
//
// checkpointOffsets may be nil (the operational caller has no use for them
// and skipping them is free); when non-nil, a snapshot is recorded each time
// elapsed crosses one of them — see slewCheckpoint.
//
// Deliberately does NOT call boostbackThrottleBreakdown, boostbackAccelCommand
// or anything that reads boostbackHandoverErrors' per-tick cache: those are
// pure functions of the REAL current nav, and calling them with a synthetic
// future nav here would (a) silently return today's cached answer instead of
// evolving with the prediction, since the cache key is keyed on b.elapsed
// alone, and (b) overwrite that real cache out from under the guidance call
// this same tick is also making. The alignment-throttle gate is reimplemented
// standalone below (boostbackAlignmentThrottle) for exactly this reason, and
// deliberately left AT WHATEVER SETTING THE REAL LOOP USES: this predictor
// must simulate the machine that actually exists, gate included — a
// predictor that throttles differently from reality would converge more
// prettily and predict a different vehicle.
//
// What IS carried over from the real booster, by cloning the whole
// VehicleAttitude value rather than rebuilding one: the PD law's own state
// (it is stateless — kp·err−kd·ω, no integrator — so there is nothing extra
// to lose there), gimbal actuator position AND rate-limit history
// (GimbalPitch/Yaw/Roll, EngineGimbal — explicitly deep-copied since the
// slice would otherwise alias the real one), and the initial state estimate. What is
// NOT carried over, and frozen instead for the run's whole horizon: engine
// group composition (commissioned indices), mass-layout fractions,
// atmosphere/dynamic pressure/Mach, and referenceAngularAccel — see the
// simplification list below for why each is defensible at this horizon.
//
// Known simplifications, all defensible at an 85-100 km, 2.5-20 s horizon:
//   - Atmosphere/dynamic pressure/Mach are frozen at the CURRENT tick's
//     values. Aero torque there is already 2-3 orders of magnitude below TVC
//     torque (see logFlipTorqueBudget's tau_aero column).
//   - Mass-layout FRACTIONS (center of mass, gimbal arm, propellant length)
//     are frozen at their current values; only the scalar mass shrinks as
//     propellant burns.
//   - The requested throttle magnitude (before the alignment gate) is a flat
//     1.0 throughout — i.e. "ask for whatever's available." The real
//     vertical law tapers this in its final second or two as vy approaches
//     zero; a second-order refinement this predictor does not need for the
//     SLEW it is aimed at.
//   - Engine group composition (which indices are commissioned) is frozen at
//     its current value for the run.
func (b *Booster) predictPostSlewState(nav orbit.NavState, targetDir physics.Vec3,
	horizon float64, checkpointOffsets []float64,
) (boostbackSlewResult, []slewCheckpoint) {
	sim := b.attitude
	sim.EngineGimbal = slices.Clone(b.attitude.EngineGimbal)
	if fins := sim.Surfaces; fins != nil {
		cloned := *fins
		cloned.Deflection = slices.Clone(fins.Deflection)
		cloned.Command = slices.Clone(fins.Command)
		sim.Surfaces = &cloned
	}
	// Seed from navigation, then close the attitude loop on the predicted
	// state. Reusing the last gyro sample for every step freezes feedback.
	if b.sensedOrientation.Norm() > 1e-9 {
		sim.Orientation, sim.Omega = b.sensedOrientation, b.sensedOmega
	}
	sim.SensedOrientation = physics.Quaternion{}
	sim.HasSensedOmega = false

	pos, vel := nav.Position, nav.Velocity
	// Стартовая масса прогноза — бортовая оценка (sensedFuelMass), той же
	// причиной, что и везде в этом переходе: предиктор моделирует, что
	// СДЕЛАЕТ борт, а борт исходит из своей оценки, не из истины. dmass в
	// validateSlewCheckpoints ниже сравнивается с истинной массой нарочно —
	// там проверяется физика расхода, а не согласованность с guidance.
	mass := b.dryMass() + b.sensedFuelMass
	fuelMass := b.sensedFuelMass

	atm := physics.Atmosphere(nav.Altitude)
	dynamicPressure := nav.DynamicPressure
	mach := machNumber(nav.AirRelativeVelocity.Norm(), atm.SoundSpeed)
	airRelative := nav.AirRelativeVelocity

	length := b.Config.FirstStageLength
	radius := b.Config.Diameter / 2
	comX, propX, propLen := b.massLayout()
	comFrac := comX / length
	propXFrac, propLenFrac := 0.0, 0.0
	if length > 0 {
		propXFrac, propLenFrac = propX/length, propLen/length
	}
	gimbalArmFixed := (1 - comFrac) * length
	engineMass := b.Config.FirstStage.EngineMass * b.Config.FirstStage.EngineCount

	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, atm.Pressure)
	isp := cfgVacuumISP(b.Config)
	active := b.propulsion.RunningEngines()

	engines := make([]EngineActuator, len(b.engineLayout))
	running := make([]bool, len(engines))
	for i, layout := range b.engineLayout {
		id := ""
		if i < len(b.propulsion.Engines) {
			id = b.propulsion.Engines[i].ID
			running[i] = b.propulsion.Engines[i].Running
		}
		engines[i] = EngineActuator{ID: id, RadialX: layout.X, RadialY: layout.Y, Gimbal: layout.Gimbal}
	}

	right := b.commandedRight
	if right.Norm() < 1e-9 {
		right = sim.Orientation.Rotate(physics.Vec3{Y: 1})
	}
	frame := nav.Frame

	thrustAngle := func() float64 {
		return math.Acos(physics.Clamp(sim.ThrustDirection().Unit().Dot(targetDir.Unit()), -1, 1))
	}
	initialErrorDeg := thrustAngle() * physics.RadToDeg

	// The PD attitude loop (VehicleAttitude.integrate) is tuned to track a
	// SMOOTHLY MOVING reference, not to absorb a step input: the real flight
	// never feeds it targetDir directly either — boostbackTarget first walks
	// a commanded direction toward targetDir through advanceReference's own
	// rate/accel governor, and only THAT slowly-moving direction becomes
	// TargetOrientation. commandedDir/commandedRate below reproduce that
	// governor on the predictor's own evolving state, seeded from where the
	// REAL reference already is.
	commandedDir := b.boostbackCommandedDir
	if commandedDir == (physics.Vec3{}) {
		commandedDir = sim.Orientation.Rotate(physics.Vec3{X: 1})
	}
	commandedRate := b.boostbackCommandedRate
	// referenceAngularAccel reads live b.attitude/b.propulsion fields (aero
	// torque, gimbal arm, inertia) — frozen here for the whole horizon, the
	// same simplification already made for atmosphere and mass-layout
	// fractions above.
	referenceAlpha := b.referenceAngularAccel()

	var checkpoints []slewCheckpoint
	nextOffset := 0

	elapsed := 0.0
	for elapsed+1e-9 < horizon {
		angleErr := thrustAngle()

		available := perEngine * float64(active)
		throttle := math.Min(boostbackThrottleLimit, boostbackAlignmentThrottle(angleErr, 1.0, available, mass, b.minThrottle()))

		thrustPer := perEngine * throttle
		for i := range engines {
			if running[i] {
				engines[i].Thrust = thrustPer
			} else {
				engines[i].Thrust = 0
			}
		}
		totalThrust := thrustPer * float64(active)

		commandedDir = predictAdvanceReference(commandedDir, targetDir, &commandedRate,
			slewPredictStep, referenceAlpha, sim.Orientation)
		targetQ, nextRight := physics.AimBasis(commandedDir, right)
		right = nextRight

		propMass := math.Max(0, fuelMass)
		sim.Update(slewPredictStep, AttitudeInput{
			TargetOrientation: targetQ,
			Frame:             frame,
			AirRelative:       airRelative,
			DynamicPressure:   dynamicPressure,
			Mach:              mach,
			Thrust:            totalThrust,
			Mass:              mass,
			EngineMass:        engineMass,
			Length:            length,
			Radius:            radius,
			CenterOfMass:      comFrac,
			PropellantMass:    propMass,
			PropellantX:       propXFrac,
			PropellantLength:  propLenFrac,
			GimbalArm:         gimbalArmFixed,
			EngineRingRadius:  b.Config.EngineRingRadius,
			Controllable:      totalThrust > 0,
			AeroStable:        tailFirstInFlow(sim.Orientation, airRelative),
			AggressiveSlew:    math.IsNaN(b.boostbackBurnStart),
			Engines:           engines,
		})

		thrustDir := sim.ThrustDirection()
		accel := thrustDir.Scale(sim.ResultantThrust(totalThrust) / mass).Add(physics.GravityAcceleration(pos))
		vel = vel.Add(accel.Scale(slewPredictStep))
		pos = pos.Add(vel.Scale(slewPredictStep))

		if isp > 0 {
			flow := totalThrust / (isp * physics.G0)
			burned := flow * slewPredictStep
			mass = math.Max(mass-burned, mass-fuelMass)
			fuelMass = math.Max(0, fuelMass-burned)
		}

		elapsed += slewPredictStep

		for nextOffset < len(checkpointOffsets) && elapsed+1e-9 >= checkpointOffsets[nextOffset] {
			totalTorque := sim.AeroTorque.Add(sim.ControlTorque).Add(sim.SurfaceTorque)
			alpha := sim.Inertia.AngularAcceleration(sim.Omega, totalTorque)
			checkpoints = append(checkpoints, slewCheckpoint{
				TargetElapsed: b.elapsed + checkpointOffsets[nextOffset],
				Offset:        checkpointOffsets[nextOffset],
				Position:      pos, Velocity: vel, Mass: mass,
				Orientation:     sim.Orientation,
				Omega:           sim.Omega,
				AttitudeErrDeg:  thrustAngle() * physics.RadToDeg,
				CommandPitchDeg: sim.CommandPitch * physics.RadToDeg,
				GimbalPitchDeg:  sim.GimbalPitch * physics.RadToDeg,
				TorqueNorm:      sim.ControlTorque.Norm(),
				AlphaDeg:        alpha.Norm() * physics.RadToDeg,
				Throttle:        throttle,
				EngineCount:     active,
			})
			nextOffset++
		}

		angleAfterDeg := thrustAngle() * physics.RadToDeg
		omegaDeg := sim.Omega.Norm() * physics.RadToDeg
		if angleAfterDeg <= slewAlignedAngleDeg && omegaDeg <= slewAlignedOmegaDeg {
			return boostbackSlewResult{
				Position: pos, Velocity: vel, Mass: mass, SlewTime: elapsed, Aligned: true,
				InitialErrorDeg: initialErrorDeg, FinalErrorDeg: angleAfterDeg, FinalOmegaErrorDeg: omegaDeg,
			}, checkpoints
		}
	}
	return boostbackSlewResult{
		Position: pos, Velocity: vel, Mass: mass, SlewTime: elapsed, Aligned: false,
		InitialErrorDeg: initialErrorDeg, FinalErrorDeg: thrustAngle() * physics.RadToDeg,
		FinalOmegaErrorDeg: sim.Omega.Norm() * physics.RadToDeg,
	}, checkpoints
}

// predictAdvanceReference is booster.go's advanceReference/leashReference
// (the motion-profile governor that keeps the PD attitude loop from ever
// seeing a step input), reimplemented standalone against the PREDICTOR's
// own evolving state rather than live b.attitude/b.propulsion.
//
// b.advanceReference itself cannot be reused directly: its leash step reads
// b.attitude.Orientation (the REAL, un-evolving body), so calling it from
// inside a forward simulation would leash the predicted reference to
// wherever the real booster happens to be sitting right now, not to the
// predicted body this loop is actually turning. bodyOrientation here is the
// predictor's own cloned, evolving orientation instead.
//
// alpha is passed in rather than recomputed every substep — see the "frozen
// referenceAngularAccel" note where this is called.
func predictAdvanceReference(dir, natural physics.Vec3, rate *float64, dt, alpha float64,
	bodyOrientation physics.Quaternion) physics.Vec3 {
	if dir.Norm() < 1e-9 || natural.Norm() < 1e-9 || alpha <= 0 {
		return dir
	}

	current, nat := dir.Unit(), natural.Unit()
	remaining := math.Acos(physics.Clamp(current.Dot(nat), -1, 1))

	stopAngle := (*rate) * (*rate) / (2 * alpha)
	if stopAngle >= remaining {
		*rate = math.Max(0, *rate-alpha*dt)
	} else {
		*rate += alpha * dt
	}
	const referenceStopTime = 20.0
	if cap := alpha * referenceStopTime; *rate > cap {
		*rate = cap
	}
	if *rate > boosterMaxReferenceRate {
		*rate = boosterMaxReferenceRate
	}

	if remaining <= 1e-9 {
		return dir
	}
	step := math.Min((*rate)*dt, remaining)
	axis := current.Cross(nat)
	if axis.Norm() <= 1e-9 {
		return dir
	}
	next := physics.QuaternionFromAxisAngle(axis, step).Rotate(current)

	body := bodyOrientation.Rotate(physics.Vec3{X: 1}).Unit()
	ref := next.Unit()
	lag := math.Acos(physics.Clamp(body.Dot(ref), -1, 1))
	if lag <= referenceTrackingLimit {
		return next
	}
	leashAxis := body.Cross(ref)
	if leashAxis.Norm() <= 1e-9 {
		return next
	}
	return physics.QuaternionFromAxisAngle(leashAxis, referenceTrackingLimit).Rotate(body)
}

// boostbackAlignmentThrottle is the same two-gate formula as
// boostbackThrottleBreakdown (smoothstep on angle, direct cap on harmful
// perpendicular accel, floor at minThrottle), factored out so the predictor
// can apply it to its OWN evolving angle error without calling back into
// live guidance state. Keep the two in sync by construction, not by copying
// the formula twice: boostbackThrottleBreakdown now calls this too.
func boostbackAlignmentThrottle(angleErr, requested, available, mass, floor float64) float64 {
	if available <= 0 {
		return requested
	}
	alignFactor := 1 - smoothstep(
		boostbackAlignFullDeg*physics.DegToRad, boostbackAlignZeroDeg*physics.DegToRad, angleErr)
	alignThrottle := requested * alignFactor

	maxAccel := available / mass
	crossThrottleMax := 1.0
	if s := math.Sin(angleErr); s > 1e-9 {
		crossThrottleMax = boostbackAllowedCrossAccel / (maxAccel * s)
	}

	translational := math.Min(alignThrottle, crossThrottleMax)
	return math.Max(floor, translational)
}

// boostbackSlewTarget computes the fixed direction the slew predictors chase
// — "pure vertical, whichever way the vertical channel currently wants to
// brake" — and reports whether there is anything to predict at all (no
// vertical demand means no slew to anticipate).
func (b *Booster) boostbackSlewTarget(nav orbit.NavState) (physics.Vec3, bool) {
	vertical := b.boostbackVerticalVelocityToGain(nav)
	if vertical == 0 {
		return physics.Vec3{}, false
	}
	if vertical < 0 {
		return nav.Frame.Up.Scale(-1), true
	}
	return nav.Frame.Up, true
}

// predictImpactAfterSlew is the OPERATIONAL, receding-horizon predictor:
// "if the horizontal channel committed to done right now, where would
// things stand slewOperatingHorizon seconds from now, and where would THAT
// leave the impact point?" It replans from the real current state every
// slewPredictionInterval (20 Hz) rather than trying to see the whole
// maneuver through in one forecast — see this file's header for why.
//
// Returns the same sign convention as logBoostbackTrace's x_impact_atmo
// (negative = past the aim point). Records no checkpoints: at a 2.5 s
// horizon there is nothing past +2s to validate, and predictSlewDiagnostic
// already owns that job on its own, separate schedule.
func (b *Booster) predictImpactAfterSlew(nav orbit.NavState) (impactAfterSlew float64, result boostbackSlewResult, ok bool) {
	if !math.IsNaN(b.slewPredictionAt) && b.elapsed-b.slewPredictionAt < slewPredictionInterval {
		return b.slewPredictionImpact, b.slewPredictionResult, b.slewPredictionOK
	}
	b.slewPredictionAt = b.elapsed

	targetDir, hasTarget := b.boostbackSlewTarget(nav)
	if !hasTarget {
		b.slewPredictionOK = false
		return 0, boostbackSlewResult{}, false
	}

	slew, _ := b.predictPostSlewState(nav, targetDir, slewOperatingHorizon, nil)

	impact, ok := b.predictedImpactFrom(nav, slew)
	if !ok {
		b.slewPredictionOK = false
		return 0, slew, false
	}

	b.slewPredictionImpact, b.slewPredictionResult, b.slewPredictionOK = impact, slew, true
	return impact, slew, true
}

// predictSlewDiagnostic is the long-horizon forecast, kept ONLY to
// characterize where and why the forward simulation departs from reality —
// it feeds no guidance decision. Throttled far more loosely than the
// operational predictor (slewDiagnosticInterval vs slewPredictionInterval):
// each run costs slewDiagnosticHorizon/slewPredictStep = 400 substeps, and
// the question it answers ("how does divergence grow with lookahead") does
// not need a fresh answer 20 times a second.
//
// Overwrites b.slewCheckpoints with this run's own snapshots; the fast
// operational predictor never touches that field, so there is no
// contention between the two of THEM — but a rerun of THIS predictor before
// its own previous batch has finished validating would silently discard
// checkpoints that had not come due yet. slewDiagnosticInterval (2 s) is
// shorter than the checkpoints' own horizon (up to 12 s), so gating on
// elapsed time alone reran this every ~2 s and wiped out the +2s..+12s
// checkpoints from the PRIOR run each time — measured: zero 🔬 validation
// lines fired in an entire flight despite the diagnostic itself running
// throughout the burn. Waiting for b.slewCheckpoints to drain first, on top
// of the time gate, is what actually lets each batch survive to be checked.
func (b *Booster) predictSlewDiagnostic(nav orbit.NavState) {
	if len(b.slewCheckpoints) > 0 {
		return
	}
	if !math.IsNaN(b.slewDiagnosticAt) && b.elapsed-b.slewDiagnosticAt < slewDiagnosticInterval {
		return
	}
	b.slewDiagnosticAt = b.elapsed

	targetDir, hasTarget := b.boostbackSlewTarget(nav)
	if !hasTarget {
		return
	}

	slew, checkpoints := b.predictPostSlewState(nav, targetDir, slewDiagnosticHorizon, slewCheckpointOffsets)
	b.slewCheckpoints = checkpoints

	impactNow := math.NaN()
	if miss, _, ok := b.boostbackHandoverErrors(nav); ok {
		impactNow = -miss.Dot(b.boostbackReturnDirection(nav))
	}
	impactAfter, ok := b.predictedImpactFrom(nav, slew)
	if !ok {
		impactAfter = math.NaN()
	}

	up := nav.Position.Unit()
	ground := nav.Velocity.Sub(physics.CorotatingVelocity(nav.Position))
	vy := ground.Dot(up)
	returnDir := b.boostbackReturnDirection(nav)
	vx := ground.Sub(up.Scale(vy)).Dot(returnDir)
	slewUp := slew.Position.Unit()
	slewGround := slew.Velocity.Sub(physics.CorotatingVelocity(slew.Position))
	slewVy := slewGround.Dot(slewUp)
	slewVx := slewGround.Sub(slewUp.Scale(slewVy)).Dot(returnDir)

	log.Printf("🔍 diagnostic T+%.1f с: initialError=%.1f° finalError=%.1f° finalOmegaError=%.2f°/с "+
		"slewTime=%.1f с aligned=%v | dvx=%.1f м/с dvy=%.1f м/с impactNow=%.0f м impactAfterSlew=%.0f м",
		b.elapsed, slew.InitialErrorDeg, slew.FinalErrorDeg, slew.FinalOmegaErrorDeg,
		slew.SlewTime, slew.Aligned, slewVx-vx, slewVy-vy, impactNow, impactAfter)
}

// predictedImpactFrom runs the shared atmospheric coast predictor
// (predictCoastIntercept) from a slew's end state to the tower-link
// altitude and returns the resulting impact-point error, same sign
// convention as x_impact_atmo (negative = past the aim point) throughout
// this file.
func (b *Booster) predictedImpactFrom(nav orbit.NavState, slew boostbackSlewResult) (float64, bool) {
	slewNav := orbit.NewNavState(slew.Position, slew.Velocity, physics.Vec3{},
		slew.Mass, 0, cfgVacuumISP(b.Config), b.elapsed+slew.SlewTime, orbit.PhaseEntry)
	miss, _, found := b.boostbackHandoverForecast(slewNav, slewNav.Time, 0)
	if !found {
		return 0, false
	}

	returnDir := b.boostbackReturnDirection(nav)
	return -miss.Dot(returnDir), true
}

// validateSlewCheckpoints compares the diagnostic predictor's most recent
// saved future-state snapshots against what the REAL flight actually has
// once it reaches that same model time. Walks the control chain in the
// order it actually flows — attitude error, gimbal command, gimbal actual,
// torque, angular acceleration, omega — so the FIRST field to show a large
// delta points at where the forward simulation and reality part ways,
// rather than only reporting the final position/velocity divergence.
//
// Called every tick; each checkpoint fires exactly once, independent of
// whether the diagnostic predictor is still running by then.
func (b *Booster) validateSlewCheckpoints(nav orbit.NavState) {
	if len(b.slewCheckpoints) == 0 {
		return
	}
	kept := b.slewCheckpoints[:0]
	for _, cp := range b.slewCheckpoints {
		if b.elapsed < cp.TargetElapsed {
			kept = append(kept, cp)
			continue
		}

		up := nav.Position.Unit()
		ground := nav.Velocity.Sub(physics.CorotatingVelocity(nav.Position))
		vy := ground.Dot(up)
		returnDir := b.boostbackReturnDirection(nav)
		vx := ground.Sub(up.Scale(vy)).Dot(returnDir)

		predUp := cp.Position.Unit()
		predGround := cp.Velocity.Sub(physics.CorotatingVelocity(cp.Position))
		predVy := predGround.Dot(predUp)
		predVx := predGround.Sub(predUp.Scale(predVy)).Dot(returnDir)

		dx := cp.Position.Sub(nav.Position).Dot(returnDir)
		dy := cp.Position.Norm() - nav.Position.Norm()
		dmass := cp.Mass - (b.dryMass() + b.state.FuelMass)

		// Control-chain: real side, computed fresh at this tick against the
		// SAME fixed target the checkpoint predicted toward. Real
		// "requested torque pre-saturation" is not separately telemetred
		// (only the achieved b.attitude.ControlTorque is) — a scoping
		// simplification, not an oversight; achieved torque is what
		// actually moved the body either way.
		realAttitudeErrDeg := math.NaN()
		if targetDir, ok := b.boostbackSlewTarget(nav); ok {
			dir := b.sensedThrustDirection()
			if dir.Norm() > 1e-9 {
				realAttitudeErrDeg = math.Acos(physics.Clamp(
					dir.Unit().Dot(targetDir.Unit()), -1, 1)) * physics.RadToDeg
			}
		}
		realCommandPitchDeg := b.attitude.CommandPitch * physics.RadToDeg
		realGimbalPitchDeg := b.attitude.GimbalPitch * physics.RadToDeg
		realTorqueNorm := b.attitude.ControlTorque.Norm()
		realTotalTorque := b.attitude.AeroTorque.Add(b.attitude.ControlTorque).Add(b.attitude.SurfaceTorque)
		realAlphaDeg := b.attitude.Inertia.AngularAcceleration(b.attitude.Omega, realTotalTorque).Norm() * physics.RadToDeg
		realOmegaDeg := b.attitude.Omega.Norm() * physics.RadToDeg
		realThrottle := b.boostbackThrottleBreakdown(nav).Aligned
		realEngineCount := b.propulsion.Commissioned

		// Absolute values alongside the deltas: a "small" Δgimbal is not the
		// same claim as "predictor and reality agree" — 1° of gimbal on 13
		// cameras at a few tens of metres of arm is itself several MN·m (see
		// this file's header), so print both sides, not just the gap.
		log.Printf("🔬 validation +%.0fs (T+%.1f с): dx=%.0f м dy=%.0f м dvx=%.1f м/с dvy=%.1f м/с dmass=%.0f кг",
			cp.Offset, b.elapsed, dx, dy, predVx-vx, predVy-vy, dmass)
		log.Printf("    attitudeErr pred=%.1f° real=%.1f° | gimbalCmd pred=%.1f° real=%.1f° | "+
			"gimbalActual pred=%.1f° real=%.1f° | torque pred=%.0f real=%.0f Н·м | "+
			"alpha pred=%.2f real=%.2f °/с² | omega pred=%.2f real=%.2f °/с | "+
			"throttle pred=%.2f real=%.2f | engines pred=%d real=%d",
			cp.AttitudeErrDeg, realAttitudeErrDeg, cp.CommandPitchDeg, realCommandPitchDeg,
			cp.GimbalPitchDeg, realGimbalPitchDeg, cp.TorqueNorm, realTorqueNorm,
			cp.AlphaDeg, realAlphaDeg, cp.Omega.Norm()*physics.RadToDeg, realOmegaDeg,
			cp.Throttle, realThrottle, cp.EngineCount, realEngineCount)
	}
	b.slewCheckpoints = kept
}

// -----------------------------------------------------------------------------
// Open-loop plant replay ("shadow body").
//
// validateSlewCheckpoints compares the DIAGNOSTIC PREDICTOR — which runs its
// own counterfactual control law (chase pure-vertical from here) — against
// reality, which is running a DIFFERENT control law (whatever real guidance
// actually decided). They are two different closed-loop systems and are
// expected to diverge on that basis alone; a growing Δomega there says
// nothing about whether torque→inertia→omega→orientation itself is correct.
//
// This is the control that isolates that question. plantShadowState carries
// NO control law of its own: every physics tick it is fed the REAL,
// already-recorded actuator outputs (per-engine thrust and gimbal, aero
// torque, surface torque, inertia — everything integrate() itself computed
// for the real body that tick) and only integrates rigid-body rotation from
// them via the same engineForceTorque + InertiaTensor.AngularAcceleration
// (which already implements the full Euler equation, τ−ω×Iω, gyroscopic
// term included) that the real integrator uses. If the shadow tracks the
// real orientation/omega closely, torque generation and rigid-body
// integration are vindicated regardless of what the diagnostic predictor
// shows — divergence would then only be explainable by the control LAW
// guessing different actuator states, not by the physics under it.
// -----------------------------------------------------------------------------

// plantShadowState is a rigid-body-only "ghost" of the booster, carrying no
// control law: see the header above.
type plantShadowState struct {
	Active        bool
	StartElapsed  float64
	Orientation   physics.Quaternion
	Omega         physics.Vec3
	NextOffsetIdx int
}

// maybeStartPlantShadow (re)starts the shadow once the previous one has run
// its full course (same drain-before-restart rule as predictSlewDiagnostic,
// and for the same reason: restarting mid-course would discard offsets that
// have not come due yet).
func (b *Booster) maybeStartPlantShadow() {
	if b.plantShadow.Active {
		return
	}
	if !math.IsNaN(b.plantShadowAt) && b.elapsed-b.plantShadowAt < slewDiagnosticInterval {
		return
	}
	b.plantShadowAt = b.elapsed
	b.plantShadow = plantShadowState{
		Active:       true,
		StartElapsed: b.elapsed,
		Orientation:  b.attitude.Orientation,
		Omega:        b.attitude.Omega,
	}
}

// advancePlantShadow integrates the shadow one real physics tick using that
// tick's ACTUAL recorded actuator state — never a recomputed or predicted
// one. Called every tick regardless of guidance phase details; it has no
// opinion about along, alignment or throttle gates, only about whether
// rigid-body integration reproduces reality when handed reality's own
// inputs.
//
// Known simplification: engineForceTorque/AeroTorque/SurfaceTorque/Inertia
// are read once per OUTER tick (dt≈0.05s) and held fixed for that whole
// step, whereas the real integrator's own internal sub-stepping
// (VehicleAttitude.Update, ≤0.01s per its own rule) lets gimbal position
// evolve continuously within a tick. This is a coarser step than the real
// integrator takes internally, not a different model — if the shadow drifts
// noticeably, re-checking at finer sub-steps is the first thing to try
// before suspecting the torque/inertia formulas themselves.
func (b *Booster) advancePlantShadow(dt float64) {
	if !b.plantShadow.Active {
		return
	}

	engines := make([]EngineActuator, len(b.engineLayout))
	for i, layout := range b.engineLayout {
		thrust := 0.0
		if i < len(b.propulsion.Engines) {
			thrust = b.propulsion.Engines[i].Thrust
		}
		engines[i] = EngineActuator{RadialX: layout.X, RadialY: layout.Y, Gimbal: layout.Gimbal, Thrust: thrust}
	}

	_, torque := engineForceTorque(engines, b.attitude.EngineGimbal, b.gimbalArm())
	totalTorque := torque.Add(b.attitude.AeroTorque).Add(b.attitude.SurfaceTorque)
	alpha := b.attitude.Inertia.AngularAcceleration(b.plantShadow.Omega, totalTorque)

	b.plantShadow.Omega = b.plantShadow.Omega.Add(alpha.Scale(dt))
	b.plantShadow.Orientation = b.plantShadow.Orientation.Add(
		b.plantShadow.Orientation.Derivative(b.plantShadow.Omega).Scale(dt)).Normalized()

	since := b.elapsed - b.plantShadow.StartElapsed
	for b.plantShadow.NextOffsetIdx < len(slewCheckpointOffsets) &&
		since+1e-9 >= slewCheckpointOffsets[b.plantShadow.NextOffsetIdx] {
		b.logPlantShadowCheckpoint(slewCheckpointOffsets[b.plantShadow.NextOffsetIdx], totalTorque, alpha)
		b.plantShadow.NextOffsetIdx++
	}
	if b.plantShadow.NextOffsetIdx >= len(slewCheckpointOffsets) {
		b.plantShadow.Active = false
	}
}

// logPlantShadowCheckpoint reports the shadow-vs-real gap in exactly the
// same quantities (attitude, omega) that validateSlewCheckpoints reports for
// the counterfactual predictor, so the two are directly comparable line for
// line: same offsets, same units, same "pred/real" framing — the only
// difference is which one is being tested.
func (b *Booster) logPlantShadowCheckpoint(offset float64, totalTorque, alpha physics.Vec3) {
	realNose := b.attitude.Orientation.Rotate(physics.Vec3{X: 1})
	shadowNose := b.plantShadow.Orientation.Rotate(physics.Vec3{X: 1})
	attitudeErrDeg := math.Acos(physics.Clamp(realNose.Unit().Dot(shadowNose.Unit()), -1, 1)) * physics.RadToDeg
	domega := b.plantShadow.Omega.Sub(b.attitude.Omega)

	log.Printf("🩻 shadow +%.0fs (T+%.1f с): attitudeErr=%.2f° "+
		"omega shadow=(%.2f,%.2f,%.2f) real=(%.2f,%.2f,%.2f) °/с Δomega_norm=%.2f°/с | "+
		"torque_used=(%.0f,%.0f,%.0f) Н·м alpha_used=(%.2f,%.2f,%.2f) °/с²",
		offset, b.elapsed, attitudeErrDeg,
		b.plantShadow.Omega.X*physics.RadToDeg, b.plantShadow.Omega.Y*physics.RadToDeg, b.plantShadow.Omega.Z*physics.RadToDeg,
		b.attitude.Omega.X*physics.RadToDeg, b.attitude.Omega.Y*physics.RadToDeg, b.attitude.Omega.Z*physics.RadToDeg,
		domega.Norm()*physics.RadToDeg,
		totalTorque.X, totalTorque.Y, totalTorque.Z,
		alpha.X*physics.RadToDeg, alpha.Y*physics.RadToDeg, alpha.Z*physics.RadToDeg)
}
