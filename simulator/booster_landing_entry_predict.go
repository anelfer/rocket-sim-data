package simulator

import (
	"math"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
)

// V1 is a diagnostic coast-to-ignition predictor. Its reduced attitude
// model uses a local ballistic miss, static fin authority and a clamped PD
// response. The live controller instead follows a lateral acceleration
// command on the small-angle branch of the force curve.

// landingEntryLeanDemand solves q·Cdc·A·sin²θ = mass·4·miss/t² for V1.
func (b *Booster) landingEntryLeanDemand(missNorm, t, dynamicPressure float64) float64 {
	if !(missNorm > 0) || !(t > 0) || dynamicPressure <= 0 {
		return 0
	}
	mass := b.dryMass() + b.sensedFuelMass
	side := b.aeroSideArea()
	scale := dynamicPressure * physics.CrossflowDragCoefficient * side
	if scale <= 0 || mass <= 0 {
		return 0
	}
	need := 4 * missNorm / (t * t)
	sin2 := need * mass / scale
	if sin2 <= 0 {
		return 0
	}
	if sin2 >= 1 {
		return boosterCoastMaxOffset
	}
	offset := math.Asin(math.Sqrt(sin2)) * physics.RadToDeg
	if offset > boosterCoastMaxOffset {
		return boosterCoastMaxOffset
	}
	return offset
}

const coastMissDeadband = 1.0 // metres, diagnostic V1 only

// V1 leans the nose towards the projected miss vector.
func landingEntryLeanDir(missVec, retro physics.Vec3) physics.Vec3 {
	if !missVec.IsFinite() || missVec.Norm() < coastMissDeadband {
		return physics.Vec3{}
	}
	lean := missVec.Sub(retro.Scale(missVec.Dot(retro)))
	if lean.Norm() < 1e-9 {
		return physics.Vec3{}
	}
	return lean.Unit()
}

// newLandingEntryAttitudeSim builds the attitudeOverride closure for V1a: a
// small self-contained attitude simulation seeded from the REAL current
// state (orientation, omega, and the reference governor's own commandedDir/
// commandedRate — cloning only Q/Omega and not the governor's state would
// hand the PD loop a step input on the first predicted tick, the exact
// failure predictAdvanceReference itself already exists to avoid, see its
// own doc comment).
//
// targetGeo is the landing aim point (pad); startElapsed is the absolute
// b.elapsed the seed state below was taken at (b.elapsed itself for the live
// caller, an earlier recorded snapshot's madeAt for the retrospective one),
// needed to turn the closure's own prediction time t into an absolute ECI
// epoch for Earth-fixed geometry. seedQ/seedOmega/seedCommandedDir/
// seedCommandedRate are the REAL attitude and reference-governor state AT
// startElapsed — the caller's responsibility, not read from live
// b.attitude/b.coastCommandedDir here, precisely so the retrospective
// validation caller (v1PredictCoastIntercept from
// logIgnitionPredictorValidation) can seed from a past snapshot instead of
// wherever the body actually is NOW.
func (b *Booster) newLandingEntryAttitudeSim(targetGeo physics.Geodetic, startElapsed float64,
	seedQ physics.Quaternion, seedOmega, seedCommandedDir physics.Vec3, seedCommandedRate float64,
) coastAttitudeModel {
	q := seedQ
	omega := seedOmega
	commandedDir := seedCommandedDir
	if commandedDir == (physics.Vec3{}) {
		commandedDir = q.Rotate(physics.Vec3{X: 1})
	}
	commandedRate := seedCommandedRate
	cfg := b.attitude.Config
	kp := cfg.Bandwidth * cfg.Bandwidth
	kd := 2 * cfg.Damping * cfg.Bandwidth
	// Frozen for the whole horizon — the same simplification already made
	// for atmosphere/mass-layout fractions in predictPostSlewState.
	referenceAlpha := b.referenceAngularAccel()
	targetECEF := physics.GeodeticToECEF(targetGeo)

	return func(t, dt float64, position, velocity, air physics.Vec3) (physics.Vec3, physics.Vec3) {
		epoch := startElapsed + t
		up := position.Unit()
		vertical := velocity.Dot(up)
		altitude := position.Norm() - physics.EarthRadius
		descent := math.Max(-vertical, 1)
		tRemaining := math.Max(altitude/descent, 1)

		// Local, non-recursive ballistic extrapolation of THIS closure's own
		// evolving position/velocity — not another predictCoastIntercept
		// call (see package doc: that would be self-recursive).
		horizontalVel := velocity.Sub(up.Scale(vertical))
		positionECEF := physics.ECIToECEF(position, epoch)
		horizontalECEF := physics.ECIToECEF(horizontalVel, epoch)
		missNowECEF := positionECEF.Sub(targetECEF)
		missFutureECEF := missNowECEF.Add(horizontalECEF.Scale(tRemaining))
		frame := physics.NewLocalFrame(positionECEF)
		me, mn, _ := frame.Decompose(missFutureECEF)
		missVec := frame.East.Scale(me).Add(frame.North.Scale(mn))

		ground := velocity.Sub(physics.CorotatingVelocity(position))
		navFrame := physics.NewLocalFrame(position)
		target := retrogradeGroundAttitude(orbit.NavState{
			GroundRelativeVelocity: ground, Frame: navFrame,
		})
		retro := navFrame.Direction(target.Pitch, target.Yaw)

		speed := air.Norm()
		atm := physics.Atmosphere(altitude)
		mach := 0.0
		if atm.SoundSpeed > 0 {
			mach = speed / atm.SoundSpeed
		}
		dynQ := physics.DynamicPressure(atm.Density*b.returnDensityFactor(), speed)

		demand := b.landingEntryLeanDemand(missVec.Norm(), tRemaining, dynQ)
		// coastOffsetAuthority reads Frame (for Direction()),
		// AirRelativeVelocity/DynamicPressure off its nav argument, and
		// (internally, via coastAvailableTorque) the REAL current
		// b.attitude.Orientation/Surfaces state for available moment — a
		// deliberate simplification (see package doc): it is a capacity
		// query, not a mutation, and reusing it here avoids a second,
		// possibly drifting copy of that authority search.
		authorityNav := orbit.NavState{Frame: navFrame, AirRelativeVelocity: air, DynamicPressure: dynQ}
		authority := b.coastOffsetAuthority(authorityNav, target, mach)
		offset := math.Min(demand, authority)

		natural := retro
		if leanDir := landingEntryLeanDir(missVec, retro); offset > 0 && leanDir != (physics.Vec3{}) {
			a := offset * physics.DegToRad
			natural = retro.Scale(math.Cos(a)).Add(leanDir.Scale(math.Sin(a))).Unit()
		}

		commandedDir = predictAdvanceReference(commandedDir, natural, &commandedRate, dt, referenceAlpha, q)
		targetQ, _ := physics.AimBasis(commandedDir, q.Rotate(physics.Vec3{Y: 1}))

		errQ := q.Conjugate().Multiply(targetQ).Normalized()
		if errQ.W < 0 {
			errQ = physics.Quaternion{W: -errQ.W, X: -errQ.X, Y: -errQ.Y, Z: -errQ.Z}
		}
		angle := 2 * math.Acos(math.Min(1, errQ.W))
		errAxis := physics.Vec3{X: errQ.X, Y: errQ.Y, Z: errQ.Z}
		errVec := physics.Vec3{}
		if n := errAxis.Norm(); n > 1e-12 {
			errVec = errAxis.Scale(angle / n)
		}

		// Standard quaternion-feedback PD on the body-frame rotation vector
		// (u = kp·errVec − kd·ω), NOT integrate()'s own per-axis errPitch/
		// errYaw/errRoll (those are LocalFrame-relative pitch/yaw/roll
		// components, a different decomposition). Close enough for V1a's
		// stated bar (shrink the fixed model's 60-100 m/s Δv toward
		// oracle's ~5 m/s, not match it exactly) without pulling in
		// attitudeError's full local-frame machinery here.
		accCmd := errVec.Scale(kp).Sub(omega.Scale(kd))
		if m := accCmd.Norm(); m > cfg.MaxAngularAccel {
			accCmd = accCmd.Scale(cfg.MaxAngularAccel / m)
		}

		omega = omega.Add(accCmd.Scale(dt))
		q = q.Add(q.Derivative(omega).Scale(dt)).Normalized()

		forward := q.Rotate(physics.Vec3{X: 1})
		return forward, physics.Vec3{}
	}
}

// newLandingEntryCommandReplaySim — Stage 4.22, diagnostic ONLY (never
// drives live guidance): the SAME plant as newLandingEntryAttitudeSim
// (cloned Q/ω, the same PD gains, the same authority-clamped angular-accel,
// the same Euler integration) but the TARGET direction at each step is
// looked up from the REAL recorded b.coastCommandedDir history
// (coastCommandedDirHistory) instead of being derived from this
// predictor's own local missVec/tRemaining estimate.
//
// Exists to separate two things V1a conflated: a 3D attitude/aero PLANT
// model (validated by the oracle: stable ~5-12 m/s Δv once real attitude
// replaces the fixed-AoA scalar) and a NEW, nowhere-else-used future
// CONTROL POLICY (V1a's self-referential missVec/tRemaining law, which the
// shadow run showed oscillating ±20-45 m/s in sign — see the discussion
// this was requested from). Replaying the real recorded command removes the
// second variable entirely: if THIS mode's Δv converges close to the
// oracle's, the plant is cleared and the instability is isolated to V1a's
// own local policy, not the attitude/aero physics.
func (b *Booster) newLandingEntryCommandReplaySim(startElapsed float64,
	seedQ physics.Quaternion, seedOmega physics.Vec3,
) coastAttitudeModel {
	q := seedQ
	omega := seedOmega
	cfg := b.attitude.Config
	kp := cfg.Bandwidth * cfg.Bandwidth
	kd := 2 * cfg.Damping * cfg.Bandwidth

	return func(t, dt float64, position, velocity, air physics.Vec3) (physics.Vec3, physics.Vec3) {
		commandedDir, ok := b.commandedDirAtHistory(startElapsed + t)
		if !ok || commandedDir == (physics.Vec3{}) {
			commandedDir = q.Rotate(physics.Vec3{X: 1})
		}
		targetQ, _ := physics.AimBasis(commandedDir, q.Rotate(physics.Vec3{Y: 1}))

		errQ := q.Conjugate().Multiply(targetQ).Normalized()
		if errQ.W < 0 {
			errQ = physics.Quaternion{W: -errQ.W, X: -errQ.X, Y: -errQ.Y, Z: -errQ.Z}
		}
		angle := 2 * math.Acos(math.Min(1, errQ.W))
		errAxis := physics.Vec3{X: errQ.X, Y: errQ.Y, Z: errQ.Z}
		errVec := physics.Vec3{}
		if n := errAxis.Norm(); n > 1e-12 {
			errVec = errAxis.Scale(angle / n)
		}

		accCmd := errVec.Scale(kp).Sub(omega.Scale(kd))
		if m := accCmd.Norm(); m > cfg.MaxAngularAccel {
			accCmd = accCmd.Scale(cfg.MaxAngularAccel / m)
		}

		omega = omega.Add(accCmd.Scale(dt))
		q = q.Add(q.Derivative(omega).Scale(dt)).Normalized()

		forward := q.Rotate(physics.Vec3{X: 1})
		return forward, physics.Vec3{}
	}
}

// commandReplayPredictCoastIntercept runs predictCoastInterceptWithAttitude
// with the command-replay closure — the same snapshot/seed contract as
// v1PredictCoastIntercept, used only from logIgnitionPredictorValidation.
func (b *Booster) commandReplayPredictCoastIntercept(snapshotAt float64, nav orbit.NavState, targetAltitude float64,
	seedQ physics.Quaternion, seedOmega physics.Vec3,
) (returnIntercept, bool) {
	sim := b.newLandingEntryCommandReplaySim(snapshotAt, seedQ, seedOmega)
	return b.predictCoastInterceptWithAttitude(nav, targetAltitude, 0, 0, sim)
}

// v1PredictCoastIntercept lets logIgnitionPredictorValidation replay the
// V1a forecast with the attitude and governor state recorded at snapshotAt.
func (b *Booster) v1PredictCoastIntercept(snapshotAt float64, nav orbit.NavState, targetAltitude float64,
	seedQ physics.Quaternion, seedOmega, seedCommandedDir physics.Vec3, seedCommandedRate float64,
) (returnIntercept, bool) {
	sim := b.newLandingEntryAttitudeSim(b.landingAimPoint(), snapshotAt,
		seedQ, seedOmega, seedCommandedDir, seedCommandedRate)
	return b.predictCoastInterceptWithAttitude(nav, targetAltitude, 0, 0, sim)
}
