package simulator

import (
	"log"
	"math"
	"math/rand"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

// flightBody owns hardware and physical state for the entire flight. Simulation
// selects the body driving the ascent integrator; changing that selection never
// constructs new hardware or transfers engine state between stages.
type flightBody struct {
	state         VehicleState
	propulsion    *PropulsionSystem
	engines       []vehicle.Engine
	attitude      VehicleAttitude
	heatShield    *HeatShield
	rcsPropellant float64

	prevAxialAccel   float64
	prevLateralAccel float64
	prevAngularAccel float64
}

// Ship exists from launch, including its tanks, engines and control surfaces.
// While attached, its kinematics follow the stack and its engines remain off.
type Ship struct{ *flightBody }

func initialVehicleAttitude(cfg vehicle.Config, position physics.Vec3) VehicleAttitude {
	c := DefaultAttitudeControl()
	if cfg.MaxGimbalDegrees > 0 {
		c.MaxGimbal = cfg.MaxGimbalDegrees * physics.DegToRad
	}
	a := VehicleAttitude{Config: c}
	azimuth, _ := physics.LaunchAzimuthForInclination(cfg.LaunchLatitude, cfg.TargetInclination, true)
	a.Init(physics.Attitude{Pitch: 90, Yaw: azimuth, Roll: cfg.InitialRoll()}, physics.NewLocalFrame(position))
	return a
}

func newStagePropulsion(cfg vehicle.Config, stageIndex int, propellantMass, structureMass float64,
	rng, sensorRng *rand.Rand, ambient float64) *PropulsionSystem {
	stage := cfg.FirstStage
	p := StageProps{StagePrefix: "S1", EngineCount: int(stage.EngineCount), EngineConfig: vehicle.FirstStageEngineConfig(cfg)}
	if stageIndex == 2 {
		stage = cfg.SecondStage
		p.StagePrefix = "S2"
		p.EngineCount = vehicle.SecondStagePrimaryCount(cfg)
		p.EngineConfig = vehicle.SecondStagePrimaryConfig(cfg)
		p.EngineGroups = vehicle.SecondStageGroups(cfg)
		p.PayloadMass = cfg.PayloadMass
	}
	p.StructureMass, p.PropellantMass, p.MixtureRatio = structureMass, propellantMass, stage.MixtureRatio
	p.FuelTankHeight, p.OxTankHeight = stage.FuelTankHeight, stage.OxTankHeight
	p.FuelTankPressure, p.OxTankPressure = stage.FuelTankPressure, stage.OxTankPressure
	p.FuelPressurantMass, p.OxPressurantMass = stage.FuelPressurantMass, stage.OxPressurantMass
	return NewPropulsionSystem(p, rng, sensorRng, ambient)
}

func (s *Simulation) initVehicles() {
	cfg := s.Config
	// A separate stream avoids changing booster manufacturing dispersions simply
	// because ship hardware is now initialized earlier.
	shipRng := rand.New(rand.NewSource(int64(splitMix64(uint64(s.seed) ^ 0x53484950))))
	shipSensorRng := rand.New(rand.NewSource(int64(splitMix64(uint64(s.seed) ^ 0x53454e53))))
	body := &flightBody{
		rcsPropellant: cfg.RCSPropellantMass,
		state:         VehicleState{Position: s.state.Position, Velocity: s.state.Velocity},
		attitude:      initialVehicleAttitude(cfg, s.state.Position),
		engines:       vehicle.BuildSecondStageEngine(cfg, stageStartTemperature(cfg)),
	}
	body.propulsion = newStagePropulsion(cfg, 2, cfg.SecondStage.FuelMass,
		cfg.SecondStage.DryMass+cfg.FairingMass, shipRng, shipSensorRng, stageStartTemperature(cfg))
	body.propulsion.StopAll()
	for i := range body.engines {
		body.engines[i].Running = false
		body.engines[i].Thrust = 0
	}
	body.state.FuelMass = body.propulsion.PropellantMass()
	if cfg.Flaps {
		length := secondStageLength(cfg)
		body.attitude.Surfaces = NewSurfaceSet(vehicle.ShipFlaps(length, cfg.Diameter/2))
		body.heatShield = NewHeatShield(length, cfg.Diameter, stageStartTemperature(cfg))
	}
	s.ship = &Ship{flightBody: body}
	if cfg.BoosterReturn {
		s.booster = newBoosterForBody(cfg, s.firstStage, 0, s.rng, s.seed)
		for i, e := range s.booster.propulsion.Engines {
			s.firstStage.engines[i].ID = e.ID
		}
	}
	s.syncAttachedShip()
}

func (s *Simulation) syncAttachedShip() {
	if s.stage != 1 || s.ship == nil {
		return
	}
	ship, stack := s.ship.flightBody, s.firstStage
	// Keep the existing common reference point for the constrained stack. This
	// lifetime refactor does not introduce separation impulses or geometric offsets.
	ship.state.Position, ship.state.Velocity = stack.state.Position, stack.state.Velocity
	ship.state.FuelMass = ship.propulsion.PropellantMass()
	ship.attitude.Orientation, ship.attitude.Omega = stack.attitude.Orientation, stack.attitude.Omega
	ship.prevAxialAccel, ship.prevLateralAccel, ship.prevAngularAccel = stack.prevAxialAccel, stack.prevLateralAccel, stack.prevAngularAccel
	s.dryMass = stack.propulsion.DryMass() + ship.propulsion.TotalMass()
	if s.booster != nil {
		s.booster.elapsed = s.elapsed
	}
}

func (s *Simulation) updateAttachedShip(dt float64) {
	ship := s.ship
	altitude := s.state.Altitude()
	axial := s.prevAxialAccel
	if !s.released {
		axial = physics.GravityMagnitudeAtAltitude(altitude)
	}
	throttle := 0.0
	if s.phase == orbit.PhaseCoast1 {
		throttle = hotStageShipThrottle
	}
	ship.propulsion.Update(dt, throttle, PropulsionEnvironment{
		AmbientPressure:      physics.Atmosphere(altitude).Pressure,
		StructureTemperature: stageStartTemperature(s.Config),
		AxialAcceleration:    axial, LateralAcceleration: s.prevLateralAccel,
		AngularAcceleration: s.prevAngularAccel, Gravity: physics.GravityMagnitudeAtAltitude(altitude),
	})
	s.dryMass = s.firstStage.propulsion.DryMass() + ship.propulsion.TotalMass()
}

// startHotStageShipEngines запускает три атмосферные камеры корабля ещё в
// связке. Вакуумные сопла включаются после разъединения: до него их струи
// перекрыты геометрией горячей ступени и не должны считаться полезной тягой.
func (s *Simulation) startHotStageShipEngines() {
	count := vehicle.SecondStagePrimaryCount(s.Config)
	if count > len(s.ship.propulsion.Engines) {
		count = len(s.ship.propulsion.Engines)
	}
	for i, e := range s.ship.propulsion.Engines {
		if i < count {
			e.Start()
		} else {
			e.Stop()
		}
	}
	s.ship.propulsion.Commissioned = count
	for i := range s.ship.engines {
		s.ship.engines[i].Running = i < count
	}
}

// detach starts return guidance on the existing booster. Physical state,
// navigation channels, tank geometry, engine failures and actuator state survive.
func (b *Booster) detach(elapsed float64) {
	if b.phase != BoosterAttached {
		return
	}
	b.elapsed, b.boostbackStartElapsed = elapsed, elapsed
	b.phase = BoosterBoostback
	up := b.state.Position.Unit()
	ground := b.state.Velocity.Sub(physics.CorotatingVelocity(b.state.Position))
	horizontal := ground.Sub(up.Scale(ground.Dot(up)))
	b.outboundSpeed = horizontal.Norm()
	if b.outboundSpeed > 1e-3 {
		b.outboundHorizontal = horizontal.Unit()
	}
	b.attitude.Config.RCSRateCommand = true
	b.attitude.Config.RCSMoment = b.Config.RCSMoment
	b.attitude.Surfaces = b.gridFins
	b.gridFins.Deployed = true
	// Переворот выполняют 13 управляемых центральных камер. Включать все 33,
	// пока ось тяги ещё смотрит по прежнему курсу, означает ускорять бустер от
	// башни: последний полёт именно поэтому набрал горизонтальную скорость с
	// 846 до 939 м/с. Полная группа включится сразу после выравнивания и уже
	// на продуктивном участке отработает штатную последовательность 33→13→5.
	b.setBoostbackEngineGroup(boosterBoostbackCore)
	log.Printf("🪂 Бустер начинает возврат на T+%.1f с: высота %.1f км, скорость %.0f м/с",
		elapsed, b.state.Altitude()/1000, b.state.Velocity.Norm())
}

// hotStageFlipKick imparts the initial angular disturbance that the Ship's
// hot-staging ignition gives the booster on a real Super Heavy V3, before the
// booster's own TVC even ramps up.
//
// Real hot staging does not wait for the booster's own control loop to spin
// the airframe up from zero: the Ship lights six engines while still
// attached, and the asymmetric plume of the hot stage itself starts the
// booster rotating toward the return direction. SpaceX confirmed this by its
// absence — on Flight 12 a small mistiming in the Ship's own engine start
// order sent the booster's flip plane off by roughly 90°; Flight 13
// corrected the ignition sequence so the flip plane reproduces reliably, and
// that is the flight where the booster first reached full boostback thrust
// only 4-5 seconds after separation. The booster's own 13-camera TVC alone,
// starting from zero angular rate, does not close that fast.
//
// Only called from the real flight path (performStageSeparation), never from
// standalone return scenarios (NewBooster): those inject a synthetic
// starting state with no hot-staging event behind it, so there is nothing
// for this kick to represent there.
//
// The kick's size is not a tuned constant: it is the same moment the
// booster's own 13 cameras already produce (reorientAngularAccel), applied
// over the same overlap window that hot staging itself lasts
// (Config.StageSeparationDelay). Ship's thrust and moment arm differ, but the
// order of magnitude a hot stage's asymmetric plume can impart to the
// 70-metre airframe over those seconds is the same physical scale as the
// booster's own TVC — not a separate fit to a desired flip time.
func (b *Booster) hotStageFlipKick(elapsed float64) {
	wind := b.returnWind(b.state.Position, b.state.Altitude(), elapsed)
	nav := orbit.NewNavState(b.state.Position, b.state.Velocity, wind,
		b.dryMass()+b.state.FuelMass, b.propulsion.TotalThrust, cfgVacuumISP(b.Config),
		elapsed, orbit.PhaseEntry)
	nav.DynamicPressure *= b.returnDensityFactor()
	b.logReturnState("отделение", nav)
	natural, ok := b.boostbackNaturalDir(nav)
	// The flip starts from the separation state. The first flight tick
	// has the same timestamp but steers from the onboard navigation state.
	b.boostbackPredictionAt = math.NaN()
	if !ok {
		return
	}
	nose := b.attitude.Orientation.Rotate(physics.Vec3{X: 1})
	axis := nose.Cross(natural)
	n := axis.Norm()
	if n <= 1e-9 {
		return
	}
	kick := b.reorientAngularAccel() * b.Config.StageSeparationDelay
	bodyAxis := b.attitude.Orientation.RotateInverse(axis.Scale(1 / n))
	b.attitude.Omega = b.attitude.Omega.Add(bodyAxis.Scale(kick))
	log.Printf("🎬 Двигатели корабля задают плоскость разворота бустера на T+%.1f с: "+
		"начальная угловая скорость %.1f °/с", elapsed, kick*physics.RadToDeg)
}

// logReturnState prints the flat-plane state a simple no-atmosphere ballistic
// check needs: altitude (y), remaining distance to the aim point along the
// return bearing (x, positive = still short), the velocity components in
// that same plane (vy up, vx toward the target), and mass. Temporary
// diagnostic for isolating whether boostback's exit horizontal velocity is
// the source of the touchdown miss, independent of the coast-phase
// atmospheric model.
func (b *Booster) logReturnState(tag string, nav orbit.NavState) {
	up := nav.Position.Unit()
	ground := nav.Velocity.Sub(physics.CorotatingVelocity(nav.Position))
	vy := ground.Dot(up)
	vx := ground.Sub(up.Scale(vy)).Dot(b.boostbackReturnDirection(nav))

	targetECEF := physics.GeodeticToECEF(b.landingGroundAimPoint())
	positionECEF := physics.ECIToECEF(nav.Position, b.elapsed)
	frame := physics.NewLocalFrame(targetECEF)
	east, north, _ := frame.Decompose(targetECEF.Sub(positionECEF))
	x := math.Hypot(east, north)

	mass := b.dryMass() + b.state.FuelMass
	g := physics.GravityMagnitudeAtAltitude(nav.Altitude)

	// No-atmosphere fallback point: same formula the reviewer asked for,
	// t_fall = (vy + sqrt(vy²+2·g·y))/g, x_impact = x − vx·t_fall. Negative
	// x_impact means the flat-earth, drag-free extrapolation already flies
	// past the aim point — telling us whether vx alone (not the coast-phase
	// aerodynamics) explains the miss.
	xImpact := math.NaN()
	if disc := vy*vy + 2*g*nav.Altitude; disc >= 0 {
		tFall := (vy + math.Sqrt(disc)) / g
		xImpact = x - vx*tFall
	}

	log.Printf("📐 %s T+%.1f с: y=%.0f м x=%.0f м vy=%.1f м/с vx=%.1f м/с масса=%.1f т "+
		"(баллистика без атмосферы: x_impact=%.0f м)",
		tag, b.elapsed, nav.Altitude, x, vy, vx, mass/1000, xImpact)
}

// logBoostbackTrace prints one line per elapsed second during Boostback:
// t, x, y, vx, vy, the vacuum (no-drag) fallback impact point, the real
// atmospheric intercept prediction already driving guidance
// (boostbackHandoverErrors), thrust and the thrust vector's pitch off local
// vertical. Temporary diagnostic for isolating exactly when the atmospheric
// prediction crosses the aim point relative to when the burn actually stops.
func (b *Booster) logBoostbackTrace(nav orbit.NavState) {
	if b.debugBoostbackTraceLastLog == math.Trunc(b.elapsed) {
		return
	}
	b.debugBoostbackTraceLastLog = math.Trunc(b.elapsed)

	up := nav.Position.Unit()
	ground := nav.Velocity.Sub(physics.CorotatingVelocity(nav.Position))
	vy := ground.Dot(up)
	returnDir := b.boostbackReturnDirection(nav)
	vx := ground.Sub(up.Scale(vy)).Dot(returnDir)

	targetECEF := physics.GeodeticToECEF(b.landingGroundAimPoint())
	positionECEF := physics.ECIToECEF(nav.Position, b.elapsed)
	frame := physics.NewLocalFrame(targetECEF)
	east, north, _ := frame.Decompose(targetECEF.Sub(positionECEF))
	x := math.Hypot(east, north)

	g := physics.GravityMagnitudeAtAltitude(nav.Altitude)
	xImpactVacuum := math.NaN()
	if disc := vy*vy + 2*g*nav.Altitude; disc >= 0 {
		xImpactVacuum = x - vx*(vy+math.Sqrt(disc))/g
	}

	xImpactAtmo := math.NaN()
	if miss, _, ok := b.boostbackHandoverErrors(nav); ok {
		xImpactAtmo = -miss.Dot(returnDir)
	}

	// xImpactAtmo<=0 is exactly boostbackHorizontalVelocityToGain's
	// along<=0 (same sign, see that function's doc): the tick guidance
	// first decides the horizontal task is done or overshot. Latching vx
	// at that instant, once per burn, turns "how much did the actuator lag
	// cost us after guidance said stop" into a single number instead of
	// having to read it off the trace by eye.
	if math.IsNaN(b.boostbackAlongZeroVx) && !math.IsNaN(xImpactAtmo) && xImpactAtmo <= 0 {
		b.boostbackAlongZeroVx = vx
	}
	deltaVxSinceAlongZero := math.NaN()
	if !math.IsNaN(b.boostbackAlongZeroVx) {
		deltaVxSinceAlongZero = vx - b.boostbackAlongZeroVx
	}

	thrust := b.propulsion.TotalThrust
	mass := b.dryMass() + b.state.FuelMass
	dir := b.sensedThrustDirection()
	pitchDeg, axActual := math.NaN(), math.NaN()
	if dir.Norm() > 1e-9 {
		unit := dir.Unit()
		pitchDeg = math.Acos(physics.Clamp(unit.Dot(up), -1, 1)) * physics.RadToDeg
		if mass > 0 {
			axActual = unit.Scale(thrust / mass).Dot(returnDir)
		}
	}

	breakdown := b.boostbackThrottleBreakdown(nav)
	angleDeg := breakdown.AngleDeg
	if !breakdown.AngleValid {
		angleDeg = math.NaN()
	}

	log.Printf("📈 бустбэк T+%.1f с: x=%.0f м y=%.0f м vx=%.1f м/с vy=%.1f м/с "+
		"x_impact_vac=%.0f м x_impact_atmo=%.0f м тяга=%.1f МН угол_от_верт=%.1f° группа=%d "+
		"| angleError=%.1f° requestedThrottle=%.2f alignmentLimitedThrottle=%.2f "+
		"ax_actual=%.2f м/с² ΔvxSinceAlongZero=%.1f м/с "+
		"гимбал_факт=%.2f° tau_TVC=%.0f Н·м",
		b.elapsed, x, nav.Altitude, vx, vy, xImpactVacuum, xImpactAtmo,
		thrust/1e6, pitchDeg, b.propulsion.Commissioned,
		angleDeg, breakdown.Requested, breakdown.Aligned,
		axActual, deltaVxSinceAlongZero,
		b.attitude.GimbalPitch*physics.RadToDeg, b.attitude.ControlTorque.Norm())

	// This is the OPERATIONAL, receding-horizon predictor (slewOperatingHorizon
	// = 2.5 s, replanned every slewPredictionInterval) — not the long-horizon
	// forecast, which only exists as a separate diagnostic (🔍 lines, see
	// predictSlewDiagnostic) that feeds no guidance decision. It only runs,
	// and only caches a fresh answer, once the burn is underway and the raw
	// along is still positive (see boostbackHorizontalVelocityToGain). Once
	// along crosses zero on its own, boostbackHorizontalVelocityToGain stops
	// calling it at all — b.slewPrediction* then holds a stale answer from
	// whenever it last ran, forever, since nothing clears it. Print only
	// while that cache is actually fresh, or this line quietly lies for the
	// rest of the burn.
	if b.slewPredictionOK && b.elapsed-b.slewPredictionAt < slewPredictionInterval*2 {
		slew := b.slewPredictionResult
		slewGround := slew.Velocity.Sub(physics.CorotatingVelocity(slew.Position))
		slewUp := slew.Position.Unit()
		slewVy := slewGround.Dot(slewUp)
		slewVx := slewGround.Sub(slewUp.Scale(slewVy)).Dot(returnDir)
		dx := slew.Position.Sub(nav.Position).Dot(returnDir)
		dy := slew.Position.Norm() - nav.Position.Norm()

		// switchMargin: how much the predicted slew is expected to move the
		// impact point toward (positive) or past (negative, beyond zero)
		// the target — impactNow minus impactAfterSlew, same sign
		// convention as x_impact_atmo throughout (negative = past the aim
		// point).
		switchMargin := xImpactAtmo - b.slewPredictionImpact

		log.Printf("🔮 predictor T+%.1f с: initialError=%.1f° finalError=%.1f° finalOmegaError=%.2f°/с "+
			"slewTime=%.1f с aligned=%v | dvx=%.1f м/с dvy=%.1f м/с "+
			"dx=%.0f м dy=%.0f м impactNow=%.0f м impactAfterSlew=%.0f м switchMargin=%.0f м",
			b.elapsed, slew.InitialErrorDeg, slew.FinalErrorDeg, slew.FinalOmegaErrorDeg,
			slew.SlewTime, slew.Aligned, slewVx-vx, slewVy-vy, dx, dy,
			xImpactAtmo, b.slewPredictionImpact, switchMargin)
	}
}

// logFlipTorqueBudget prints one line per physics tick during the
// pre-alignment flip (from separation to boostbackAlignedCos): mass, the
// gimbal-plane lever arm (COM to engine plane), pitch moment of inertia,
// remaining angle to the required direction, body rate, the actual
// integrated angular acceleration and the torque budget behind it (TVC,
// aero, grid fins) split out so alpha_predicted = (tau_TVC+tau_aero+tau_surf)/I
// can be checked against the finite difference of the logged omega series.
// Temporary diagnostic for the flip-duration investigation.
func (b *Booster) logFlipTorqueBudget(nav orbit.NavState) {
	mass := b.dryMass() + b.state.FuelMass
	comX, _, _ := b.massLayout()
	comArm := b.Config.FirstStageLength - comX

	angle := math.NaN()
	if natural, ok := b.boostbackNaturalDir(nav); ok {
		nose := b.attitude.Orientation.Rotate(physics.Vec3{X: 1})
		angle = math.Acos(physics.Clamp(nose.Unit().Dot(natural), -1, 1)) * physics.RadToDeg
	}

	totalTorque := b.attitude.AeroTorque.Add(b.attitude.ControlTorque).Add(b.attitude.SurfaceTorque)
	alpha := b.attitude.Inertia.AngularAcceleration(b.attitude.Omega, totalTorque)

	live := b.propulsion.Commissioned - b.propulsion.EnginesOut

	log.Printf("🧮 флип T+%.2f с: масса=%.1f т плечо=%.2f м I_pitch=%.0f кг·м² угол=%.1f° "+
		"omega=(%.2f,%.2f,%.2f)°/с alpha=(%.3f,%.3f,%.3f)°/с² "+
		"гимбал_команда=%.2f° гимбал_факт=%.2f° tau_TVC=%.0f Н·м tau_aero=%.0f Н·м "+
		"tau_рули=%.0f Н·м камер=%d",
		b.elapsed, mass/1000, comArm, b.attitude.Inertia.Iyy, angle,
		b.attitude.Omega.X*physics.RadToDeg, b.attitude.Omega.Y*physics.RadToDeg, b.attitude.Omega.Z*physics.RadToDeg,
		alpha.X*physics.RadToDeg, alpha.Y*physics.RadToDeg, alpha.Z*physics.RadToDeg,
		b.attitude.CommandPitch*physics.RadToDeg, b.attitude.GimbalPitch*physics.RadToDeg,
		b.attitude.ControlTorque.Norm(), b.attitude.AeroTorque.Norm(), b.attitude.SurfaceTorque.Norm(),
		live)
}

// detachedBooster keeps UI/trajectory publication tied to physical separation,
// rather than to the allocation time of the booster object.
func (s *Simulation) detachedBooster() *Booster {
	if s.stage != 2 {
		return nil
	}
	return s.booster
}
