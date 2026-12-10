package simulator

import (
	"log"
	"math"
	"slices"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
)

// returnIntercept is the state at a descending crossing of a requested
// altitude. It is the common handover contract used by boostback targeting,
// coast guidance and landing-burn ignition prediction.
type returnIntercept struct {
	Position         physics.Vec3
	Velocity         physics.Vec3
	FlightTime       float64
	HorizontalTravel float64
}

const (
	// The upper atmosphere changes slowly enough for a one-second guidance
	// propagation. Below 30 km, where density and wind shear change quickly,
	// the step is reduced. The crossing itself is interpolated inside the
	// last step, so it does not inherit a whole-step position error.
	returnPredictionHighStep = 1.0
	returnPredictionLowStep  = 0.25
	returnPredictionDenseAlt = 30000.0
	returnPredictionMaxSteps = 2400
)

func (b *Booster) returnDensityFactor() float64 {
	if b.predictionDensityFactor <= 0 {
		return 1
	}
	return b.predictionDensityFactor
}

func (b *Booster) returnWind(position physics.Vec3, altitude, elapsed float64) physics.Vec3 {
	if b.predictionWind == nil {
		return physics.Vec3{}
	}
	return b.predictionWind.Velocity(position, altitude, elapsed)
}

// predictedCoastAuthority computes the body offset that the grid fins and RCS
// can statically hold at the predicted point. Both the disturbing body moment
// and fin authority are evaluated for the candidate attitude. This is the
// same moment balance used by the live coast controller, evaluated against
// future q and Mach instead of freezing the value from the current tick.
func (b *Booster) predictedCoastAuthority(speed, dynamicPressure, mach float64) float64 {
	if speed < 1 || dynamicPressure <= 0 {
		return boosterCoastMaxOffset
	}

	shape := physics.AeroShape{
		Length:       b.Config.FirstStageLength,
		Radius:       b.Config.Diameter / 2,
		CenterOfMass: b.centerOfMassFraction(),
	}
	comFromNose := b.centerOfMassFraction() * b.Config.FirstStageLength

	holdable := func(offsetDeg float64) bool {
		alpha := (180 - offsetDeg) * physics.DegToRad
		airBody := physics.Vec3{
			X: speed * math.Cos(alpha),
			Y: speed * math.Sin(alpha),
		}
		available := b.attitude.Config.RCSMoment
		if b.attitude.Surfaces != nil && b.attitude.Surfaces.Count() > 0 {
			available += b.attitude.Surfaces.PitchAuthority(
				airBody, dynamicPressure, mach, comFromNose)
		}
		required := shape.AerodynamicTorque(
			dynamicPressure, airBody, physics.Vec3{}, mach).Norm()
		return required <= available
	}

	if holdable(boosterCoastMaxOffset) {
		return boosterCoastMaxOffset
	}
	if !holdable(0) {
		return 0
	}
	lo, hi := 0.0, boosterCoastMaxOffset
	for i := 0; i < 12; i++ {
		mid := (lo + hi) / 2
		if holdable(mid) {
			lo = mid
		} else {
			hi = mid
		}
	}
	return lo
}

// predictCoastIntercept propagates the unpowered booster in ECI with the same
// gravity, body aerodynamics, wind profile and launch density dispersion as
// the real physics step. requestedOffset is a guidance demand; at every
// predicted step it is clipped by the grid-fin/RCS moment balance at that
// future q and Mach.
func (b *Booster) predictCoastIntercept(nav orbit.NavState, targetAltitude,
	requestedOffset, alignTime float64,
) (returnIntercept, bool) {
	return b.predictCoastInterceptWithAttitude(nav, targetAltitude, requestedOffset, alignTime, nil)
}

// coastAttitudeModel supplies the body axis and fin force in inertial axes
// for the translational integration step.
type coastAttitudeModel func(t, dt float64, position, velocity, air physics.Vec3) (axis, finForce physics.Vec3)

type coastIgnitionForecast struct {
	intercept returnIntercept
	at        float64
	altitude  float64
	planAt    float64
	towerLink bool
}

func (b *Booster) coastIgnitionIntercept(nav orbit.NavState, altitude float64) (returnIntercept, float64, bool) {
	cached := b.coastIgnitionForecast
	age := b.elapsed - cached.at
	if nav.DynamicPressure < coastLateralQEnable {
		if age >= 0 && age < 1.0 && cached.intercept.FlightTime > age &&
			math.Trunc(cached.at) == math.Trunc(b.elapsed) && nav.Altitude > cached.altitude {
			cached.intercept.FlightTime -= age
			return cached.intercept, cached.altitude, true
		}
		intercept, ok := b.predictCoastIntercept(nav, altitude, 180-b.coastAngleOfAttack(nav), b.ignitionAlignDelay(nav))
		if ok {
			b.coastIgnitionForecast = coastIgnitionForecast{
				intercept: intercept, at: b.elapsed, altitude: altitude,
				planAt: b.plan.UpdatedAt, towerLink: b.towerLink,
			}
		}
		return intercept, altitude, ok
	}

	// Keep the predicted crossing epoch fixed while reducing time-to-go
	// by the age of the estimate. Refresh at the diagnostic sample boundary
	// so the logged state and forecast use the same snapshot.
	if age >= 0 && age < returnPredictionLowStep && cached.intercept.FlightTime > age &&
		math.Trunc(cached.at) == math.Trunc(b.elapsed) && cached.planAt == b.plan.UpdatedAt &&
		cached.towerLink == b.towerLink && nav.Altitude > cached.altitude {
		cached.intercept.FlightTime -= age
		return cached.intercept, cached.altitude, true
	}

	mass := nav.Mass
	if mass <= 0 {
		mass = b.dryMass() + b.sensedFuelMass
	}
	intercept, ok := b.predictCoastInterceptWithAttitude(nav, altitude, 0, 0, b.coastIgnitionAttitudeModel(mass))
	b.coastIgnitionForecast = coastIgnitionForecast{
		intercept: intercept, at: b.elapsed, altitude: altitude,
		planAt: b.plan.UpdatedAt, towerLink: b.towerLink,
	}
	return intercept, altitude, ok
}

// coastIgnitionAttitudeModel rolls out the live attitude loop and a private
// copy of the fin actuators. It holds the current coast plan fixed and leaves
// the new lateral fin request out, so guidance sees the residual it must
// correct rather than feeding its own prospective correction back into itself.
func (b *Booster) coastIgnitionAttitudeModel(mass float64) coastAttitudeModel {
	shadow := *b
	shadow.plan = landingPlan{}
	shadow.coastLateralAccelCmd = physics.Vec3{}
	body := *b.flightBody
	shadow.flightBody = &body
	attitude := &body.attitude
	attitude.EngineGimbal = nil
	if b.sensedOrientation.Norm() > 1e-9 {
		attitude.Orientation = b.sensedOrientation
		attitude.Omega = b.sensedOmega
	}
	attitude.SensedOrientation = physics.Quaternion{}
	attitude.HasSensedOmega = false
	if fins := attitude.Surfaces; fins != nil {
		cloned := *fins
		cloned.Deflection = slices.Clone(fins.Deflection)
		cloned.Command = slices.Clone(fins.Command)
		attitude.Surfaces = &cloned
	}

	length := b.Config.FirstStageLength
	com, propellantCenter, propellantLength := b.massLayout()
	input := AttitudeInput{
		Mass:             mass,
		Length:           length,
		Radius:           b.Config.Diameter / 2,
		CenterOfMass:     com / length,
		PropellantMass:   math.Max(0, mass-b.dryMass()),
		PropellantX:      propellantCenter / length,
		PropellantLength: propellantLength / length,
		EngineMass:       b.Config.FirstStage.EngineMass * b.Config.FirstStage.EngineCount,
	}
	return func(t, dt float64, position, velocity, air physics.Vec3) (physics.Vec3, physics.Vec3) {
		altitude := position.Norm() - physics.EarthRadius
		atm := physics.Atmosphere(altitude)
		airspeed := air.Norm()
		frame := physics.NewLocalFrame(position)
		nav := orbit.NavState{
			Position:               position,
			Velocity:               velocity,
			Frame:                  frame,
			GroundRelativeVelocity: velocity.Sub(physics.CorotatingVelocity(position)),
			AirRelativeVelocity:    air,
			Altitude:               altitude,
			DynamicPressure:        physics.DynamicPressure(atm.Density*b.returnDensityFactor(), airspeed),
		}
		shadow.elapsed = b.elapsed + t
		input.TargetOrientation, input.Target = shadow.boosterCoastTarget(nav, dt)
		input.Frame = frame
		input.AirRelative = air
		input.DynamicPressure = nav.DynamicPressure
		input.Mach = machNumber(airspeed, atm.SoundSpeed)
		input.AeroStable = tailFirstInFlow(attitude.Orientation, air)
		attitude.Update(dt, input)

		finForce := physics.Vec3{}
		if attitude.Surfaces != nil {
			finForce = attitude.Orientation.Rotate(attitude.Surfaces.Force)
		}
		return attitude.Orientation.Rotate(physics.Vec3{X: 1}), finForce
	}
}

func (b *Booster) predictCoastInterceptWithAttitude(nav orbit.NavState, targetAltitude,
	requestedOffset, alignTime float64,
	attitudeModel coastAttitudeModel,
) (returnIntercept, bool) {
	state := VehicleState{Position: nav.Position, Velocity: nav.Velocity}
	if state.Altitude() <= targetAltitude {
		return returnIntercept{}, false
	}

	mass := nav.Mass
	if mass <= 0 {
		mass = b.dryMass() + b.sensedFuelMass
	}
	if mass <= 0 {
		return returnIntercept{}, false
	}

	currentAoA := b.bodyAngleOfAttack(nav.AirRelativeVelocity)
	requestedOffset = physics.Clamp(requestedOffset, 0, boosterCoastMaxOffset)
	t, travel := 0.0, 0.0

	for i := 0; i < returnPredictionMaxSteps; i++ {
		altitude := state.Altitude()
		step := returnPredictionHighStep
		if altitude < returnPredictionDenseAlt {
			step = returnPredictionLowStep
		}

		wind := b.returnWind(state.Position, altitude, nav.Time+t)
		air := state.AirRelativeVelocityWithWind(wind)
		speed := air.Norm()
		atm := physics.Atmosphere(altitude)
		density := atm.Density * b.returnDensityFactor()
		mach := 0.0
		if atm.SoundSpeed > 0 {
			mach = speed / atm.SoundSpeed
		}
		q := physics.DynamicPressure(density, speed)
		var axis, finForce physics.Vec3
		aoa := 180.0
		if attitudeModel != nil {
			axis, finForce = attitudeModel(t, step, state.Position, state.Velocity, air)
			if axis != (physics.Vec3{}) {
				aoa = physics.AngleOfAttack(axis, air)
			}
		} else {
			aoa -= math.Min(requestedOffset, b.predictedCoastAuthority(speed, q, mach))
			if alignTime > 0 && t < alignTime {
				aoa = currentAoA + (aoa-currentAoA)*t/alignTime
			}
			axis = openLoopBodyAxis(state.Position, air.Unit(), aoa)
		}
		fm := ForceModel{
			DryMass:       mass,
			Area:          b.aeroFrontalArea(mach),
			SideArea:      b.aeroSideArea(),
			Wind:          wind,
			DensityFactor: b.returnDensityFactor(),
			AngleOfAttack: aoa,
			BodyAxis:      axis,
			FinForce:      finForce,
		}

		prev := state
		prevAlt := altitude
		prevGround := prev.AirRelativeVelocity()
		prevUp := prev.Position.Unit()
		prevHorizontal := prevGround.Sub(prevUp.Scale(prevGround.Dot(prevUp))).Norm()

		next := RK4Step(state, fm, step)
		if !next.Position.IsFinite() || !next.Velocity.IsFinite() {
			return returnIntercept{}, false
		}
		nextAlt := next.Altitude()
		nextGround := next.AirRelativeVelocity()
		nextUp := next.Position.Unit()
		nextHorizontal := nextGround.Sub(nextUp.Scale(nextGround.Dot(nextUp))).Norm()

		if prevAlt > targetAltitude && nextAlt <= targetAltitude &&
			next.Velocity.Dot(nextUp) < 0 {
			frac := 1.0
			if drop := prevAlt - nextAlt; drop > 0 {
				frac = physics.Clamp((prevAlt-targetAltitude)/drop, 0, 1)
			}
			position := prev.Position.Add(next.Position.Sub(prev.Position).Scale(frac))
			velocity := prev.Velocity.Add(next.Velocity.Sub(prev.Velocity).Scale(frac))
			travel += (prevHorizontal + (nextHorizontal-prevHorizontal)*frac/2) * step * frac
			return returnIntercept{
				Position:         position,
				Velocity:         velocity,
				FlightTime:       t + step*frac,
				HorizontalTravel: travel,
			}, true
		}

		travel += (prevHorizontal + nextHorizontal) * step / 2
		state = next
		t += step
	}
	return returnIntercept{}, false
}

// shouldEndBoostback compares the two states reachable after engine rundown:
// cutting now or burning for one more guidance tick before cutting.
func (b *Booster) shouldEndBoostback(nav orbit.NavState, dt float64) bool {
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 || dt <= 0 || b.elapsed-b.boostbackGroupStartedAt < 2.0 {
		return false
	}
	if err, ok := b.boostbackAlignmentError(nav); ok && err > 20*physics.DegToRad {
		return false
	}
	if b.sensedOmega.Norm() > 2.5*physics.DegToRad {
		return false
	}
	thrustAccel := b.sensedThrustDirection().Unit().Scale(b.propulsion.TotalThrust / mass)
	target := b.Config.BoosterTargetApoapsis
	if target > 0 && nav.RadialVelocity > 0 && nav.Elements.Elliptical &&
		nav.Altitude+1000 < target && nav.Elements.ApoapsisAltitude > target {
		if miss, _, ok := b.boostbackHandoverErrors(nav); !ok || miss.Dot(b.boostbackReturnDirection(nav)) < 0 {
			return false
		}
	}
	now := boostbackRundownState(nav, thrustAccel, 0)
	next := boostbackRundownState(nav, thrustAccel, dt)
	nowScore, nowOK := b.boostbackCutoffScore(now)
	nextScore, nextOK := b.boostbackCutoffScore(next)
	if !nowOK || nextOK && nextScore < nowScore {
		return false
	}
	if nextOK {
		log.Printf("📐 Прогноз отсечки бустбэка: поправка сейчас %.2f м/с, через такт %.2f м/с, "+
			"апогей после затухания тяги %.2f км", nowScore, nextScore, now.Elements.ApoapsisAltitude/1000)
	}
	return true
}

func boostbackRundownState(nav orbit.NavState, thrustAccel physics.Vec3, extraBurn float64) orbit.NavState {
	// Freeze the measured thrust axis over the short rundown. Chamber thrust
	// is approximated as a linear ramp from the measured value to zero.
	tail := boostbackShutdownTail
	span := extraBurn + tail
	gravity := physics.GravityAcceleration(nav.Position)
	deltaV := thrustAccel.Scale(extraBurn + tail/2)
	thrustTravel := thrustAccel.Scale(extraBurn*extraBurn/2 + extraBurn*tail + tail*tail/3)
	position := nav.Position.Add(nav.Velocity.Scale(span)).Add(gravity.Scale(span * span / 2)).Add(thrustTravel)
	velocity := nav.Velocity.Add(gravity.Scale(span)).Add(deltaV)
	wind := nav.GroundRelativeVelocity.Sub(nav.AirRelativeVelocity)
	return orbit.NewNavState(position, velocity, wind, nav.Mass, 0, nav.ISP, nav.Time+span, nav.Phase)
}

const boostbackHandoverAltitude = 2000.0

// boostbackHandoverForecast projects the zero-effort miss at the landing-burn
// handover gate: unpowered atmospheric coast down to the nominal ignition
// altitude plus ½·velErr·tBurn of horizontal braking travel relative to the
// chopstick mouth (+captureHandoverAlongOffset).
func (b *Booster) boostbackHandoverForecast(nav orbit.NavState, fromElapsed, alignDelay float64) (miss physics.Vec3, flightTime float64, ok bool) {
	intercept, ok := b.predictCoastIntercept(nav, boostbackHandoverAltitude, 0, alignDelay)
	if !ok {
		return physics.Vec3{}, 0, false
	}
	posErr, velErr := b.interceptToIgnitionState(intercept, fromElapsed, nav.Frame)
	ignGround := intercept.Velocity.Sub(physics.CorotatingVelocity(intercept.Position))
	ignDescent := math.Max(-ignGround.Dot(intercept.Position.Unit()), 50.0)
	tBurn := physics.Clamp(2*math.Max(boostbackHandoverAltitude-b.tower.CatchHeight, 100.0)/(ignDescent+captureContactSpeed), 8.0, 26.0)

	mouthBias := physics.Vec3{}
	if b.abortReason == landingAbortNone && b.tower.along != (physics.Vec3{}) {
		alongECI := physics.ECEFToECI(b.tower.along, fromElapsed+intercept.FlightTime)
		me, mn, _ := nav.Frame.Decompose(alongECI.Scale(captureHandoverAlongOffset))
		mouthBias = nav.Frame.East.Scale(me).Add(nav.Frame.North.Scale(mn))
	}
	zem := posErr.Sub(mouthBias).Add(velErr.Scale(0.5 * tBurn))
	return zem, intercept.FlightTime + 0.5*tBurn, true
}

func (b *Booster) boostbackCutoffScore(nav orbit.NavState) (float64, bool) {
	miss, flightTime, ok := b.boostbackHandoverForecast(nav, nav.Time, b.ignitionAlignDelay(nav))
	if !ok || flightTime <= 0 {
		return 0, false
	}
	lateral := miss.Norm() / flightTime

	// Express both errors as equivalent velocity corrections. The radial
	// term comes from orbital energy and angular momentum at the target
	// apogee. Additional braking can leave the return arc too low.
	target := b.Config.BoosterTargetApoapsis
	if target <= 0 {
		return lateral, true
	}
	const (
		minReturnApogee = 80000.0
		maxReturnApogee = 122000.0
	)
	r := nav.Position.Norm()
	vt := nav.TransverseVelocity
	radialExcess := 0.0
	rCeil := physics.EarthRadius + math.Max(maxReturnApogee, nav.Altitude+1000)
	if r < rCeil {
		cRatio := r / rCeil
		radialAtCeil := math.Sqrt(math.Max(0, 2*physics.GM*(1/r-1/rCeil)-vt*vt*(1-cRatio*cRatio)))
		if nav.RadialVelocity > radialAtCeil {
			radialExcess = nav.RadialVelocity - radialAtCeil
		}
	}
	if target > minReturnApogee {
		rFloor := physics.EarthRadius + minReturnApogee
		if r < rFloor {
			fRatio := r / rFloor
			radialAtFloor := math.Sqrt(math.Max(0, 2*physics.GM*(1/r-1/rFloor)-vt*vt*(1-fRatio*fRatio)))
			if nav.RadialVelocity < radialAtFloor {
				radialExcess = math.Max(radialExcess, radialAtFloor-nav.RadialVelocity)
			}
		}
	}
	return math.Hypot(lateral, radialExcess), true
}
