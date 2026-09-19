package simulator

import (
	"math"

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

func (b *Booster) returnWind(position physics.Vec3, altitude, flightTime float64) physics.Vec3 {
	if b.predictionWind == nil {
		return physics.Vec3{}
	}
	return b.predictionWind.Velocity(position, altitude, b.elapsed+flightTime)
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
	if nav.Altitude <= targetAltitude {
		return returnIntercept{}, false
	}

	mass := nav.Mass
	if mass <= 0 {
		mass = b.dryMass() + b.sensedFuelMass
	}
	if mass <= 0 {
		return returnIntercept{}, false
	}

	radius := b.Config.Diameter / 2
	state := VehicleState{Position: nav.Position, Velocity: nav.Velocity}
	currentAoA := b.bodyAngleOfAttack(nav.AirRelativeVelocity)
	requestedOffset = physics.Clamp(requestedOffset, 0, boosterCoastMaxOffset)
	t, travel := 0.0, 0.0

	for i := 0; i < returnPredictionMaxSteps; i++ {
		altitude := state.Altitude()
		step := returnPredictionHighStep
		if altitude < returnPredictionDenseAlt {
			step = returnPredictionLowStep
		}

		wind := b.returnWind(state.Position, altitude, t)
		air := state.AirRelativeVelocityWithWind(wind)
		speed := air.Norm()
		atm := physics.Atmosphere(altitude)
		density := atm.Density * b.returnDensityFactor()
		mach := 0.0
		if atm.SoundSpeed > 0 {
			mach = speed / atm.SoundSpeed
		}
		q := physics.DynamicPressure(density, speed)
		offset := math.Min(requestedOffset,
			b.predictedCoastAuthority(speed, q, mach))
		aoa := 180 - offset
		if alignTime > 0 && t < alignTime {
			aoa = currentAoA + (aoa-currentAoA)*t/alignTime
		}

		flow := physics.Vec3{}
		if speed > 1e-9 {
			flow = air.Scale(1 / speed)
		}
		fm := ForceModel{
			DryMass:       mass,
			Area:          math.Pi * radius * radius,
			SideArea:      b.Config.FirstStageLength * b.Config.Diameter,
			Wind:          wind,
			DensityFactor: b.returnDensityFactor(),
			AngleOfAttack: aoa,
			BodyAxis:      openLoopBodyAxis(state.Position, flow, aoa),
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
