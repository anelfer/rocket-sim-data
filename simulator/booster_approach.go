package simulator

import (
	"math"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

// Both the coast attitude target and ignition threshold must use the
// same handover speed and simultaneous two-axis acceleration budget.
func highGroupExitSpeed(descent float64) float64 {
	return math.Min(descent, math.Max(0.38*descent, 95))
}

func transferAcceleration(g float64) float64 {
	return math.Max(1.32*g*math.Tan(gfoldMaxTilt), 6)
}

// Prepare the body before ignition. With two constant-acceleration legs,
// the intermediate horizontal velocity v satisfies
// 2*range + (v0+v)*t13 + (v+vGate)*tNext = 0, on both axes at once.
func (b *Booster) approachDirection(nav orbit.NavState, natural physics.Vec3) physics.Vec3 {
	// Blend during the approximate 2% settling time of the attitude loop.
	t := b.coastPredTgo
	bw := b.attitude.Config.Bandwidth
	if t <= 0 || bw <= 0 || t > 4/bw || b.abortReason != landingAbortNone || nav.RadialVelocity >= 0 {
		return natural
	}
	g := physics.GravityMagnitudeAtAltitude(nav.Altitude)
	maxThrust := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure) * boosterLandingHigh / (b.dryMass() + b.sensedFuelMass)
	a := landingIgnitionVerticalRatioTarget * (maxThrust - g + b.dragDecel(nav))
	v0 := -nav.RadialVelocity
	v1 := highGroupExitSpeed(v0)
	if a <= 0 || v1 >= v0 {
		return natural
	}
	along := physics.ECEFToECI(b.tower.along, b.elapsed+t)
	along = along.Sub(nav.Frame.Up.Scale(along.Dot(nav.Frame.Up)))
	vel := b.coastPredVelErr
	pos := b.coastPredPosErr.Sub(along.Scale(captureHandoverAlongOffset)).Add(vel.Scale(b.landingSpoolDelay()))
	gate := along.Scale(-captureHandoverAlongSpeed)
	t1 := (v0 - v1) / a
	vSwitch := transferVelocity(pos, vel, gate, t1, (a+g)*math.Tan(gfoldMaxTilt), transferAcceleration(g))
	aim := nav.Frame.Up.Add(vSwitch.Sub(vel).Scale(1 / ((a + g) * t1))).Unit()
	upwind := nav.AirRelativeVelocity.Unit().Scale(-1)
	angle := math.Acos(physics.Clamp(upwind.Dot(aim), -1, 1))
	if angle > b.coastLeanAuthority*physics.DegToRad {
		aim = physics.QuaternionFromAxisAngle(upwind.Cross(aim), b.coastLeanAuthority*physics.DegToRad).Rotate(upwind)
	}
	return natural.Add(aim.Sub(natural).Scale(1 - smoothstep(0, 4/bw, t))).Unit()
}

// For a given second leg duration, closure fixes the velocity at the
// switch. Find the shortest leg whose braking fits the tilt cone.
func transferVelocity(pos, vel, gate physics.Vec3, t1, amax1, amax2 float64) physics.Vec3 {
	if t1 <= 0 || amax1 <= 0 || amax2 <= 0 {
		return vel
	}
	v := func(t float64) physics.Vec3 {
		return pos.Scale(-2).Sub(vel.Scale(t1)).Sub(gate.Scale(t)).Scale(1 / (t1 + t))
	}
	fits := func(t float64) bool { return v(t).Sub(gate).Norm() <= amax2*t }
	lo, hi := 0.0, 1.0
	for !fits(hi) && hi < 256 {
		hi *= 2
	}
	for hi-lo > 0.01 {
		mid := (lo + hi) / 2
		if fits(mid) {
			hi = mid
		} else {
			lo = mid
		}
	}
	return vel.Add(limitResponse(v(hi).Sub(vel), amax1*t1))
}
