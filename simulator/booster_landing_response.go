package simulator

import (
	"math"

	"rocketTelemetrySim/simulator/orbit/gfold"
	"rocketTelemetrySim/simulator/physics"
)

// landingResponse is a local, small-angle pitch/yaw model. All components
// are in the Earth-fixed landing frame. Deflecting a nozzle gives an
// immediate lateral force and an opposite angular acceleration about the CG.
type landingResponse struct {
	axis, rate, nozzle                                         physics.Vec3
	lever, bandwidth, damping, maxAlpha, maxGimbal, gimbalRate float64
}

func (b *Booster) landingResponse(f landingFrame) (landingResponse, bool) {
	mass := b.dryMass() + b.sensedFuelMass
	inertia := b.attitude.Inertia.Iyy
	arm := b.gimbalArm()
	cfg := b.attitude.Config
	if mass <= 0 || inertia <= 0 || arm <= 0 || cfg.Bandwidth <= 0 || cfg.MaxGimbal <= 0 || cfg.GimbalRate <= 0 {
		return landingResponse{}, false
	}
	body := b.sensedOrientation.Rotate(physics.Vec3{X: 1})
	dir := b.sensedThrustDirection()
	if body.Norm() < 0.9 || dir.Norm() < 0.9 {
		return landingResponse{}, false
	}
	axis := f.projectVelocity(body, b.elapsed)
	rate := f.projectVelocity(b.sensedOrientation.Rotate(b.sensedOmega), b.elapsed).Sub(f.rotationVector()).Cross(axis)
	return landingResponse{axis: axis, rate: rate, nozzle: f.projectVelocity(dir, b.elapsed).Sub(axis),
		lever: inertia / (mass * arm), bandwidth: cfg.Bandwidth, damping: cfg.Damping, maxAlpha: cfg.MaxAngularAccel,
		maxGimbal: cfg.MaxGimbal, gimbalRate: cfg.GimbalRate}, true
}

func limitResponse(v physics.Vec3, maxNorm float64) physics.Vec3 {
	if n := v.Norm(); n > maxNorm && n > 0 {
		return v.Scale(maxNorm / n)
	}
	return v
}

// trackCaptureGate closes the lateral loop on the centre of percussion.
// In the local pitch/yaw model the nozzle contribution to acceleration is
// -L*d²axis/dt², L = I/(mass*arm). Tracking x+L*axis removes the initial motion
// opposite to a turn. Use the same point as captureThrust at handover.
func (r landingResponse) trackCaptureGate(st gfold.State, gate, cmd physics.Vec3) physics.Vec3 {
	h := math.Max(st.Position.Z, 0)
	t := 2 * h / (math.Max(-st.Velocity.Z, 0) + fastGateDescent)
	const (
		minHorizon = 4.0 // leave time for both rotation and braking
		blendTime  = 5.0
	)
	weight := smoothstep(0, blendTime, minHorizon+blendTime-t)
	if weight == 0 {
		return cmd
	}
	position := st.Position.Add(r.axis.Scale(r.lever))
	velocity := st.Velocity.Add(r.rate.Scale(r.lever))
	// Initial acceleration of the cubic satisfying the position and
	// velocity boundary conditions at the moving handover point.
	horizon := math.Max(t, minHorizon)
	accel := position.Scale(-6 / (horizon * horizon)).Sub(velocity.Scale(4 / horizon)).Sub(gate.Scale(2 / horizon))
	align := physics.Clamp((5-t)/3, 0, 1)
	accel = accel.Sub(r.axis.Scale(math.Max(cmd.Z, 0) * 0.75 * align))
	cmd.X += weight * (accel.X - cmd.X)
	cmd.Y += weight * (accel.Y - cmd.Y)
	return cmd
}

func (r *landingResponse) advance(command physics.Vec3, thrustAccel, dt float64) physics.Vec3 {
	target := command.Unit()
	err := target.Sub(r.axis.Scale(target.Dot(r.axis)))
	alpha := err.Scale(r.bandwidth * r.bandwidth).Sub(r.rate.Scale(2 * r.damping * r.bandwidth))
	if r.maxAlpha > 0 {
		alpha = limitResponse(alpha, r.maxAlpha)
	}
	goal := limitResponse(alpha.Scale(-r.lever/math.Max(thrustAccel, 0.01)), math.Sin(r.maxGimbal))
	r.nozzle = r.nozzle.Add(limitResponse(goal.Sub(r.nozzle), r.gimbalRate*dt))
	r.nozzle = r.nozzle.Sub(r.axis.Scale(r.nozzle.Dot(r.axis)))
	alpha = r.nozzle.Scale(-thrustAccel / r.lever)
	r.axis = r.axis.Add(r.rate.Scale(dt)).Add(alpha.Scale(0.5 * dt * dt)).Unit()
	r.rate = r.rate.Add(alpha.Scale(dt))
	r.rate = r.rate.Sub(r.axis.Scale(r.axis.Dot(r.rate)))
	return r.axis.Add(r.nozzle).Unit().Scale(thrustAccel)
}

// Preview the velocity error accumulated during one attitude response.
// Keep the optimiser's vertical component: throttle is controlled separately.
func (r landingResponse) preview(traj *gfold.Trajectory, since, lead, measured float64) physics.Vec3 {
	horizon := math.Min(2/r.bandwidth, traj.TimeOfFlight()-since)
	var dv physics.Vec3
	for t := 0.0; t < horizon; {
		dt := math.Min(0.1, horizon-t)
		desired, _, _ := traj.Command(since + t)
		cmd, _, _ := traj.Command(since + t + lead)
		measured += (desired.Norm() - measured) * (1 - math.Exp(-dt/captureResponseLead))
		dv = dv.Add(r.advance(cmd, measured, dt).Sub(desired).Scale(dt))
		t += dt
	}
	dv.Z = 0
	return dv
}
