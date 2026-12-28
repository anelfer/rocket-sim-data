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
	// Retain the checked plan alongside centre-of-percussion feedback
	// while the body can still turn. Do not overwrite both lateral axes.
	weight := smoothstep(0, blendTime, minHorizon+blendTime-t) * minHorizon / (minHorizon + math.Max(t, 0))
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

func (r landingResponse) slewLimit(thrustAccel, maxAlpha float64) float64 {
	alpha := math.Min(maxAlpha, thrustAccel*math.Sin(r.maxGimbal)/r.lever)
	return math.Min(r.gimbalRate, alpha/r.bandwidth)
}

// brakeLandingRotation leads the attitude servo by the angular distance
// required to arrest the measured pitch/yaw rate. This changes the attitude
// reference only; the engine and attitude controllers still enforce their
// own gimbal, angular acceleration and slew limits.
func (b *Booster) brakeLandingRotation(direction physics.Vec3, height float64) physics.Vec3 {
	if !b.landingPoweredPhase() || b.abortReason != landingAbortNone || height >= 4*landingUprightAltitude || height <= captureVerticalFinalFloor {
		return direction
	}
	frame := b.newLandingFrame()
	response, ok := b.landingResponse(frame)
	if !ok {
		return direction
	}
	force := b.attitude.ResultantThrust(b.propulsion.TotalThrust)
	accel := force / (b.dryMass() + b.sensedFuelMass)
	if accel <= 0.5*physics.G0 {
		return direction
	}
	// Ramp in for the final braking manoeuvre and hand over continuously
	// to the lug-relative controller just above the beams.
	blend := smoothstep(captureVerticalFinalFloor, captureBrakingHeight/2, height) * (1 - smoothstep(3*landingUprightAltitude, 4*landingUprightAltitude, height))
	rate := frame.toECI(response.rate, b.elapsed)
	correction := response.stoppingLead(rate, accel, b.referenceAngularAccel(), blend)
	return direction.Sub(correction).Unit()
}

func (r landingResponse) stoppingLead(rate physics.Vec3, accel, available, blend float64) physics.Vec3 {
	if r.lever <= 0 || r.maxGimbal <= 0 || accel <= 0 || available <= 0 {
		return physics.Vec3{}
	}
	alpha := math.Min(available, accel*math.Sin(r.maxGimbal)/r.lever)
	// An unrealistically large lead would reverse the command near
	// saturation. Limit the correction to the propulsion steering cone.
	return limitResponse(rate.Scale(blend*rate.Norm()/(2*alpha)), math.Sin(r.maxGimbal))
}

// brakeAlongArms starts braking while the support window still has room.
// Work at the centre of percussion, the same point used for gate tracking.
// The independent tower checks still test both lugs at their actual contacts.
func (r landingResponse) brakeAlongArms(tower CatchTower, along physics.Vec3, x, v,
	height, descent, thrust, tiltAccel, command float64) float64 {
	if r.bandwidth <= 0 || r.damping <= 0 || tower.CorridorAlong <= 0 || tower.MaxHorizontal <= 0 {
		return command
	}
	rate := r.rate.Dot(along)
	x += r.lever * r.axis.Dot(along)
	v += r.lever * rate
	// Constant deceleration to contact, with at least one attitude response
	// time for the speed loop. A late position error cannot demand an instant turn.
	t := 2 * height / (descent + captureTouchdownSpeed)
	lag := 2 * r.damping / r.bandwidth
	remaining := math.Max(t, lag)
	stop := x + 0.5*v*remaining
	half := tower.CorridorAlong / 2
	speed := tower.MaxHorizontal
	centred := 1 - smoothstep(half, tower.CorridorAlong, math.Abs(stop))
	brake := math.Max(command, (-speed/2-v)/remaining)
	required := -v / remaining
	brake += centred * math.Max(0, required+(required-tiltAccel)-brake)

	// If holding the present tilt already removes the closing speed, damp
	// pitch rate instead of chasing the corridor centre through contact.
	residual := v + tiltAccel*t
	hold := (1 - smoothstep(lag, 2*lag, t)) * (1 - smoothstep(speed/2, speed, math.Abs(residual)))
	brake += hold * (tiltAccel - rate/r.bandwidth*thrust - brake)
	if v < 0 && stop > -half {
		endTilt := captureFinalTiltDegrees + (tower.MaxTilt-captureFinalTiltDegrees)*smoothstep(lag, 2*lag, t)
		// Smooth alignment is secondary to braking. If the reduced tilt
		// cannot bring the stage inside the speed limit, retain the
		// corridor controller's braking authority.
		capAccel := math.Tan(endTilt*physics.DegToRad) * thrust
		if v+capAccel*t >= -speed {
			brake = math.Min(brake, capAccel)
		}
	}
	// Leave room for the original corridor controller when still far outside.
	near := 1 - smoothstep(2*captureVerticalFinalFloor, captureBrakingHeight/2, height)
	inside := 1 - smoothstep(0, tower.CorridorAlong, math.Max(stop-half, 0))
	if stop < -half {
		inside = centred
	}
	return command + near*inside*(brake-command)
}
