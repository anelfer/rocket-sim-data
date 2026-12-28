package simulator

import (
	"math"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

// limitClosingSpeed reserves room to brake before handover. Apply it to
// both the tracked solution and the fallback, before imposing the physical
// thrust and tilt limits. The independent abort checks still use actual
// velocity, clearance and the number of running engines.
func (b *Booster) limitClosingSpeed(nav orbit.NavState, thrust physics.Vec3) physics.Vec3 {
	const (
		approachHeight  = 500.0
		brakingFraction = 0.65 // leave authority for cross-track and attitude
		speedGain       = 0.65 // 1/s
		speedBlend      = 3.0  // m/s above the nominal handover speed
	)
	mass := b.dryMass() + b.sensedFuelMass
	if !b.gfoldUsesCaptureGate() || !b.towerLink || mass <= 0 || b.catchAltitude(nav.Altitude) >= approachHeight {
		return thrust
	}
	along, _, alongVelocity, _ := b.captureTranslationalState(nav)
	closing := -alongVelocity
	if closing <= captureHandoverAlongSpeed {
		return thrust
	}
	target, _ := b.tower.trackedTarget(b.towerArmAcross)
	distance := math.Max(0, along-target-b.currentGateAlongOffset())
	brake := physics.G0 * math.Tan(landingPoweredMaxTilt) * brakingFraction
	limit := math.Sqrt(captureHandoverAlongSpeed*captureHandoverAlongSpeed + 2*brake*distance)
	// On the speed limit curve the required deceleration is brake.
	// Relax this bound as the vehicle falls behind the curve.
	blend := physics.Clamp((closing-captureHandoverAlongSpeed)/speedBlend, 0, 1)
	minAccel := (brake + speedGain*(closing-limit)) * blend
	outward := b.towerLateralVector(1, 0)
	if minAccel > thrust.Dot(outward)/mass {
		// Transfer control over the last braking height. A step change
		// here would hand the capture controller an outward pitch rate.
		weight := smoothstep(captureGateTop, 2*captureBrakingHeight+5, b.catchAltitude(nav.Altitude))
		return thrust.Add(outward.Scale(weight * (minAccel*mass - thrust.Dot(outward))))
	}
	return thrust
}

// monitorReturnCorridor is a one-way interlock on the approach side of
// the tower. The origin of decompose is the truss, not the capture station.
// Small overshoots of the latter are normal while aligning the lugs.
func (b *Booster) monitorReturnCorridor(nav orbit.NavState) {
	if !b.returnChecked || nav.Altitude > towerLinkAltitude || b.tower.ArmReach <= 0 {
		return
	}
	along, _, _ := b.tower.decompose(nav.Position, b.elapsed)
	clearance := along - b.towerClearanceEdge()
	closing := -physics.ECIToECEF(nav.GroundRelativeVelocity, b.elapsed).Dot(b.tower.along)

	// Once the booster has crossed the truss exclusion plane, an offshore
	// aim point would command a return through the launch complex. Keep
	// normal ignition sequencing during coast, then only arrest descent.
	if clearance <= 0 {
		b.plan.noRecross = true
	}
	if b.plan.noRecross {
		if b.landingPoweredPhase() {
			b.abandonCapture(nav, landingAbortCaptureCorridor)
		} else if b.phase == BoosterCoast {
			b.inhibitCoastReturn(nav)
		}
		return
	}
	if b.abortReason != landingAbortNone || b.plan.Decision != landingCommitted {
		return
	}
	if b.phase == BoosterCoast {
		// The same forecast used by fin guidance is expressed in the
		// present local ENU frame, relative to the pad. Apply the offset
		// between pad and truss before testing the exclusion plane.
		t := b.coastPredTgo
		az := b.tower.ArmAzimuth * physics.DegToRad
		axis := nav.Frame.East.Scale(math.Sin(az)).Add(nav.Frame.North.Scale(math.Cos(az)))
		pred := b.tower.ArmReach + b.coastPredPosErr.Dot(axis)
		if nav.RadialVelocity >= 0 || closing <= 0 || t <= 0 || t > landingAbortConfirmTime ||
			pred > b.towerClearanceEdge() {
			b.plan.overflightSince = 0
			return
		}
		// Reject a transient forecast, but never wait past the crossing.
		if b.plan.overflightSince == 0 {
			b.plan.overflightSince = b.elapsed
		}
		if b.elapsed-b.plan.overflightSince >= landingGroupDwellTime || clearance <= closing*captureResponseLead {
			if nav.Altitude > landingAbortMinAltitude {
				b.declareLandingAbort(nav, landingAbortCaptureCorridor)
			} else {
				b.inhibitCoastReturn(nav)
			}
		}
		return
	}
	if !b.landingPoweredPhase() {
		return
	}
	// During the burn, check braking authority before the capture controller
	// takes over. Even full available lateral thrust must clear the truss.
	mass := b.dryMass() + b.sensedFuelMass
	if closing > b.tower.MaxHorizontal && mass > 0 {
		per := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
		tilt := math.Min(landingPoweredMaxTilt, landingUprightTiltLimit(nav.Altitude))
		brake := per * float64(b.propulsion.RunningEngines()) * math.Sin(tilt) / mass
		if brake > 0 && closing*captureResponseLead+closing*closing/(2*brake) >= clearance {
			b.abandonCapture(nav, landingAbortCaptureCorridor)
			return
		}
	}
	if b.crossDriftUnsafe(nav) || b.beamApproachUnsafe(nav, closing) {
		b.abandonCapture(nav, landingAbortCaptureCorridor)
	}
}

// Check the escape path before the tail enters the arm plane. Once the
// vehicle is beside the beams, even full thrust may not arrest the descent
// before contact. Do not rely on an expired trajectory to clear the arms.
func (b *Booster) beamApproachUnsafe(nav orbit.NavState, closing float64) bool {
	t := b.tower
	descent := -nav.RadialVelocity
	above := b.catchAltitude(nav.Altitude) - b.captureBeamClearance()
	if above <= 0 || descent <= 0 || closing <= t.MaxHorizontal || t.ArmOpenGap <= 0 ||
		b.captureApproachActive() || b.gfoldCommandUsable() {
		return false
	}
	live := b.propulsion.RunningEngines()
	_, brake := b.groupAccelEnvelope(nav, live)
	if brake <= 0 || nav.Altitude > b.towerOverflightHeight()+descent*captureResponseLead+descent*descent/(2*brake) {
		return false
	}
	x, y, _, vy := b.captureTranslationalState(nav)
	// Only guard an approach that reaches the arms on this descent.
	if x-closing*above/descent > t.TowerWidth/2+t.ArmLength+t.BodyRadius || y*vy <= 0 {
		return false
	}
	// Reserve the full carriage stroke. Even at maximum lateral thrust
	// the uncorrected drift must fit through the open mouth.
	per := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	tilt := math.Min(landingPoweredMaxTilt, landingUprightTiltLimit(nav.Altitude))
	a := per * float64(live) * math.Sin(tilt) / math.Max(1, b.dryMass()+b.sensedFuelMass)
	if a <= 0 {
		return false
	}
	stop := math.Abs(vy)*captureResponseLead + vy*vy/(2*a)
	return math.Abs(y)+stop > t.ArmOpenGap/2-t.BodyRadius+t.ArmTrackRange
}

// Keep the ignition phase live until chambers are available. An early
// transition to CatchMissed here would leave all chambers off.
func (b *Booster) inhibitCoastReturn(nav orbit.NavState) {
	b.plan.noRecross = true
	if b.abortReason == landingAbortNone {
		b.abortReason, b.abortAt = landingAbortCaptureCorridor, b.elapsed
	}
	b.plan.Decision, b.plan.Reason = landingAborted, b.abortReason
	b.abortTarget = physics.ECIToGeodetic(nav.Position, b.elapsed)
	b.abortTarget.Altitude = b.launchTarget.Altitude
	b.gfold.valid = false
}
