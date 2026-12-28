package simulator

import (
	"log"
	"math"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

const (
	// captureBrakingHeight — высота ворот непрерывной передачи управления от
	// выпуклого планировщика G-FOLD к терминальному ведению по наклонной
	// глиссаде в раскрытый створ рук Mechazilla, м над плоскостью захвата.
	// Ступень НЕ зависает в этих воротах, а проходит их транзитом по единой
	// C¹-гладкой диагональной траектории (captureHandoverDescentSpeed /
	// captureHandoverAlongSpeed) прямо в зону захвата на трёх центральных камерах.
	captureBrakingHeight = 75.0
	captureGateTop       = captureBrakingHeight + 7.5

	// captureHandoverAlongOffset — вынос ворот входа наружу вдоль оси рук
	// (+tower.along, со стороны залива, за пределами концов балок рук), м.
	// Во время финального снижения ступень входит в раскрытый створ выше балок
	// рук, затем одновременно смещается внутрь вдоль рук к точке захвата и
	// плавно выпрямляется к вертикали за 6 м до посадки цапф на балки.
	captureHandoverAlongOffset = 15.5

	// Согласованные скорости в воротах передачи управления (C¹-сшивка с
	// профилем торможения терминального участка).
	captureHandoverAlongSpeed   = 2.1
	captureHandoverDescentSpeed = 13.0

	// При отказе центральной камеры допустима проверенная резервная пара.
	captureApproachEngineCount = 2

	captureDescentMaxSpeed    = 18.5
	captureContactSpeed       = 2.35
	captureTouchdownSpeed     = 2.20
	captureNominalDecel       = 5.60
	captureVerticalFinalFloor = 12.5
	captureFinalTiltDegrees   = 2.0
	captureFinalAlongTarget   = -1.0
	captureResponseLead       = 0.21
	captureAttemptLimit       = 45.0
)

// captureBeamClearance — превышение над плоскостью захвата, выше которого
// срез сопел гарантированно проходит над габаритом балок рук.
func (b *Booster) captureBeamClearance() float64 {
	return b.tower.LugHeight + b.tower.BodyRadius
}

// captureCorridorReference возвращает опорное продольное смещение (м наружу от
// точки захвата вдоль рук), опорную продольную скорость (м/с) и упреждающее
// продольное ускорение (м/с² вдоль +along) на высоте height над плоскостью захвата.
func captureCorridorReference(height, topHeight, entryOffset, descent, aVertNet float64) (alongOffset, targetAlongVel, targetAlongAccel float64) {
	if topHeight <= captureVerticalFinalFloor {
		topHeight = captureBrakingHeight
	}
	if entryOffset <= 0 {
		entryOffset = captureHandoverAlongOffset
	}
	travel := entryOffset - captureFinalAlongTarget
	span := topHeight - captureVerticalFinalFloor
	if span <= 0 || height <= captureVerticalFinalFloor {
		return captureFinalAlongTarget, 0, 0
	}
	u := math.Min((height-captureVerticalFinalFloor)/span, 1.0)
	// Профиль Эрмита (2.25u² − 1.25u³): согласует входную продольную скорость в
	// воротах (u=1) с G-FOLD и плавно обнуляет скорость и наклон у захвата (u=0).
	smooth := u * u * (2.25 - 1.25*u)
	c1 := travel * u * (4.5 - 3.75*u) / span
	c2 := travel * (4.5 - 7.5*u) / (span * span)
	alongOffset = captureFinalAlongTarget + travel*smooth
	if descent > 0 {
		targetAlongVel = -c1 * descent
		targetAlongAccel = c2*descent*descent + c1*aVertNet
	}
	return alongOffset, targetAlongVel, targetAlongAccel
}

// Вертикальная проекция центра масс при прямом корпусе. Поправки от
// вращения считаются отдельно по плечу от центра масс до контролируемого сечения.
func (b *Booster) captureTranslationalState(nav orbit.NavState) (along, across, alongVel, acrossVel float64) {
	uprightPoint := nav.Position.Add(nav.Frame.Up.Scale(b.tower.LugHeight))
	along, across, _ = b.tower.decompose(uprightPoint, b.elapsed)

	ground := physics.ECIToECEF(nav.Velocity.Sub(physics.CorotatingVelocity(nav.Position)), b.elapsed)
	alongVel = ground.Dot(b.tower.along)
	acrossVel = ground.Dot(b.tower.across)
	return along, across, alongVel, acrossVel
}

// captureOffsets returns displacement from the vertical reference and
// velocity relative to the rotating tower for a point on the body axis.
func (b *Booster) captureOffsets(q physics.Quaternion, arm float64) (offset, velocity physics.Vec3) {
	r := q.Rotate(physics.Vec3{X: arm})
	v := q.Rotate(b.sensedOmega).Cross(r).Sub(physics.CorotatingVelocity(r))
	return physics.ECIToECEF(r, b.elapsed).Sub(b.tower.up.Scale(arm)), physics.ECIToECEF(v, b.elapsed)
}

// For fixed along and roll, every bearing defines an interval of lateral
// coordinates of the lug midpoint that keeps its whole width on the beam.
// Aim halfway between the active limits, including when overlap is lost.
func (t CatchTower) captureBearingCenter(q physics.Quaternion, at, along, arc float64) float64 {
	poses := t.lugPoses(physics.Vec3{X: along}, q, at)
	lo, hi := math.Inf(-1), math.Inf(1)
	for _, p := range poses {
		arm := t.armGeometry(math.Copysign(1, p.center.Y), arc, t.ArmGap)
		if math.Abs(arm.normal.Y) < 1e-6 {
			_, across := t.trackedTarget(arc)
			return across
		}
		mid := -p.center.Sub(arm.pivot).Dot(arm.normal) / arm.normal.Y
		half := (0.5*t.ArmWidth - math.Abs(p.half.Dot(arm.normal))) / math.Abs(arm.normal.Y)
		lo = math.Max(lo, mid-half)
		hi = math.Min(hi, mid+half)
	}
	return (lo + hi) / 2
}

// Test the hull section that reaches the deck first. Even fully opened
// arms leave finite clearance. Include the most favourable remaining
// carriage travel and maximum braking authority before declaring a loss.
func (b *Booster) crossDriftUnsafe(nav orbit.NavState) bool {
	t := b.tower
	h := b.catchAltitude(nav.Altitude)
	if h > b.captureBeamClearance() || t.ArmOpenGap <= 0 {
		return false
	}
	_, across, _, speed := b.captureTranslationalState(nav)
	section := physics.Clamp(t.LugHeight-h, 0, b.Config.FirstStageLength)
	if b.sensedOrientation != (physics.Quaternion{}) {
		dr, dv := b.captureOffsets(b.sensedOrientation, section-b.gimbalArm())
		across += dr.Dot(t.across)
		speed += dv.Dot(t.across)
	}
	half := t.ArmOpenGap/2 - t.BodyRadius
	_, center := t.trackedTarget(b.towerReply.armAcross)
	if math.Abs(across-center) > half {
		return true
	}
	if (across-center)*speed <= 0 {
		return false
	}
	mass := b.dryMass() + b.sensedFuelMass
	per := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	tilt := math.Min(landingPoweredMaxTilt, landingUprightTiltLimit(nav.Altitude))
	a := per * float64(b.propulsion.RunningEngines()) * math.Sin(tilt) / math.Max(1, mass)
	if a <= 0 {
		return true
	}
	stop := math.Abs(speed)*captureResponseLead + speed*speed/(2*a)
	remaining := math.Min(t.ArmTrackRange-math.Copysign(1, speed)*center,
		t.ArmTrackSpeed*(captureResponseLead+math.Abs(speed)/a))
	return math.Abs(across-center)+stop > half+remaining
}

// captureThrust формирует 3D-вектор тяги терминального захода по наклонной
// глиссаде в раскрытые руки башни относительно подвижной каретки Mechazilla.
func (b *Booster) captureThrust(nav orbit.NavState) (physics.Vec3, bool) {
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 {
		return physics.Vec3{}, false
	}
	up := nav.Frame.Up
	height := math.Max(b.catchAltitude(nav.Altitude), 0)
	descent := math.Max(-nav.RadialVelocity, 0)
	orient := b.sensedOrientation
	if orient == (physics.Quaternion{}) {
		orient = b.attitude.Orientation
	}
	// At the gate use translational feedback so a small pitch correction
	// cannot drive a second correction in the opposite direction. As contact
	// approaches resolve both axes at the actual midpoint of the two lugs.
	pinBlend := 1 - physics.Clamp(height/captureVerticalFinalFloor, 0, 1)
	offset, rotation := b.captureOffsets(orient, b.tower.LugHeight-b.gimbalArm())
	pinVelAlong, pinVelAcross := rotation.Dot(b.tower.along), rotation.Dot(b.tower.across)
	height = math.Max(0, height+pinBlend*offset.Dot(b.tower.up))
	descent = math.Max(0, descent-pinBlend*rotation.Dot(b.tower.up))

	const captureGlideDecel = 2.85
	g := physics.GravityMagnitudeAtAltitude(nav.Altitude)
	leadHeight := math.Max(height-descent*captureResponseLead, 0)
	brakingSpeed := math.Sqrt(captureTouchdownSpeed*captureTouchdownSpeed + 2*captureGlideDecel*leadHeight)
	// Blend from the gate crossing speed to the final braking profile.
	entryBlend := smoothstep(captureVerticalFinalFloor, captureBrakingHeight, height)
	speedLimit := captureDescentMaxSpeed + (fastGateDescent-captureDescentMaxSpeed)*entryBlend
	targetDescent := math.Min(speedLimit, brakingSpeed)
	feedforward := 0.0
	if brakingSpeed <= targetDescent+1.5 && brakingSpeed > 0.1 {
		ffScale := physics.Clamp(1.0-(brakingSpeed-targetDescent)/1.5, 0, 1)
		if descent < targetDescent {
			ffScale *= physics.Clamp(1.0-(targetDescent-descent)/1.4, 0, 1)
		}
		if leadHeight <= 0 {
			ffScale *= physics.Clamp((descent-captureTouchdownSpeed+0.3)/0.8, 0, 1)
		}
		feedforward = captureGlideDecel * (descent / brakingSpeed) * ffScale
	}
	aVertCmd := math.Max(g-b.landingDragDecel(nav)+(descent-targetDescent)*1.35+feedforward, 0.35*g)

	per := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	maxThrust := per * float64(b.propulsion.RunningEngines())
	minGroupThrust := maxThrust * b.minimumPhysicalThrustFraction()
	vertical := math.Max(aVertCmd*mass, 0.95*minGroupThrust)

	along, across, alongVel, acrossVel := b.captureTranslationalState(nav)
	bodyAlong, bodySpeed := along, alongVel
	armBlend := 0.25 + 0.75*(1.0-physics.Clamp(height/16.0, 0, 1))
	realArmFrac := 1.0 - physics.Clamp((height-1.5)/10.5, 0, 1)
	targetAlong, baseTargetAcross := b.tower.trackedTarget(armBlend * b.towerReply.baseAcross)
	armAlong, armCenterAcross := b.tower.trackedTarget(b.towerReply.armAcross)
	targetAlong += realArmFrac * (armAlong - targetAlong)
	// The horizontal component of a nozzle deflection creates opposite
	// translation and rotation. At distance I/(m*l) above the mass centre
	// these two instantaneous accelerations cancel. Control that point
	// initially, then transfer feedback to the actual lugs at contact.
	guideOffset, guideRate := offset.Scale(pinBlend), rotation.Scale(pinBlend)
	if arm := b.gimbalArm(); arm > 0 && b.attitude.Inertia.Iyy > 0 {
		lever := b.attitude.Inertia.Iyy / (mass * arm)
		dr, dv := b.captureOffsets(orient, lever)
		guideOffset = guideOffset.Add(dr.Scale(1 - pinBlend))
		guideRate = guideRate.Add(dv.Scale(1 - pinBlend))
	}
	along += guideOffset.Dot(b.tower.along)
	across += guideOffset.Dot(b.tower.across)
	armCenterAcross += pinBlend * (b.tower.captureBearingCenter(orient, b.elapsed, along, b.towerReply.armAcross) - armCenterAcross)
	targetAcross := baseTargetAcross + realArmFrac*(armCenterAcross-baseTargetAcross)
	bodyAxisECEF := physics.ECIToECEF(orient.Rotate(physics.Vec3{X: 1}), b.elapsed)

	acrossClearErr := math.Abs(across - armCenterAcross)
	outwardDrift := (across-targetAcross)*acrossVel > 2.2
	ispSL := math.Max(b.Config.FirstStage.SeaLevelISP, 300.0)
	mdotMin := minGroupThrust / (ispSL * physics.G0)
	burnToCatch := mdotMin * math.Min(height/5.5, 14.0)
	massEnd := math.Max(b.dryMass()+2000.0, mass-burnToCatch)
	// Estimate hover risk for the terminal group, not the five-engine
	// group that may still be shutting down during handover.
	terminalFloor := per * float64(b.terminalLandingEngineCount()) * b.minimumPhysicalThrustFraction()
	lowFuelHoverRisk := terminalFloor >= massEnd*g
	aMinEnd := math.Max(minGroupThrust/massEnd-g, 0)
	aMinFloor := 0.5 * (math.Max(minGroupThrust/mass-g, 0) + aMinEnd)
	minTWRScale := physics.Clamp((aMinEnd-0.36)/0.16, 0, 1)
	minSafeTouchdown := 1.35 + 0.85*minTWRScale
	hoverSpoolMargin := 0.32 + 0.78*minTWRScale
	vMinReach := math.Sqrt(minSafeTouchdown*minSafeTouchdown+2.0*aMinFloor*height) + hoverSpoolMargin
	beamGuardHeight := math.Max(b.captureBeamClearance()+8.0, captureBrakingHeight+10.0)
	minGuardDescent := math.Max(5.6, vMinReach)
	if lowFuelHoverRisk && !outwardDrift {
		beamGuardHeight = b.captureBeamClearance() + 8.0
		minGuardDescent = math.Max(8.8, vMinReach)
	}
	relAlongNow := along - targetAlong
	prelimOffset, _, _ := captureCorridorReference(height, b.captureEntryHeight, b.captureEntryAlong, descent, 0)
	prelimErrAlong := along - (targetAlong + prelimOffset)
	prelimErrAcross := across - targetAcross
	farOutAlong := !lowFuelHoverRisk && (relAlongNow > 18.5 || relAlongNow < -10.5)
	if height <= beamGuardHeight && height > 18.0 && descent > minGuardDescent &&
		(outwardDrift || math.Abs(prelimErrAcross) > 6.0 || farOutAlong) {
		alongExcess := math.Max(relAlongNow-18.5, -relAlongNow-10.5)
		extraBoost := 0.25 * physics.Clamp(math.Max(math.Abs(prelimErrAcross)-6.5, 0.40*alongExcess), 0, 9.0)
		vertical = math.Max(vertical, (g+2.2+extraBoost)*mass)
	} else if height > 40.0 && descent > math.Max(12.0, vMinReach) && (math.Abs(prelimErrAcross) > 4.2 || math.Abs(acrossVel) > 2.8) {
		vertical = math.Max(vertical, (g+3.2)*mass)
	}
	acrossClearThresh := 2.80 + 2.25*physics.Clamp((height-11.0)/9.0, 0, 1)
	needTerminalCentering := !lowFuelHoverRisk && height <= 36.0 && height > 4.5 &&
		(acrossClearErr > acrossClearThresh || prelimErrAlong > 11.8 || relAlongNow < -5.8)
	if needTerminalCentering && descent > math.Max(2.05+0.075*height, vMinReach) {
		centerBoost := 3.2 + 0.50*physics.Clamp(math.Max(acrossClearErr-acrossClearThresh, 0.30*math.Max(prelimErrAlong-11.8, 0)), 0, 6.5)
		vertical = math.Max(vertical, (g+centerBoost)*mass)
	}
	horizSpeedNow := math.Hypot(alongVel, acrossVel)
	// Roll moves the two brackets with opposite velocities. The faster
	// one limits the approach even if their midpoint is stationary.
	span := orient.Rotate(physics.Vec3{Z: b.tower.BodyRadius + b.tower.LugProjection})
	spanVelocity := physics.ECIToECEF(orient.Rotate(b.sensedOmega).Cross(span).Sub(physics.CorotatingVelocity(span)), b.elapsed)
	maxHorizEst := horizSpeedNow
	for _, side := range []float64{-1, 1} {
		vx := alongVel + pinVelAlong + side*spanVelocity.Dot(b.tower.along)
		vy := acrossVel + pinVelAcross + side*spanVelocity.Dot(b.tower.across)
		maxHorizEst = math.Max(maxHorizEst, math.Hypot(vx, vy))
	}
	tGoEst := height / math.Max(descent, 1.0)
	if height <= 16.0 && height > 1.2 && maxHorizEst > 1.72 &&
		maxHorizEst-1.68 > 0.58*1.15*tGoEst && descent > math.Max(1.85, vMinReach) {
		overspeedBoost := 2.6 + 1.45*physics.Clamp(maxHorizEst-1.72, 0, 2.2)
		vertical = math.Max(vertical, (g+overspeedBoost)*mass)
	}

	// The vertical stopping profile alone can reach the beams while
	// the stage is still translating. Reserve time to brake on each axis
	// before dropping below the last altitude allowing a large correction.
	if !lowFuelHoverRisk && height > captureVerticalFinalFloor && descent > vMinReach && (farOutAlong || outwardDrift) {
		ax := g * math.Tan(b.tower.MaxTilt*physics.DegToRad)
		windowTime := captureCorrectionTime(relAlongNow, prelimErrAcross, alongVel, acrossVel, ax, b.tower)
		if windowTime > 0 {
			target := math.Max(vMinReach, 2*leadHeight/(windowTime+captureResponseLead)-captureTouchdownSpeed)
			if descent > target {
				vertical = math.Max(vertical, mass*(g-b.landingDragDecel(nav)+math.Min(captureNominalDecel, (descent-target)*1.35)))
			}
		}
	}

	aVertNet := math.Max(vertical, minGroupThrust)/mass - g + b.landingDragDecel(nav)
	alongOffset, refAlongVel, refAlongAccel := captureCorridorReference(
		height, b.captureEntryHeight, b.captureEntryAlong, descent, aVertNet)
	mouthHalfClear := math.Max(8.2, 0.5*b.tower.ArmOpenGap-b.tower.BodyRadius-2.3)
	errAlong := along - (targetAlong + alongOffset)
	if acrossClearErr > mouthHalfClear && refAlongAccel < 0 {
		refAlongAccel = 0
	}
	if refAlongAccel > 0 {
		if errAlong > 1.2 {
			refAlongAccel = 0
		} else if alongVel > -1.0 {
			inwardRatio := physics.Clamp(-alongVel/math.Max(-refAlongVel, 1.0), 0, 1)
			refAlongAccel *= inwardRatio
		}
	}
	aTiltAlong := vertical / mass * bodyAxisECEF.Dot(b.tower.along)
	aTiltAcross := vertical / mass * bodyAxisECEF.Dot(b.tower.across)
	errAcross := across - targetAcross
	alongVel += guideRate.Dot(b.tower.along)
	acrossVel += guideRate.Dot(b.tower.across)
	velErrAlong := alongVel - refAlongVel
	velErrAcross := acrossVel

	posErr := b.towerLateralVector(errAlong, errAcross)
	velErr := b.towerLateralVector(velErrAlong, velErrAcross)

	nearCatch := 1.0 - physics.Clamp(height/22.0, 0, 1)
	farAlong := physics.Clamp((math.Abs(errAlong)-6.0)/14.0, 0, 1)
	farAcross := physics.Clamp((math.Abs(errAcross)-16.0)/18.0, 0, 1)
	farLat := math.Max(farAlong, farAcross)
	baseTiltDeg := captureFinalTiltDegrees + physics.Clamp(height/14.0, 0, 1)
	if height < 22.0 && math.Abs(errAcross) > 0.80 {
		baseTiltDeg += 0.75 * physics.Clamp((math.Abs(errAcross)-0.80)/1.2, 0, 1)
	}
	stalledWideAcross := !lowFuelHoverRisk && math.Abs(errAcross) > 4.3 && errAcross*acrossVel > -3.5
	if height < 28.0 && height > 3.5 && stalledWideAcross {
		baseTiltDeg += 3.35 * physics.Clamp((math.Abs(errAcross)-4.3)/2.6, 0, 1) * physics.Clamp((height-3.5)/8.5, 0, 1)
	}
	if height < 22.0 && height > 2.0 && horizSpeedNow > 1.55 {
		baseTiltDeg = math.Max(baseTiltDeg, math.Min(4.5, 2.8+1.5*(horizSpeedNow-1.55)))
	}
	outwardRunawayBraking := 0.0
	if height > 24.0 && errAlong > 8.0 && alongVel > 0.5 {
		outwardRunawayBraking = 3.2 * physics.Clamp(alongVel/6.0, 0, 1) * physics.Clamp((height-24.0)/24.0, 0, 1)
	}
	corridorTiltDeg := baseTiltDeg + 4.8*physics.Clamp(height/captureBrakingHeight, 0, 1) +
		1.8*farLat*physics.Clamp((height-12.0)/28.0, 0, 1) + outwardRunawayBraking
	if height > 32.0 {
		entryUrgency := math.Max(
			physics.Clamp((posErr.Norm()-4.5)/5.0, 0, 1),
			physics.Clamp((velErr.Norm()-3.2)/3.0, 0, 1),
		)
		corridorTiltDeg += 2.4 * entryUrgency * physics.Clamp((height-32.0)/30.0, 0, 1)
	}
	inwardClearance := math.Max(relAlongNow+3.2, 1.2)
	aReqInwardBrake := 0.0
	if alongVel < -0.5 {
		aReqInwardBrake = (alongVel * alongVel) / (2.0 * inwardClearance)
	}
	predAlong := relAlongNow + 1.10*alongVel + 0.65*aTiltAlong
	towerBraking := (height < 28.0 && along < targetAlong+3.5 && alongVel < -0.35 && (predAlong < -4.4 || aTiltAlong < -0.35)) ||
		(height < 42.0 && alongVel < -1.6 && aReqInwardBrake > 0.60)
	if towerBraking {
		maxSafeBrakeTilt := 4.3 + 7.5*physics.Clamp((height-3.0)/18.0, 0, 1)
		reqTiltDeg := math.Atan2(1.45*aReqInwardBrake, math.Max(vertical/mass, g)) * physics.RadToDeg
		towerGuard := physics.Clamp((-alongVel-0.35)/1.5, 0, 1)
		corridorTiltDeg = math.Max(corridorTiltDeg, math.Min(maxSafeBrakeTilt, math.Max(3.4+2.2*towerGuard, reqTiltDeg)))
	}
	if height > 13.5 && math.Abs(acrossVel) > 3.1 && (errAcross+1.05*acrossVel)*acrossVel > 0 {
		maxAcrossBrake := 5.2 + 6.0*physics.Clamp((height-13.5)/12.0, 0, 1)
		acrossBrakeTilt := math.Min(maxAcrossBrake, 4.8+1.20*(math.Abs(acrossVel)-3.1))
		corridorTiltDeg = math.Max(corridorTiltDeg, acrossBrakeTilt)
	} else if height <= 14.0 && height > 4.5 && math.Abs(errAcross) > 1.5 && errAcross*acrossVel > 2.0 {
		corridorTiltDeg = math.Max(corridorTiltDeg, 5.4)
	}
	captureTiltCap := corridorTiltDeg * physics.DegToRad
	limit := math.Min(captureTiltCap, landingUprightTiltLimit(nav.Altitude))
	maxLateral := math.Min(vertical*math.Tan(limit), math.Sqrt(math.Max(maxThrust*maxThrust-vertical*vertical, 0)))
	aLatMax := maxLateral / mass

	tRem := height / math.Max(descent, 1.0)
	predErrAlong := errAlong + 0.65*velErrAlong
	vStopPosAlong := math.Sqrt(2.0 * 0.30 * aLatMax * math.Abs(predErrAlong))
	outerStart := 2.5
	if lowFuelHoverRisk && !b.gfold.wideDivert {
		outerStart = 5.4
	}
	outerAlongNeed := physics.Clamp((relAlongNow-outerStart)/2.6, 0, 1)
	if height < 8.5 && relAlongNow <= 5.6 {
		outerAlongNeed *= physics.Clamp((height-1.8)/6.7, 0, 1)
	}
	alongContactFloor := 0.45 + 0.85*outerAlongNeed
	distToFinalAlong := math.Max(along-(targetAlong+captureFinalAlongTarget), 0)
	veryFarGulf := b.gfold.wideDivert && distToFinalAlong > 24.0
	gulfStart := 15.2
	if lowFuelHoverRisk && !veryFarGulf {
		gulfStart = 26.5
	}
	farGulfScale := physics.Clamp((distToFinalAlong-gulfStart)/10.0, 0, 1)
	wideDivertScale := 0.0
	if b.gfold.wideDivert {
		wideDivertScale = physics.Clamp((distToFinalAlong-20.0)/16.0, 0, 1)
	}
	vCapOutward := math.Min(2.35+0.80*farAlong, math.Min(0.45+0.11*height, vStopPosAlong))
	inwardCapTop := 2.25 + (0.82+0.68*farGulfScale+1.15*wideDivertScale)*farAlong
	if lowFuelHoverRisk && !veryFarGulf {
		inwardCapTop = 2.12 + 0.55*farAlong
	}
	vCapInward := math.Min(inwardCapTop, math.Min(alongContactFloor+0.48*aLatMax*tRem, math.Max(vStopPosAlong, alongContactFloor)))
	kpAlong := 0.21 + 0.10*farAlong
	vDesAlong := physics.Clamp(-kpAlong*predErrAlong, -vCapInward, vCapOutward)
	totalDesAlong := refAlongVel + vDesAlong
	inwardBrakeFrac := 0.28 + 0.11*farGulfScale + 0.09*wideDivertScale
	vStopInwardPos := math.Sqrt(2.0*inwardBrakeFrac*aLatMax*distToFinalAlong) + 0.14*physics.Clamp(distToFinalAlong/3.0, 0, 1)
	vStopInwardTime := math.Max(1.30*outerAlongNeed, 0.45) + 0.50*aLatMax*tRem
	inwardHardTop := 2.75 + (0.65+1.75*farGulfScale+2.15*wideDivertScale)*farAlong
	if lowFuelHoverRisk && !veryFarGulf {
		inwardHardTop = 2.62 + 0.55*farAlong
	}
	vMaxInward := math.Min(inwardHardTop, math.Min(vStopInwardPos, vStopInwardTime))
	if totalDesAlong < -vMaxInward {
		totalDesAlong = -vMaxInward
		if refAlongAccel < 0 {
			refAlongAccel = 0
		}
	}
	if acrossClearErr > mouthHalfClear && along < targetAlong+captureHandoverAlongOffset+2.0 && totalDesAlong < 0 {
		inwardGate := physics.Clamp(1.0-(acrossClearErr-mouthHalfClear)/3.0, 0, 1)
		totalDesAlong *= inwardGate
		refAlongAccel = math.Max(refAlongAccel, 0)
	}

	acrossAntiOvershoot := physics.Clamp((math.Abs(velErrAcross)-0.8)/1.4, 0, 1) *
		physics.Clamp((height-14.0)/12.0, 0, 1)
	if errAcross*velErrAcross >= 0 {
		acrossAntiOvershoot = 0
	}
	acrossLead := (0.55 - 0.10*nearCatch) + 0.48*acrossAntiOvershoot
	predErrAcross := errAcross + acrossLead*velErrAcross + 0.26*acrossAntiOvershoot*aTiltAcross
	outerAcrossNeed := physics.Clamp((math.Abs(errAcross)-0.95)/1.8, 0, 1)
	acrossContactFloor := 0.35 + 1.18*outerAcrossNeed
	vStopPosAcross := math.Sqrt(2.0*0.29*aLatMax*math.Abs(predErrAcross)) + 0.28*outerAcrossNeed
	vStopTimeAcross := acrossContactFloor + 0.46*aLatMax*tRem
	acrossStallBoost := 0.0
	if stalledWideAcross {
		acrossStallBoost = 1.05 * physics.Clamp((math.Abs(errAcross)-4.3)/2.6, 0, 1) * physics.Clamp((height-2.5)/8.0, 0, 1)
	}
	vNearAcross := math.Max(0.55+0.125*height+acrossStallBoost, acrossContactFloor)
	vCapAcross := math.Min(2.40+1.45*farAcross, math.Min(vNearAcross, math.Min(vStopPosAcross, vStopTimeAcross)))
	kpAcross := 0.27 + 0.11*nearCatch + 0.06*farAcross
	vDesAcross := physics.Clamp(-kpAcross*predErrAcross, -vCapAcross, vCapAcross)
	if height < 6.5 {
		maxHorizDes := 1.56 + 0.12*math.Max(height, 0)
		if hDes := math.Hypot(totalDesAlong, vDesAcross); hDes > maxHorizDes && hDes > 1e-6 {
			scale := maxHorizDes / hDes
			totalDesAlong *= scale
			vDesAcross *= scale
		}
	}

	refAlongAccel = physics.Clamp(refAlongAccel, -0.45*aLatMax, 0.45*aLatMax)
	aAlong := refAlongAccel + (0.90+0.25*farAlong)*(totalDesAlong-alongVel) - 1.12*(aTiltAlong-refAlongAccel)
	aAcross := (0.94+0.12*farAcross)*(vDesAcross-acrossVel) - 1.12*aTiltAcross

	// Use the new terminal solve as lateral feed-forward within the same
	// tilt and thrust envelope. Fade to lug-relative feedback at contact.
	if b.gfoldCommandUsable() {
		accel := physics.ECIToECEF(b.gfold.command, b.elapsed).Scale(1 / mass)
		blend := 0.5 * physics.Clamp((height-captureVerticalFinalFloor)/captureBrakingHeight, 0, 1)
		// Keep the full damping of a body that is still rotating.
		// The translational feed-forward has no attitude state of its own.
		aAlong += blend * (accel.Dot(b.tower.along) - aAlong - 1.12*(aTiltAlong-refAlongAccel))
		aAcross += blend * (accel.Dot(b.tower.across) - aAcross)
	}

	// Use the measured body state here. The offset and rate used by the
	// corridor above already include rotation and must not be added twice.
	if height < captureBrakingHeight/2 && acrossClearErr < mouthHalfClear {
		f := b.newLandingFrame()
		if r, ok := b.landingResponse(f); ok {
			alongAxis := f.projectVelocity(b.towerLateralVector(1, 0), b.elapsed)
			aAlong = r.brakeAlongArms(b.tower, alongAxis, bodyAlong-targetAlong, bodySpeed,
				height, descent, vertical/mass, aTiltAlong, aAlong)
		}
	}

	// Поперечный створ рук (±1.15 м) впятеро уже продольного (±6.0 м), поэтому
	// при насыщении полного бокового ускорения резервируем приоритетную долю за
	// поперечным каналом, сохраняя продольному достаточный бюджет торможения.
	aCmdRaw := b.towerLateralVector(aAlong, aAcross)
	saturated := aCmdRaw.Norm()*mass > maxLateral
	if saturated {
		inwardOverspeed := aAlong > 0 && (alongVel < -vMaxInward-0.30 || aReqInwardBrake > 0.65 || (along < targetAlong+2.5 && alongVel < -1.3))
		acrossShare := 0.76
		if inwardOverspeed && math.Abs(errAcross) < 3.5 && math.Abs(velErrAcross) < 4.2 {
			acrossShare = 0.56
			if towerBraking && math.Abs(errAcross) < 1.8 && math.Abs(velErrAcross) < 2.4 {
				acrossShare = 0.46
			}
		} else if math.Abs(velErrAcross) > 2.5 || math.Abs(errAcross) > 4.0 {
			acrossShare = 0.84
		}
		aAcross = physics.Clamp(aAcross, -acrossShare*aLatMax, acrossShare*aLatMax)
		alongBudget := math.Sqrt(math.Max(aLatMax*aLatMax-aAcross*aAcross, 0))
		aAlong = physics.Clamp(aAlong, -alongBudget, alongBudget)
	}
	aCmd := b.towerLateralVector(aAlong, aAcross)
	horizontal := aCmd.Scale(mass)

	// Заполняем диагностику для единого лога TERMINAL / FINAL DIVERT.
	b.lateralPosErr, b.lateralVelErr = posErr, velErr
	b.lateralAccelRaw = aCmdRaw
	b.lateralAccelAvailable = maxLateral / mass
	b.terminalLateralAccelCmd = physics.Vec3{}
	b.finalDivertPosErr, b.finalDivertVelErr = posErr, velErr
	return up.Scale(vertical).Add(horizontal), saturated
}

// Use the nearest edge of the usable window and the remaining travel
// after the actuator delay. A station already inside it and braking in
// time needs no additional descent margin.
func captureCorrectionTime(x, y, vx, vy, accel float64, tower CatchTower) float64 {
	if accel <= 0 {
		return 0
	}
	axisTime := func(pos, vel, half float64) float64 {
		pos += vel * captureResponseLead
		stop := pos + vel*math.Abs(vel)/(2*accel)
		if math.Abs(stop) <= half {
			return 0
		}
		return pontryaginMinTime1D(pos-math.Copysign(half, stop), vel, accel)
	}
	return math.Max(axisTime(x, vx, tower.CorridorAlong), axisTime(y, vy, tower.CorridorAcross))
}

func (b *Booster) captureApproachActive() bool {
	return b.phase == BoosterFinalDivert && b.captureStaging && b.towerLink && b.abortReason == landingAbortNone
}

// With |a| <= A the displacement relative to the trapezoidal
// integral of endpoint velocities is bounded by A*T²/4, obtained
// by accelerating for half the interval and braking for the rest.
func captureDriftReachable(x, y, vx, vy, t, a, speedTolerance, positionTolerance float64) bool {
	if t <= 0 || math.Hypot(vx, vy) > a*t+speedTolerance {
		return false
	}
	return math.Hypot(x+0.5*vx*t, y+0.5*vy*t) <= 0.25*a*t*t+0.5*speedTolerance*t+positionTolerance
}

func (b *Booster) enterCaptureApproach(nav orbit.NavState) {
	if b.captureStaging || !b.towerGo() {
		return
	}
	height := b.catchAltitude(nav.Altitude)
	along0, across0, alongVel0, acrossVel0 := b.captureTranslationalState(nav)
	targetAlong0, targetAcross0 := b.tower.trackedTarget(b.towerReply.armAcross)
	relAlong := along0 - targetAlong0
	relAcross := across0 - targetAcross0

	maxEntryHeight := captureGateTop
	maxEntryDescent := 21.0
	minRadialVel := -1.0
	if !b.gfoldCommandUsable() && (b.phase == BoosterFinalDivert || b.gfold.executed) &&
		b.gfoldFallbackReason() != "expired_plan" {
		maxEntryHeight = math.Max(captureBrakingHeight+26.0, b.captureBeamClearance()+26.0)
		maxEntryDescent = 34.0
		minRadialVel = 1.5
	}
	if height <= 0 || height > maxEntryHeight || b.crossDriftUnsafe(nav) {
		return
	}
	if math.Hypot(relAlong, relAcross) > 110.0 || math.Hypot(alongVel0, acrossVel0) > 16.5 {
		return
	}
	if nav.RadialVelocity > minRadialVel || math.Abs(nav.RadialVelocity) > maxEntryDescent {
		return
	}
	if b.propulsion.Commissioned > boosterLandingMid && height > 36.0 {
		return
	}
	// Reject transfers that leave too little altitude even for full
	// thrust after chamber response, or too little propellant to arrest
	// the lateral drift. Keep the upstream guidance in control in that case.
	mass := b.dryMass() + b.sensedFuelMass
	engines := b.propulsion.RunningEngines()
	if mass <= 0 || engines == 0 {
		return
	}
	per := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	g := physics.GravityMagnitudeAtAltitude(nav.Altitude)
	descent := math.Max(0, -nav.RadialVelocity)
	maxAccel := per * float64(engines) / mass
	currentBrake := b.attitude.ResultantThrust(b.propulsion.TotalThrust)/mass - g + b.landingDragDecel(nav)
	after := math.Max(0, descent-currentBrake*captureResponseLead)
	if 0.5*(descent+after)*captureResponseLead+landingStoppingDistance(after, maxAccel-g+b.landingDragDecel(nav)) > height {
		return
	}
	terminalThrust := per * float64(b.terminalLandingEngineCount())
	minFlow := terminalThrust * b.minimumPhysicalThrustFraction() / (b.Config.FirstStage.SeaLevelISP * physics.G0)
	if minFlow > 0 {
		// Estimate time to contact from the entry and contact speeds.
		// Fuel alone overestimates the available time on a descending pass.
		available := math.Min(b.sensedFuelMass/minFlow, 2*height/(descent+captureContactSpeed))
		// During the glide the vertical component must support weight.
		// Using maximum chamber acceleration here permits impossible lateral turns.
		// The capture controller cannot use the 26 degree booster's pointing
		// envelope. At the gate it authorizes at most 3 + 4.8 + 2.4 degrees
		// for a nominal approach. Reserve actuator response before braking.
		const entryLimit = (3 + 4.8 + 2.4) * physics.DegToRad
		tilt := math.Min(landingUprightTiltLimit(nav.Altitude), entryLimit)
		available -= captureResponseLead
		if available <= 0 {
			return
		}
		entryX := relAlong + alongVel0*captureResponseLead
		entryY := relAcross + acrossVel0*captureResponseLead
		lateral := math.Min(terminalThrust/mass*math.Sin(tilt), (g+descent/available)*math.Tan(tilt))
		if !captureDriftReachable(entryX, entryY, alongVel0, acrossVel0, available, lateral, b.tower.MaxHorizontal, b.tower.CorridorAlong) ||
			!captureDriftReachable(0, entryY, 0, acrossVel0, available, lateral, b.tower.MaxHorizontal, b.tower.CorridorAcross) {
			return
		}
		// The nozzle end enters the mouth before a lug reaches its beam.
		// Bound the cross-axis position at that first encounter even assuming
		// full corrective acceleration until then and a fully open tower.
		toMouth := math.Max(0, (height-b.captureBeamClearance())/math.Max(descent, 1))
		correction := math.Max(0, toMouth-captureResponseLead)
		reach := 0.5*lateral*correction*correction + b.tower.ArmTrackSpeed*toMouth
		if height > b.captureBeamClearance() && math.Abs(relAcross+acrossVel0*toMouth) > b.tower.ArmOpenGap/2-b.tower.BodyRadius+reach {
			return
		}
	}
	b.captureEntryHeight = math.Max(height, captureVerticalFinalFloor+12.0)
	b.captureEntryAlong = physics.Clamp(relAlong, 1.5, captureHandoverAlongOffset)
	orient := b.sensedOrientation
	if orient == (physics.Quaternion{}) {
		orient = b.attitude.Orientation
	}
	// Keep the rate-limited reference across handover. Resetting it to
	// the lagging body axis undoes the steering lead at the gate.
	if sensedFwd := orient.Rotate(physics.Vec3{X: 1}); sensedFwd.Norm() > 1e-6 && b.landingCommandedDir.Norm() < 0.5 {
		b.landingCommandedDir = sensedFwd.Unit()
	}
	b.attitude.Config.Bandwidth = 1.24
	b.attitude.Config.Damping = 1.12
	b.attitude.Config.MaxAngularAccel = 0.40
	maxGimbalDeg := 11.5
	if b.Config.MaxGimbalDegrees > 0 {
		maxGimbalDeg = math.Min(b.Config.MaxGimbalDegrees, 11.5)
	}
	b.attitude.Config.MaxGimbal = maxGimbalDeg * physics.DegToRad
	b.attitude.Config.GimbalRate = 18 * physics.DegToRad
	// Gate coordinates and terminal coordinates have different origins.
	// Invalidate the gate plan even if the physical engine set is unchanged.
	b.gfold.traj = nil
	b.gfold.valid = false
	b.gfold.attemptedMask = 0
	b.gfold.consecutiveFailures = 0
	b.captureStaging = true
	b.captureStartedAt = b.elapsed
	b.captureRecovery = false
	b.phase = BoosterFinalDivert
	b.updateLandingGuidance(nav, 0)
	log.Printf("🪂 Начат прямой заход в створ рук башни на T+%.1f с, высота %.1f м (над захватом %.1f м, Vz=%.1f м/с)",
		b.elapsed, nav.Altitude, height, nav.RadialVelocity)
}

// updateCaptureAbort контролирует геометрическую безопасность подхода к башне:
// при потере радиолазерного канала, невозможности затормозить перед фермой или
// исчерпании времени захода объявляет увод.
func (b *Booster) updateCaptureAbort(nav orbit.NavState) {
	if b.phase != BoosterFinalDivert || !b.captureStaging || b.abortReason != landingAbortNone {
		return
	}
	switch {
	case !b.towerLink:
		b.abandonCapture(nav, landingAbortCaptureLink)
	case b.propulsion.RunningEngines() < b.terminalLandingEngineCount():
		b.abandonCapture(nav, landingAbortEngines)
	case !b.towerGo():
		b.abandonCapture(nav, landingAbortCaptureLink)
	case b.captureCorridorLost(nav):
		b.abandonCapture(nav, landingAbortCaptureCorridor)
	case b.elapsed-b.captureStartedAt >= captureAttemptLimit:
		b.abandonCapture(nav, landingAbortCaptureTimeout)
	}
}

func (b *Booster) captureCorridorLost(nav orbit.NavState) bool {
	along, _, _ := b.tower.decompose(nav.Position, b.elapsed)
	clearance := along - b.towerClearanceEdge()
	if clearance <= 0 || b.crossDriftUnsafe(nav) {
		return true
	}
	towardTower := -physics.ECIToECEF(nav.GroundRelativeVelocity, b.elapsed).Dot(b.tower.along)
	if towardTower <= b.tower.MaxHorizontal {
		return false
	}

	mass := b.dryMass() + b.sensedFuelMass
	liveEngines := b.propulsion.Commissioned - b.propulsion.EnginesOut
	if mass <= 0 || liveEngines <= 0 {
		return true
	}
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	maxBrake := perEngine * float64(liveEngines) / mass * math.Sin(landingPoweredMaxTilt)
	return towardTower*captureResponseLead+landingStoppingDistance(towardTower, maxBrake) >= clearance
}

func (b *Booster) updateCaptureRecoveryAlignment(_ orbit.NavState) {}

// terminalLandingEngineCount возвращает штатное число камер на финальном
// участке захвата (три центральных двигателя).
func (b *Booster) terminalLandingEngineCount() int {
	if b.capturePairSelected {
		return captureApproachEngineCount
	}
	return landingEngineSequence[len(landingEngineSequence)-1]
}

// captureVerticalAccel ведёт монотонное вертикальное торможение вдоль глиссады
// без зависаний и без повторного набора высоты (скорость снижения строго > 0
// вплоть до контакта цапф с руками Mechazilla).
func (b *Booster) captureVerticalAccel(_ orbit.NavState, heightAboveCatch, descent, weightAccel float64) float64 {
	const throttleResponse = 0.25
	height := math.Max(heightAboveCatch-math.Max(0, descent)*throttleResponse, 0)
	brakingSpeed := math.Sqrt(captureContactSpeed*captureContactSpeed + 2*captureNominalDecel*height)
	targetDescent := physics.Clamp(brakingSpeed, 0.7, captureDescentMaxSpeed)

	feedforward := 0.0
	if brakingSpeed > 1e-3 && descent > 0 {
		feedforward = captureNominalDecel * math.Min(descent/brakingSpeed, 1.2)
	}
	return math.Max(weightAccel+(descent-targetDescent)*1.45+feedforward, 0)
}
