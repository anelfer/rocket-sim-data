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
	captureBrakingHeight = 52.0

	// captureHandoverAlongOffset — вынос ворот входа наружу вдоль оси рук
	// (+tower.along, со стороны залива, вдали от фермы башни), м. Во время
	// финального снижения через последние ~52 м ступень одновременно смещается
	// внутрь створа к точке захвата и плавно выпрямляется к вертикали.
	captureHandoverAlongOffset = 14.0

	// Согласованные скорости в воротах передачи управления (C¹-сшивка с
	// профилем торможения терминального участка).
	captureHandoverAlongSpeed   = 2.2
	captureHandoverDescentSpeed = 11.6

	// Терминальный заход и захват всегда выполняются на трёх центральных
	// двигателях (#1, #2, #3), как на реальном Super Heavy.
	captureApproachEngineCount = boosterLandingLow

	captureDescentMaxSpeed    = 28.0
	captureContactSpeed       = 2.45
	captureTouchdownSpeed     = 2.32
	captureNominalDecel       = 8.65
	captureVerticalFinalFloor = 5.0
	captureResponseLead       = 0.21
	captureAttemptLimit       = 45.0
)

// captureBeamClearance — превышение над плоскостью захвата, выше которого
// срез сопел гарантированно проходит над габаритом балок рук.
func (b *Booster) captureBeamClearance() float64 {
	return b.tower.LugHeight + b.tower.ArmThickness/2 + b.tower.BodyRadius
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
	const finalAlongTarget = -0.8
	travel := entryOffset - finalAlongTarget
	span := topHeight - captureVerticalFinalFloor
	if span <= 0 || height <= captureVerticalFinalFloor {
		return finalAlongTarget, 0, 0
	}
	if height >= topHeight {
		return entryOffset, 0, 0
	}
	u := (height - captureVerticalFinalFloor) / span
	// Профиль Эрмита (2.25u² − 1.25u³): согласует входную продольную скорость в
	// воротах (u=1) с G-FOLD и плавно обнуляет скорость и наклон у захвата (u=0).
	smooth := u * u * (2.25 - 1.25*u)
	c1 := travel * u * (4.5 - 3.75*u) / span
	c2 := travel * (4.5 - 7.5*u) / (span * span)
	alongOffset = finalAlongTarget + travel*smooth
	if descent > 0 {
		targetAlongVel = -c1 * descent
		targetAlongAccel = c2*descent*descent + c1*aVertNet
	}
	return alongOffset, targetAlongVel, targetAlongAccel
}

// captureTranslationalState возвращает поступательное положение и скорость
// центра масс (перенесённые по местной вертикали на уровень цапф без паразитной
// обратной связи L·sin(θ) и ω×L от вращения 72-метрового корпуса), исключая
// неминимально-фазовую раскачку при наклоне тяги на терминальном участке.
func (b *Booster) captureTranslationalState(nav orbit.NavState) (along, across, alongVel, acrossVel float64) {
	uprightPoint := nav.Position.Add(nav.Frame.Up.Scale(b.tower.LugHeight))
	along, across, _ = b.tower.decompose(uprightPoint, b.elapsed)

	ground := physics.ECIToECEF(nav.Velocity.Sub(physics.CorotatingVelocity(uprightPoint)), b.elapsed)
	alongVel = ground.Dot(b.tower.along)
	acrossVel = ground.Dot(b.tower.across)
	return along, across, alongVel, acrossVel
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

	g := physics.GravityMagnitudeAtAltitude(nav.Altitude)
	leadHeight := math.Max(height-descent*captureResponseLead, 0)
	brakingSpeed := math.Sqrt(captureTouchdownSpeed*captureTouchdownSpeed + 2*captureNominalDecel*leadHeight)
	targetDescent := math.Min(captureDescentMaxSpeed, brakingSpeed)
	feedforward := 0.0
	if brakingSpeed <= targetDescent && brakingSpeed > 0.1 {
		ffScale := 1.0
		if descent < targetDescent {
			ffScale = physics.Clamp(1.0-(targetDescent-descent)/1.1, 0, 1)
		}
		if leadHeight <= 0 {
			ffScale *= physics.Clamp((descent-captureTouchdownSpeed+0.3)/0.8, 0, 1)
		}
		feedforward = captureNominalDecel * (descent / brakingSpeed) * ffScale
	}
	aVertCmd := math.Max(g-b.landingDragDecel(nav)+(descent-targetDescent)*1.35+feedforward, 0.35*g)

	per := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	maxThrust := per * float64(b.propulsion.Commissioned)
	minGroupThrust := maxThrust * b.minimumPhysicalThrustFraction()
	vertical := math.Max(aVertCmd*mass, 0.95*minGroupThrust)

	along, across, alongVel, acrossVel := b.captureTranslationalState(nav)
	armBlend := 0.25 + 0.75*(1.0-physics.Clamp(height/16.0, 0, 1))
	targetAlong, targetAcross := b.tower.trackedTarget(armBlend * b.towerBaseArmAcross)
	_, armCenterAcross := b.tower.trackedTarget(b.towerArmAcross)
	acrossClearErr := math.Abs(across - armCenterAcross)
	outwardDrift := (across-targetAcross)*acrossVel > 2.0
	if height <= 57.5 && height > 16.0 && descent > 5.5 && (outwardDrift || math.Abs(across-targetAcross) > 6.5) {
		extraBoost := 0.25 * physics.Clamp(math.Abs(across-targetAcross)-8.0, 0, 8.0)
		vertical = math.Max(vertical, (g+2.5+extraBoost)*mass)
	}

	aVertNet := math.Max(vertical, minGroupThrust)/mass - g + b.landingDragDecel(nav)
	alongOffset, refAlongVel, refAlongAccel := captureCorridorReference(
		height, b.captureEntryHeight, b.captureEntryAlong, descent, aVertNet)
	mouthHalfClear := math.Max(8.2, 0.5*b.tower.ArmOpenGap-b.tower.BodyRadius-2.3)
	if acrossClearErr > mouthHalfClear {
		minSafeAlong := (b.tower.armMouthOffset() + 2.0) * physics.Clamp((acrossClearErr-mouthHalfClear)/2.4, 0, 1)
		if minSafeAlong > alongOffset {
			alongOffset = minSafeAlong
			if refAlongVel < 0 {
				refAlongVel = 0
			}
			refAlongAccel = 0
		}
	}
	errAlong := along - (targetAlong + alongOffset)
	if refAlongAccel > 0 {
		if errAlong > 0.5 {
			refAlongAccel = 0
		} else {
			inwardRatio := physics.Clamp(-alongVel/math.Max(-refAlongVel, 1.2), 0, 1)
			refAlongAccel *= inwardRatio
		}
	}
	errAcross := across - targetAcross
	velErrAlong := alongVel - refAlongVel
	velErrAcross := acrossVel

	posErr := b.towerLateralVector(errAlong, errAcross)
	velErr := b.towerLateralVector(velErrAlong, velErrAcross)

	baseTiltDeg := 2.8 + 1.4*physics.Clamp(height/10.0, 0, 1)
	captureTiltCap := (baseTiltDeg + 12.8*physics.Clamp(height/captureBrakingHeight, 0, 1)) * physics.DegToRad
	limit := math.Min(captureTiltCap, landingUprightTiltLimit(nav.Altitude))
	maxLateral := math.Min(vertical*math.Tan(limit), math.Sqrt(math.Max(maxThrust*maxThrust-vertical*vertical, 0)))
	aLatMax := math.Max(maxLateral/mass, 0.4)

	// Раздельный по осям башни каскадный контур 4-го порядка с учётом правого
	// нуля УВТ ω_z = √(T·l_arm / I) ≈ 0.72 рад/с: более узкий поперечный створ
	// рук (±1.15 м) получает приоритет сходимости относительно продольного (±6 м),
	// а у самой плоскости захвата скорость сближения плавно зажимается под допуск
	// MaxHorizontal = 2.0 м/с.
	tRem := height / math.Max(descent, 1.0)
	vStopPosAlong := math.Sqrt(2.0 * 0.36 * aLatMax * math.Abs(errAlong))
	vCapAlong := math.Min(3.75, math.Min(0.85+0.15*height, vStopPosAlong))
	vDesAlong := physics.Clamp(-0.29*errAlong, -vCapAlong, vCapAlong)
	totalDesAlong := refAlongVel + vDesAlong
	distToFinalAlong := math.Max(along-(targetAlong-0.8), 0)
	vMaxInward := math.Min(6.10, math.Min(1.10+0.22*height,
		math.Sqrt(2.0*0.92*distToFinalAlong)+0.35*physics.Clamp(distToFinalAlong/2.5, 0, 1)))
	if totalDesAlong < -vMaxInward {
		totalDesAlong = -vMaxInward
		if refAlongAccel < 0 {
			refAlongAccel = 0
		}
	}

	vStopPosAcross := math.Sqrt(2.0 * 0.32 * aLatMax * math.Abs(errAcross))
	vStopTimeAcross := 0.42 + 0.48*aLatMax*tRem
	vNearAcross := 0.85 + 0.16*height
	vCapAcross := math.Min(3.55, math.Min(vNearAcross, math.Min(vStopPosAcross, vStopTimeAcross)))
	vDesAcross := physics.Clamp(-0.31*errAcross, -vCapAcross, vCapAcross)

	aAlong := refAlongAccel + 0.64*(totalDesAlong-alongVel)
	aAcross := 0.68 * (vDesAcross - velErrAcross)

	// Поперечный створ рук (±1.15 м) впятеро уже продольного (±6.0 м), поэтому
	// при насыщении полного бокового ускорения резервируем до 78% бюджета за
	// поперечным каналом, отдавая продольному ортогональный остаток конуса.
	aCmdRaw := b.towerLateralVector(aAlong, aAcross)
	saturated := aCmdRaw.Norm()*mass > maxLateral
	if saturated && aLatMax > 0 {
		aAcross = physics.Clamp(aAcross, -0.78*aLatMax, 0.78*aLatMax)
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

func (b *Booster) captureApproachActive() bool {
	return b.phase == BoosterFinalDivert && b.captureStaging && b.towerLink && b.abortReason == landingAbortNone
}

func (b *Booster) enterCaptureApproach(nav orbit.NavState) {
	if b.captureStaging || !b.landingPoweredPhase() || !b.towerLink || b.abortReason != landingAbortNone {
		return
	}
	height := b.catchAltitude(nav.Altitude)
	along0, across0, _, _ := b.captureTranslationalState(nav)
	targetAlong0, _ := b.tower.trackedTarget(0)
	relAlong := along0 - targetAlong0
	_ = across0

	maxEntryHeight := captureBrakingHeight + 16.0
	maxEntryDescent := 28.0
	if !b.gfoldCommandUsable() && (b.phase == BoosterFinalDivert || b.gfold.executed) {
		maxEntryDescent = 32.0
	}
	if height <= 0 || height > maxEntryHeight {
		return
	}
	if nav.RadialVelocity > -1.0 || math.Abs(nav.RadialVelocity) > maxEntryDescent {
		return
	}
	if b.propulsion.Commissioned > boosterLandingMid && height > 36.0 {
		return
	}
	b.captureEntryHeight = math.Max(height, captureVerticalFinalFloor+12.0)
	b.captureEntryAlong = physics.Clamp(relAlong, 1.5, captureHandoverAlongOffset+8.0)
	orient := b.sensedOrientation
	if orient == (physics.Quaternion{}) {
		orient = b.attitude.Orientation
	}
	if sensedFwd := orient.Rotate(physics.Vec3{X: 1}); sensedFwd.Norm() > 1e-6 {
		b.landingCommandedDir = sensedFwd.Unit()
	}
	b.attitude.Config.Bandwidth = 1.05
	b.attitude.Config.Damping = 1.45
	b.captureStaging = true
	b.captureStartedAt = b.elapsed
	b.captureRecovery = false
	b.phase = BoosterFinalDivert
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
	case b.captureCorridorLost(nav):
		b.abandonCapture(nav, landingAbortCaptureCorridor)
	case b.elapsed-b.captureStartedAt >= captureAttemptLimit:
		b.abandonCapture(nav, landingAbortCaptureTimeout)
	}
}

func (b *Booster) captureCorridorLost(nav orbit.NavState) bool {
	along, _, _ := b.tower.decompose(nav.Position, b.elapsed)
	clearance := along - b.towerClearanceEdge()
	if clearance <= 0 {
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
