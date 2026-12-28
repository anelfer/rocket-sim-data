package simulator

import (
	"log"
	"math"
	"math/rand"

	"rocketTelemetrySim/control"
	"rocketTelemetrySim/simulator/env"
	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/orbit/sensing"
	"rocketTelemetrySim/simulator/physics"
)

// -----------------------------------------------------------------------------
// Навигация первой ступени по показаниям приборов.
//
// Бустер ведёт собственное инерциальное счисление со старта. До захвата
// башней его корректируют показания GNSS, после захвата — относительные
// измерения башни. Множители ошибок однотипных приборов общие для обеих
// ступеней. Касание и промах проверяются по физическому состоянию ступени.
// -----------------------------------------------------------------------------

// boosterSensorStreamSalt выделяет из instrumentSeed отдельный
// воспроизводимый поток ошибок датчиков бустера.
const boosterSensorStreamSalt = 0x9E3779B97F4A7C15

// initSensors создаёт измерительные каналы вместе с бустером, до начала полёта.
func (b *Booster) initSensors(sensorSeed int64, position, velocity physics.Vec3,
	orientation physics.Quaternion) {

	// Отдельный поток не зависит от погоды и от опросов приборов корабля.
	b.sensorRng = rand.New(rand.NewSource(int64(splitMix64(uint64(sensorSeed) ^ boosterSensorStreamSalt))))
	m := b.Config.Manual.Effective()

	// На стартовом столе координаты в ECI уже имеют порядок радиуса Земли,
	// а скорость задаётся её вращением. Начальные значения каналов убирают
	// переходный процесс от нуля (см. propulsion.NewSensorAt).
	b.positionSensor = sensing.NewVectorSensorAt(sensing.DefaultPositionSensor().WithErrorScale(m.GNSS), position)
	b.velocitySensor = sensing.NewVectorSensorAt(sensing.DefaultVelocitySensor().WithErrorScale(m.GNSS), velocity)
	b.sensedPosition = position
	b.sensedVelocity = velocity
	b.navPosition = position
	b.navVelocity = velocity
	b.navAccelBias = physics.Vec3{}
	b.navObsPosition = position
	b.navObsVelocity = velocity
	b.lastGNSSPosSample = position
	b.lastGNSSVelSample = velocity

	// Каналу ориентации прайминг не нужен: его вход — вектор ошибки
	// относительно самой себя, то есть тождественный ноль (см.
	// sensing.AttitudeSensor.UpdateWith).
	b.attitudeSensor = sensing.NewAttitudeSensor(sensing.DefaultAttitudeSensor().WithErrorScale(m.Attitude))
	b.sensedOrientation = orientation

	// Для гироскопа и акселерометра масштабируем также начальное
	// смещение нуля. Дальнейший дрейф задаётся через WithErrorScale.
	b.rateSensor = sensing.NewVectorSensorWithBias(sensing.DefaultRateGyroSensor().WithErrorScale(m.Gyro),
		b.attitude.Omega, sensing.GyroTurnOnBiasSigma*m.Gyro, b.sensorRng)
	b.sensedOmega = b.attitude.Omega

	b.accelSensor = sensing.NewVectorSensorWithBias(sensing.DefaultAccelerometerSensor().WithErrorScale(m.Accelerometer),
		b.apparentAccel, sensing.AccelerometerBiasSigma*m.Accelerometer, b.sensorRng)
	b.sensedApparentAccel = b.apparentAccel

	prop := b.propulsion.PropellantMass()
	b.fuelSensor = newPropellantSensor(prop, m.Propellant)
	b.fuelLag = propellantLagEstimator{}
	b.sensedFuelMass = prop
}

// updateSensors снимает показания всех каналов — РОВНО ОДИН РАЗ за такт.
//
// Не внутри вспомогательных функций наведения: часть из них вызывается по
// два-три раза за такт по независимым причинам (landingAuthorityConstrainedThrust
// — и из выбора группы камер, и из расчёта дросселя), и повторный опрос
// сдвигал бы внутреннее состояние канала несколько раз за один и тот же
// интервал времени, искажая и постоянную времени, и статистику выбросов.
func (b *Booster) updateSensors(dt float64) {
	if b.sensorRng == nil {
		return
	}
	none := control.SensorOverrides{}

	// После разделения проверяем видимость башни. Бортовые приборы
	// продолжают работать и во время сопровождения.
	if b.phase != BoosterAttached {
		b.updateTowerLink()
	}

	b.gnssPosFresh = false
	b.gnssVelFresh = false
	b.towerObsFresh = false
	b.gnssPosDt += dt
	b.gnssVelDt += dt

	reading, valid := b.fuelSensor.UpdateWith(b.propulsion.PropellantMass(), dt, b.sensorRng, none)
	flow := b.propulsion.TotalFuelFlow + b.propulsion.TotalOxFlow
	b.sensedFuelMass = b.fuelLag.estimate(b.sensedFuelMass, reading, valid && b.fuelSensor.Fresh(),
		flow, dt, b.fuelSensor.Config.TimeConstant)
	if m := b.positionSensor.UpdateWith(b.state.Position, dt, b.sensorRng, none); m.Valid {
		if m.Value != b.lastGNSSPosSample {
			b.lastGNSSPosSample = m.Value
			b.gnssPosFresh = true
		}
		b.sensedPosition = m.Value
	}
	if m := b.velocitySensor.UpdateWith(b.state.Velocity, dt, b.sensorRng, none); m.Valid {
		if m.Value != b.lastGNSSVelSample {
			b.lastGNSSVelSample = m.Value
			b.gnssVelFresh = true
		}
		b.sensedVelocity = m.Value
	}
	if b.towerLink {
		b.updateTowerMeasurements(dt, none)
	}
	if m := b.attitudeSensor.UpdateWith(b.attitude.Orientation, dt, b.sensorRng, none); m.Valid {
		b.sensedOrientation = m.Orientation
	}
	if m := b.rateSensor.UpdateWith(b.attitude.Omega, dt, b.sensorRng, none); m.Valid {
		b.sensedOmega = m.Value
	}
	if m := b.accelSensor.UpdateWith(b.apparentAccel, dt, b.sensorRng, none); m.Valid {
		b.sensedApparentAccel = m.Value
	}
}

// sensedNavState передаёт наведению оценки положения и скорости из
// навигационного фильтра. Ветер вычисляется в оценённой точке полёта.
// Остаток топлива учитывает задержку датчика и расход между отсчётами
// (см. propellantLagEstimator). Располагаемую тягу, удельный импульс,
// время и фазу берём из состояния модели.
func (b *Booster) sensedNavState(trueNav orbit.NavState, wind env.WindModel) orbit.NavState {
	position := b.navPosition
	velocity := b.navVelocity
	altitude := position.Norm() - physics.EarthRadius

	var windVel physics.Vec3
	if wind != nil {
		windVel = wind.Velocity(position, altitude, b.elapsed)
	}
	mass := b.dryMass() + b.sensedFuelMass
	return orbit.NewNavState(position, velocity, windVel,
		mass, trueNav.AvailableThrust, trueNav.ISP, trueNav.Time, trueNav.Phase)
}

// sensedThrustDirection — направление тяги, каким его ВИДИТ борт: угол
// качания камер — собственная команда автопилота, известная точно (резольвер
// привода не моделируется отдельным шумом), приложенная к ориентации,
// которую борт знает лишь с точностью гироскопа (VehicleAttitude.
// SensedThrustDirection = controlOrientation + точный локальный вектор тяги).
//
// До появления отдельного решения «gimbal остаётся точным» эта функция
// нарочно ИГНОРИРОВАЛА качание камер — тогда точность привода была таким же
// открытым вопросом, как и точность гироскопа, и не учитывать его было
// безопаснее, чем гадать. Теперь, когда gimbal зафиксирован как измеряемый
// точно, включать его сюда не менее честно и заметно точнее — особенно там,
// где эта функция используется не как грубый признак «помогает/не помогает»
// (boostbackAlignment), а как основа непрерывного газового гейта
// (boostbackAlignmentError): несколько градусов отклонения камер — это
// системная, а не шумовая, разница, которую прежняя версия отбрасывала целиком.
func (b *Booster) sensedThrustDirection() physics.Vec3 {
	return b.attitude.SensedThrustDirection()
}

// -----------------------------------------------------------------------------
// Навигационный фильтр.
//
// Фильтр интегрирует измеренное акселерометром кажущееся ускорение
// с поправкой на оценку смещения нуля и добавляет ускорение свободного
// падения. В измерение уже входит действие тяги и аэродинамических сил.
// Накопленную ошибку счисления ограничивают поправки по GNSS или башне.
// -----------------------------------------------------------------------------

// navFilterBandwidth и navTowerFilterBandwidth задают полосу коррекции
// по GNSS и башне в рад/с. Для GNSS ограничиваем интервал между поправками
// в секундах и длину вектора невязки по положению (м) и скорости (м/с).
const (
	navFilterBandwidth      = 0.65
	navFilterDamping        = 1.0
	navTowerFilterBandwidth = 8.0
	navMaxSampleGap         = 0.5
	navGNSSPosGate          = 12.0
	navGNSSVelGate          = 0.6
)

func clampVecNorm(v physics.Vec3, limit float64) physics.Vec3 {
	if n := v.Norm(); n > limit && n > 0 {
		return v.Scale(limit / n)
	}
	return v
}

// updateNavigation обновляет оценку положения и скорости бустера.
// Для сравнения с GNSS прогноз фильтруется с той же постоянной времени,
// что и показания приёмника. Так задержка прибора учитывается до расчёта
// поправки. Новые отсчёты скорости уточняют и смещение акселерометра.
//
// Во время сопровождения башней счисление продолжается. Коррекцию вносим
// по относительным измерениям, когда доступны и положение, и скорость.
func (b *Booster) updateNavigation(dt float64, specificForce physics.Vec3) {
	if b.sensorRng == nil || dt <= 0 {
		return
	}

	// 1. Счисление БИНС с вычетом оценённого смещения нуля акселерометра.
	accel := specificForce.Sub(b.navAccelBias).Add(physics.GravityAcceleration(b.navPosition))
	b.navPosition = b.navPosition.
		Add(b.navVelocity.Scale(dt)).
		Add(accel.Scale(dt * dt / 2))
	b.navVelocity = b.navVelocity.Add(accel.Scale(dt))

	// Прямая модель измерительного канала GNSS той же постоянной времени.
	posTau := 0.3
	if b.positionSensor != nil && b.positionSensor.X != nil && b.positionSensor.X.Config.TimeConstant > 0 {
		posTau = b.positionSensor.X.Config.TimeConstant
	}
	velTau := 0.3
	if b.velocitySensor != nil && b.velocitySensor.X != nil && b.velocitySensor.X.Config.TimeConstant > 0 {
		velTau = b.velocitySensor.X.Config.TimeConstant
	}
	posDecay := math.Exp(-dt / posTau)
	velDecay := math.Exp(-dt / velTau)
	b.navObsPosition = b.navPosition.Add(b.navObsPosition.Sub(b.navPosition).Scale(posDecay))
	b.navObsVelocity = b.navVelocity.Add(b.navObsVelocity.Sub(b.navVelocity).Scale(velDecay))

	// 2. Терминальная относительная коррекция от локальной системы башни.
	if b.towerLink {
		if b.towerObsFresh {
			wt := navTowerFilterBandwidth
			kpt := 1 - math.Exp(-2*navFilterDamping*wt*dt)
			kvt := math.Min(wt*wt*dt, 1.0)
			posErr := b.sensedPosition.Sub(b.navPosition)
			velErr := b.sensedVelocity.Sub(b.navVelocity)
			b.navPosition = b.navPosition.Add(posErr.Scale(kpt))
			b.navVelocity = b.navVelocity.Add(posErr.Scale(kvt * 0.15)).Add(velErr.Scale(kpt))
			b.navObsPosition = b.navPosition
			b.navObsVelocity = b.navVelocity
			b.gnssPosDt, b.gnssVelDt = 0, 0
		}
		if !b.navPosition.IsFinite() || !b.navVelocity.IsFinite() {
			b.navPosition, b.navVelocity = b.sensedPosition, b.sensedVelocity
		}
		return
	}

	// 3. Коррекция по новым эпохам GNSS с подавлением выбросов и оценкой bias IMU.
	w := navFilterBandwidth
	biasLimit := 4 * sensing.AccelerometerBiasSigma
	if b.gnssPosFresh {
		dtPos := math.Min(b.gnssPosDt, navMaxSampleGap)
		b.gnssPosDt = 0
		kp := math.Min(2*navFilterDamping*w*dtPos, 1.0)
		kv := math.Min(w*w*dtPos, 1.0)
		posInnov := clampVecNorm(b.sensedPosition.Sub(b.navObsPosition), navGNSSPosGate)
		dPos := posInnov.Scale(kp)
		b.navPosition = b.navPosition.Add(dPos)
		b.navObsPosition = b.navObsPosition.Add(dPos)
		dVelFromPos := posInnov.Scale(kv)
		b.navVelocity = b.navVelocity.Add(dVelFromPos)
		b.navObsVelocity = b.navObsVelocity.Add(dVelFromPos)
	}
	if b.gnssVelFresh {
		dtVel := math.Min(b.gnssVelDt, navMaxSampleGap)
		b.gnssVelDt = 0
		kpVel := math.Min(2*navFilterDamping*w*dtVel, 1.0)
		kb := 0.15 * w * w * dtVel
		velInnov := clampVecNorm(b.sensedVelocity.Sub(b.navObsVelocity), navGNSSVelGate)
		dVel := velInnov.Scale(kpVel)
		b.navVelocity = b.navVelocity.Add(dVel)
		b.navObsVelocity = b.navObsVelocity.Add(dVel)
		b.navAccelBias = clampVecNorm(b.navAccelBias.Sub(velInnov.Scale(kb)), biasLimit)
	}

	if !b.navPosition.IsFinite() || !b.navVelocity.IsFinite() {
		b.navPosition, b.navVelocity = b.sensedPosition, b.sensedVelocity
		b.navObsPosition, b.navObsVelocity = b.navPosition, b.navVelocity
	}
}

// logNavError печатает одну строку в секунду: насколько бортовая ОЦЕНКА
// (навигационный фильтр, показание гироскопа) расходится с ИСТИННЫМ
// состоянием. Диагностика для настройки шума приборов — не часть контура
// управления, она не читает ничего, чем распоряжается наведение, только
// сравнивает то, что наведение уже использует (navPosition/navVelocity/
// sensedOrientation/sensedOmega), с состоянием физики.
func (b *Booster) logNavError() {
	if b.sensorRng == nil {
		return
	}
	if b.navErrLastLog == math.Trunc(b.elapsed) {
		return
	}
	b.navErrLastLog = math.Trunc(b.elapsed)

	posErr := b.navPosition.Sub(b.state.Position).Norm()
	velErr := b.navVelocity.Sub(b.state.Velocity).Norm()

	attErr := b.sensedOrientation.Conjugate().Multiply(b.attitude.Orientation).Normalized()
	if attErr.W < 0 {
		attErr = physics.Quaternion{W: -attErr.W, X: -attErr.X, Y: -attErr.Y, Z: -attErr.Z}
	}
	attErrDeg := 2 * math.Acos(math.Min(1, attErr.W)) * physics.RadToDeg

	omegaErrDeg := b.sensedOmega.Sub(b.attitude.Omega).Norm() * physics.RadToDeg

	log.Printf("🛰️ NAV ERR T+%.1f с: Δpos=%.1f м Δvel=%.2f м/с Δatt=%.2f° Δω=%.2f°/с",
		b.elapsed, posErr, velErr, attErrDeg, omegaErrDeg)
}

// Лазерная связь с башней.
//
// towerLinkAltitude, towerLinkRange — условия видимости: башня берёт
// ступень на сопровождение, когда та уже близко и по высоте, и по
// горизонтали. Пять километров высоты и десять по горизонтали — это
// последние полминуты полёта, где точность и нужна: выше и дальше линия
// идёт сквозь слишком много атмосферы под слишком малым углом.
//
// towerLinkHysteresis — запас на возврат: без него канал моргал бы на
// границе, а каждое переключение — это скачок характеристик навигации.
const (
	towerLinkAltitude   = 5000.0
	towerLinkRange      = 10000.0
	towerLinkHysteresis = 1.15
)

// updateTowerMeasurements forms an Earth-fixed relative observation and then
// reconstructs the equivalent ECI state at the observation epoch. The sensor
// therefore sees distance and closing speed to the catch point, not a
// six-megametre coordinate moving through ECI with Earth rotation.
func (b *Booster) updateTowerMeasurements(dt float64, overrides control.SensorOverrides) {
	if b.towerPositionSensor == nil || b.towerVelocitySensor == nil {
		return
	}
	target := b.tower.TargetECEF()
	positionECEF := physics.ECIToECEF(b.state.Position, b.elapsed)
	relativePosition := positionECEF.Sub(target)

	groundECI := b.state.Velocity.Sub(physics.CorotatingVelocity(b.state.Position))
	relativeVelocity := physics.ECIToECEF(groundECI, b.elapsed)

	pm := b.towerPositionSensor.UpdateWith(relativePosition, dt, b.sensorRng, overrides)
	vm := b.towerVelocitySensor.UpdateWith(relativeVelocity, dt, b.sensorRng, overrides)
	if !pm.Valid || !vm.Valid {
		return
	}

	// При постоянной скорости дискретный фильтр отстаёт на d·dt/(1−d),
	// где d = exp(−dt/τ). При dt = τ = 50 мс задержка равна примерно 29 мс.
	// Подстановка τ завысила бы поправку положения на 21 м при 1 км/с.
	tau := b.towerPositionSensor.X.Config.TimeConstant
	lag := 0.0
	if tau > 0 {
		d := math.Exp(-dt / tau)
		if d < 1 {
			lag = d * dt / (1 - d)
		}
	}
	relativeNow := pm.Value.Add(vm.Value.Scale(lag))
	position := physics.ECEFToECI(target.Add(relativeNow), b.elapsed)
	ground := physics.ECEFToECI(vm.Value, b.elapsed)
	b.sensedPosition = position
	b.sensedVelocity = ground.Add(physics.CorotatingVelocity(position))
	b.towerObsFresh = true
}

// updateTowerLink подключает и отключает отдельный канал относительной
// навигации. Бортовой GNSS/INS продолжает работать в фоне, поэтому при
// пропадании линии визирования возврат к нему не требует разогрева датчика.
func (b *Booster) updateTowerLink() {
	if b.positionSensor == nil || b.velocitySensor == nil {
		return
	}

	alt := b.state.Altitude()
	miss, _, _ := b.landingMiss(b.state.Position, b.elapsed)

	altLimit, rangeLimit := towerLinkAltitude, towerLinkRange
	if b.towerLink {
		altLimit *= towerLinkHysteresis
		rangeLimit *= towerLinkHysteresis
	}

	linked := alt >= 0 && alt <= altLimit && miss <= rangeLimit
	if linked == b.towerLink {
		return
	}
	b.towerLink = linked

	if linked {
		target := b.tower.TargetECEF()
		positionECEF := physics.ECIToECEF(b.state.Position, b.elapsed)
		groundECI := b.state.Velocity.Sub(physics.CorotatingVelocity(b.state.Position))
		groundECEF := physics.ECIToECEF(groundECI, b.elapsed)
		scale := b.Config.Manual.Effective().Tower
		b.towerPositionSensor = sensing.NewVectorSensorAt(
			sensing.TowerLinkPositionSensor().WithErrorScale(scale), positionECEF.Sub(target))
		b.towerVelocitySensor = sensing.NewVectorSensorAt(
			sensing.TowerLinkVelocitySensor().WithErrorScale(scale), groundECEF)
		log.Printf("📡 Бустер взят на сопровождение башней на T+%.1f с: "+
			"высота %.0f м, до площадки %.0f м — навигация по лазерному каналу",
			b.elapsed, alt, miss)
		return
	}

	b.towerPositionSensor = nil
	b.towerVelocitySensor = nil
	log.Printf("📡 Бустер потерял сопровождение башней на T+%.1f с", b.elapsed)
}
