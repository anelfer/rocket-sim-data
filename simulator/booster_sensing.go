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
	"rocketTelemetrySim/simulator/propulsion"
)

// -----------------------------------------------------------------------------
// Навигация первой ступени по показаниям приборов.
//
// Ровно та же схема, что уже работает у корабля (Simulation.step,
// sensedNavState), перенесённая на бустер: канал положения и канал скорости
// в ECI, канал ориентации и канал остатка топлива. Настройки каналов взяты
// БЕЗ изменений (sensing.DefaultPositionSensor и соседние) — это то же самое
// приборное хозяйство того же носителя, и заводить бустеру собственные,
// более удобные характеристики значило бы подгонять условия задачи под
// ответ.
//
// Что остаётся истинным и почему:
//
//   - масса, удельный импульс, число зажжённых камер, время — это не
//     измерения, а внутренний учёт борта (заправка минус проинтегрированный
//     расход, паспорт двигателя, собственная команда, бортовые часы);
//   - вся физика — интегрирование, аэродинамический момент, проверка
//     касания воды, промах в точке касания. Промах особенно: он и есть
//     оценка работы наведения, и считать его по показаниям того же
//     наведения значило бы позволить ему поставить себе оценку самому.
// -----------------------------------------------------------------------------

// boosterSensorStreamSalt — произвольная, но ФИКСИРОВАННАЯ добавка, которой
// поток шума приборов бустера разводится с потоком приборов корабля из
// одного и того же зерна. Значение роли не играет, важно лишь чтобы оно не
// менялось: от него зависит воспроизводимость прогонов.
const boosterSensorStreamSalt = 0x9E3779B97F4A7C15

// initSensors создаёт измерительные каналы вместе с бустером, до начала полёта.
func (b *Booster) initSensors(seed int64, position, velocity physics.Vec3,
	orientation physics.Quaternion) {

	// Свой поток шума, разведённый от потока корабля тем же перемешиванием,
	// что Simulation разводит физику и приборы (см. splitMix64).
	//
	// Разводится именно от ЗЕРНА, а не броском общего генератора. Броском
	// было бы короче на строку, но он сдвигает общую последовательность —
	// и на том же зерне меняются показания приборов КОРАБЛЯ, который в
	// этот момент ещё летит. Его траектория поехала бы от появления
	// бустера, то есть по причине, к нему не относящейся, а
	// воспроизводимость прогонов по зерну — то, на чём здесь держится
	// вся диагностика. Ровно то же соображение записано и у самой
	// Simulation, где sensorRng разводится от seed перемешиванием, а не
	// броском s.rng.
	b.sensorRng = rand.New(rand.NewSource(int64(splitMix64(uint64(seed) ^ boosterSensorStreamSalt))))

	// Каналы положения и скорости обязаны стартовать УЖЕ показывающими
	// текущее значение: в момент отделения модуль положения порядка радиуса
	// Земли, скорости — километры в секунду, и канал, начатый с нуля, первые
	// секунды показывал бы не отсчёт, а собственный переходный процесс
	// (см. propulsion.NewSensorAt).
	b.positionSensor = sensing.NewVectorSensorAt(sensing.DefaultPositionSensor(), position)
	b.velocitySensor = sensing.NewVectorSensorAt(sensing.DefaultVelocitySensor(), velocity)
	b.sensedPosition = position
	b.sensedVelocity = velocity
	b.navPosition = position
	b.navVelocity = velocity

	// Каналу ориентации прайминг не нужен: его вход — вектор ошибки
	// относительно самой себя, то есть тождественный ноль (см.
	// sensing.AttitudeSensor.UpdateWith).
	b.attitudeSensor = sensing.NewAttitudeSensor(sensing.DefaultAttitudeSensor())
	b.sensedOrientation = orientation

	// Rate-канал того же гироскопа, отдельный от канала ориентации (см.
	// sensing.DefaultRateGyroSensor). Праймингом — как позиция/скорость, не
	// как ориентация: Omega не имеет специальной точки отсчёта «ошибка
	// относительно себя», ноль был бы законным, но неверным начальным
	// показанием, если бустер уже наследует вращение связки.
	b.rateSensor = sensing.NewVectorSensorWithBias(sensing.DefaultRateGyroSensor(),
		b.attitude.Omega, sensing.GyroTurnOnBiasSigma, b.sensorRng)
	b.sensedOmega = b.attitude.Omega

	// Акселерометр — праймингом на текущее (на этом шаге ещё нулевое)
	// кажущееся ускорение, тем же приёмом, что и rate-канал: это НАСТОЯЩЕЕ
	// значение b.apparentAccel в момент вызова, а не произвольный ноль.
	b.accelSensor = sensing.NewVectorSensorWithBias(sensing.DefaultAccelerometerSensor(),
		b.apparentAccel, sensing.AccelerometerBiasSigma, b.sensorRng)
	b.sensedApparentAccel = b.apparentAccel

	prop := b.propulsion.PropellantMass()
	b.fuelSensor = propulsion.NewSensorAt(propulsion.DefaultPropellantSensor(prop), prop)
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

	// Перед самими отсчётами — какой канал сейчас работает: бортовой или
	// лазерная связь с башней.
	if b.phase != BoosterAttached {
		b.updateTowerLink()
	}

	if v, valid := b.fuelSensor.UpdateWith(b.propulsion.PropellantMass(), dt, b.sensorRng, none); valid {
		b.sensedFuelMass = v
	}
	if m := b.positionSensor.UpdateWith(b.state.Position, dt, b.sensorRng, none); m.Valid {
		b.sensedPosition = m.Value
	}
	if m := b.velocitySensor.UpdateWith(b.state.Velocity, dt, b.sensorRng, none); m.Valid {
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

// sensedNavState собирает состояние навигации из ПОКАЗАНИЙ — то, чем
// распоряжается наведение бустера.
//
// Ветер вычисляется в точке показанного датчиком положения, а не истинного:
// бортовая модель атмосферы видит обстановку там, где, по её мнению,
// находится ступень. Тот же приём и то же обоснование, что в
// Simulation.sensedNavState.
//
// Масса берётся из бортовой ОЦЕНКИ остатка топлива (sensedFuelMass), а не
// из истинной массы в баках — тем же прибором (fuelSensor), которым уже
// пользуется остальное топливное учёта наведения (см. booster_plan.go,
// booster_ignition.go, booster_abort.go). Располагаемая тяга и удельный
// импульс остаются истинными: датчика давления в камере, из которого борт
// мог бы оценивать фактическую тягу, наведение пока не читает нигде (канал
// в SensorSuite.ChamberPressure существует, но идёт только в телеметрию) —
// это следующий шаг того же перехода, не сделанный в этом проходе. Время и
// фаза — бортовые часы и собственный учёт участка полёта, не измерения, и
// остаются истинными по построению. Остальные поля NewNavState выводит из
// положения и скорости сама, поэтому высота, скорости, местные оси,
// скоростной напор и элементы орбиты становятся «показанными» автоматически.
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

// sensedAttitudeIn — углы корпуса в местных осях по показанию гироскопа.
func (b *Booster) sensedAttitudeIn(frame physics.LocalFrame) physics.Attitude {
	return b.sensedOrientation.AttitudeIn(frame)
}

// -----------------------------------------------------------------------------
// Навигационный фильтр.
//
// Отдавать наведению СЫРОЕ показание датчика неправильно, и дело не в
// аккуратности. Канал положения шумит на пятнадцать метров, канал скорости
// на метр в секунду, оба отстают на 0.3 с, обновляются раз в 0.1 с и
// изредка пропадают на полсекунды. Контур посадки работает с постоянной
// времени в доли секунды, и такой вход он отрабатывает как реальное
// движение: измерено — скорость касания выросла с 2.3 до 45 м/с при
// НЕИЗМЕННОМ законе наведения, просто от подстановки сырых показаний
// вместо истины.
//
// На настоящем борту между приборами и наведением всегда стоит навигация:
// счисление по инерциальным измерениям, поправляемое редкими и шумными
// внешними отсчётами. Здесь то же самое в простейшей честной форме —
// фильтр с постоянными коэффициентами (комплементарный):
//
//   - счисление: положение и скорость продвигаются по ИЗВЕСТНОМУ борту
//     ускорению — тяга (борт знает её по давлению в камерах и знает, куда
//     повёрнут корпус) плюс притяжение. Это быстро и без шума, но копит
//     ошибку;
//   - коррекция: результат подтягивается к показаниям приборов с
//     коэффициентами, заданными полосой фильтра. Это медленно и шумно, но
//     не копит ошибку.
//
// Сумма даёт то, чего нет ни у одного из слагаемых по отдельности:
// гладкую оценку без накопления ошибки. Ветра и сопротивления счисление не
// знает — их невязку и снимает коррекция.
// -----------------------------------------------------------------------------

// navFilterBandwidth — полоса навигационного фильтра, рад/с.
//
// Выбрана из характеристик самих каналов, а не подбором: канал положения
// обновляется раз в UpdateInterval=0.1 с и имеет постоянную времени 0.3 с,
// то есть содержит осмысленную информацию до частот порядка 1/0.3 ≈ 3 рад/с.
// Фильтр берёт от приборов долю ниже этой границы, оставляя более быстрые
// движения счислению. Половина рад/с — с запасом ниже и одновременно
// заметно выше полосы контура наведения (см. gfoldTrack, ω ≤ Bandwidth/5),
// так что навигация не становится самым медленным звеном.
const navFilterBandwidth = 0.5

// navFilterDamping — относительное демпфирование фильтра. Единица —
// критическое: оценка сходится к показаниям без перерегулирования, которое
// в противном случае само стало бы источником колебаний.
const navFilterDamping = 1.0

// updateNavigation продвигает навигационное решение на такт.
//
// specificForce — кажущееся ускорение в осях ECI: то, что измеряет
// акселерометр, — ВСЕ силы, кроме тяготения, делённые на массу. И тяга, и
// аэродинамика; притяжение — нет, свободно падающий акселерометр
// показывает ноль.
//
// Включать сюда аэродинамику обязательно. Счисление по одной лишь тяге
// систематически ошибается на всё сопротивление, а на входе в плотные слои
// это десятки м/с²; фильтр такую ошибку не убирает, а лишь размазывает —
// установившаяся ошибка оценки скорости при постоянной невязке ускорения
// равна ей же, делённой на полосу фильтра, то есть те же десятки м/с.
func (b *Booster) updateNavigation(dt float64, specificForce physics.Vec3) {
	if b.sensorRng == nil || dt <= 0 {
		return
	}
	if b.towerLink {
		// The terminal channel already supplies filtered relative position and
		// velocity at the current epoch. A second pass through the slow cruise
		// filter would recreate the phase lag that the local sensor removes.
		b.navPosition = b.sensedPosition
		b.navVelocity = b.sensedVelocity
		return
	}

	// Счисление: известное ускорение плюс притяжение в оценённой точке.
	accel := specificForce.Add(physics.GravityAcceleration(b.navPosition))
	b.navPosition = b.navPosition.
		Add(b.navVelocity.Scale(dt)).
		Add(accel.Scale(dt * dt / 2))
	b.navVelocity = b.navVelocity.Add(accel.Scale(dt))

	// Коррекция по приборам. Коэффициенты — стандартные для фильтра
	// второго порядка: kp = 2ζω, kv = ω².
	w := navFilterBandwidth
	kp := 2 * navFilterDamping * w * dt
	kv := w * w * dt
	if kp > 1 {
		kp = 1
	}
	if kv > 1 {
		kv = 1
	}

	posErr := b.sensedPosition.Sub(b.navPosition)
	velErr := b.sensedVelocity.Sub(b.navVelocity)
	b.navPosition = b.navPosition.Add(posErr.Scale(kp))
	b.navVelocity = b.navVelocity.
		Add(posErr.Scale(kv)).
		Add(velErr.Scale(kp))

	if !b.navPosition.IsFinite() || !b.navVelocity.IsFinite() {
		// Расходящаяся оценка бесполезна и опасна: возвращаемся к
		// последнему достоверному показанию, а не продолжаем считать по
		// нечислам.
		b.navPosition, b.navVelocity = b.sensedPosition, b.sensedVelocity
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

	// The discrete first-order channel lags a constant-velocity ramp by
	// d*dt/(1-d), where d=exp(-dt/tau). Using the continuous approximation
	// tau here over-predicted the vehicle by about 20 m at the simulator's
	// dt=tau=50 ms. Propagate the observation by the exact sampled-data lag.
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
		b.towerPositionSensor = sensing.NewVectorSensorAt(
			sensing.TowerLinkPositionSensor(), positionECEF.Sub(target))
		b.towerVelocitySensor = sensing.NewVectorSensorAt(
			sensing.TowerLinkVelocitySensor(), groundECEF)
		log.Printf("📡 Бустер взят на сопровождение башней на T+%.1f с: "+
			"высота %.0f м, до площадки %.0f м — навигация по лазерному каналу",
			b.elapsed, alt, miss)
		return
	}

	b.towerPositionSensor = nil
	b.towerVelocitySensor = nil
	log.Printf("📡 Бустер потерял сопровождение башней на T+%.1f с", b.elapsed)
}
