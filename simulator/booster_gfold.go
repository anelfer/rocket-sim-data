package simulator

import (
	"log"
	"math"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/orbit/gfold"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

// -----------------------------------------------------------------------------
// Наведение посадочного импульса первой ступени по G-FOLD.
//
// Что заменено. Прежний закон решал две задачи по отдельности: вертикальный
// канал вёл снижение по профилю v(h)=√(v_кас²+2·a·h), горизонтальный гасил
// снос к нулю за оценённое время до касания. Ни у того, ни у другого не было
// понятия «точка посадки»: попытка добавить его отдельным членом коррекции
// положения уже предпринималась и была откачена — при времени до касания в
// единицы секунд и унаследованном промахе в километры требуемое боковое
// ускорение выходило за все физические пределы, а направление цели начинало
// колебаться быстрее, чем корпус успевал поворачиваться. Итог был измерим:
// приводнение мягкое (2.1-2.4 м/с), но за 56-87 км от площадки, причём с
// четвертью заправки (225-235 т), так и не потраченной ни на что.
//
// Причина не в подборе коэффициентов. Задача «прийти в точку с нулевой
// скоростью, уложившись в границы тяги и не потратив лишнего» — это задача
// оптимального управления, и решать её надо как задачу оптимального
// управления, а не двумя независимыми регуляторами, каждый из которых видит
// свою половину. Ровно это и делает G-FOLD (см. simulator/orbit/gfold):
// строит траекторию целиком, с явной целью и явными ограничениями; между
// пересчётами её управление интерполируется и дополняется обратной связью.
//
// Что оставлено без изменений (и почему): выбор группы камер
// (updateLandingEngineGroup), ограничение по располагаемому управляющему
// моменту (landingAuthorityConstrainedThrust), профиль разворота цели
// (landingBurnTarget), сглаживание дросселя. Всё это — не закон наведения,
// а исполнительная часть: она отрабатывает ЛЮБОЙ требуемый вектор тяги, и
// заменять её вместе с законом не было причин.
// -----------------------------------------------------------------------------

// Постоянные времени контура наведения.
const (
	// gfoldResolveInterval — период пересчёта траектории на посадочном
	// импульсе, с. Не «чем чаще, тем лучше»: между пересчётами наведение
	// летит по УЖЕ найденной оптимальной траектории, и пересчёт нужен не
	// для управления как такового, а чтобы учесть накопившееся расхождение
	// с планом. Одна секунда — тот же порядок, что постоянная времени
	// самой тяги (throttleFilterTime): пересчитывать план быстрее, чем
	// двигатель успевает отозваться на предыдущую команду, значит
	// планировать по несуществующему состоянию.
	gfoldResolveInterval = 1.0

	// gfoldMinTimeToGo — ниже этого остатка времени полёта задача больше
	// не пересчитывается, и наведение доводит посадку по последней
	// найденной траектории, с обратной связью. Величина — удвоенная
	// постоянная времени тяги: траекторию короче того времени, за которое
	// тяга физически успевает измениться, планировать не о чем.
	gfoldMinTimeToGo = 2 * throttleFilterTime

	// gfoldNodes — целевое число интервалов сетки. Шаг выбирается как
	// t_ост/gfoldNodes (см. gfoldStep), а не наоборот: так стоимость
	// решения постоянна на всём импульсе (она растёт как куб числа узлов),
	// а точность сетки САМА улучшается по мере приближения к площадке —
	// там, где она и нужна.
	gfoldNodes = 20

	// gfoldMinStep, gfoldMaxStep — границы шага сетки, с.
	gfoldMinStep = 0.25
	gfoldMaxStep = 5.0

	// gfoldCoastProbeInterval — период проверки «пора ли зажигать» на
	// пассивном участке, с (см. gfoldIgnitionReady).
	gfoldCoastProbeInterval = 5.0

	// gfoldGlideSlope — угол посадочного конуса над горизонтом, рад.
	// Конус строится вокруг САМОЙ точки касания (см. gfold/problem.go) и
	// запрещает подход к ней снизу или по пологой траектории. Сорок пять
	// градусов — не подобранное значение: это угол, при котором
	// горизонтальное удаление от точки касания не превосходит превышения
	// над ней, то есть аппарат всё время «над» своей целью, а не сбоку.
	gfoldGlideSlope = 45 * physics.DegToRad

	// gfoldGlideApex — насколько ниже точки касания опущена вершина
	// конуса, м. У самой вершины конус вырождается в точку, и терминальный
	// узел оказывался бы ровно в его особенности. Половина диаметра
	// ступени — характерный размер самого аппарата, меньше которого
	// говорить о его положении бессмысленно.
	gfoldGlideApex = 4.5

	// gfoldMaxTilt — потолок угла отклонения тяги от вертикали, рад.
	// Реально используемый угол считается по РАСПОЛАГАЕМОМУ управляющему
	// моменту (см. landingPointingLimit) и почти всегда меньше; потолок
	// нужен, чтобы на малом скоростном напоре, где момента хватает на что
	// угодно, наведение не запланировало полёт боком.
	gfoldMaxTilt = 26 * physics.DegToRad
)

// gfoldTouchdownTolerance — при каком промахе цель считается достигнутой, м.
//
// Не круглое число: это утроенный порог шума канала положения навигации
// (sensing.DefaultPositionSensor). Требовать от наведения точности выше
// той, с которой борт вообще знает своё положение, бессмысленно — «промах»
// в пределах этой величины неотличим от нулевого никакими средствами
// самого аппарата.
const gfoldTouchdownTolerance = 0.5

// gfoldCatchDescentSpeed keeps margin below the tower's hard vertical-speed
// limit while still crossing the catch plane with the engines lit.
const gfoldCatchDescentSpeed = 1.0

// gfoldDescentMargin is retained for the engine-group handover predictor: the
// next group should be able to descend with margin before it is selected.
const gfoldDescentMargin = 0.9

// gfoldGuidance — состояние контура наведения посадочного импульса.
type gfoldGuidance struct {
	// traj — последняя найденная траектория. nil означает «решения ещё
	// нет»: наведение в этом случае не выдумывает команду, а честно
	// сообщает об этом вызывающей стороне.
	traj *gfold.Trajectory

	// solvedAt — модельное время, на которое посчитана traj, с.
	solvedAt float64
	// attemptedAt is separate from solvedAt: a failed replan must not move the
	// time origin of the last valid trajectory.
	attemptedAt float64

	// group — число камер, при котором решалась задача. Смена группы
	// меняет обе границы тяги скачком, и прежняя траектория может стать
	// не просто неоптимальной, а недопустимой — это отдельный повод
	// пересчитать, не дожидаясь очередного периода.
	group int

	// probedAt — когда в последний раз проверялась достижимость площадки
	// на пассивном участке (см. gfoldIgnitionReady).
	probedAt float64

	// consecutiveFailures — сколько решений подряд не удалось получить.
	// Задаёт выдержку между попытками (см. gfoldRetryInterval): бортовой
	// оптимизатор, которому задача не даётся, не должен молотить её заново
	// каждые две секунды — состояние за это время меняется мало, ответ
	// будет тот же, а такт наведения уходит целиком. То же и в жизни:
	// повторять расчёт чаще, чем меняются исходные данные, бессмысленно.
	consecutiveFailures int

	// command — требуемый вектор тяги (Н, оси ECI), посчитанный РОВНО ОДИН
	// РАЗ за такт (см. updateLandingGuidance). Кэш здесь не ради скорости:
	// вниз по такту требуемая тяга запрашивается трижды по независимым
	// поводам (выбор группы камер, цель ориентации, уставка дросселя), и
	// пересчёт задачи оптимизации на каждый из них означал бы и тройную
	// стоимость, и — хуже — три РАЗНЫХ ответа на одном такте.
	command physics.Vec3
	valid   bool
	// executed records that a valid plan has actually driven the actuators.
	// It prevents a late fallback from returning to the staging point after
	// G-FOLD has already committed to the tower catch point.
	executed bool

	// Результат последней проверки достижимости площадки на пассивном
	// участке (см. gfoldIgnitionReady) — по нему видно, ПОЧЕМУ импульс
	// ещё не зажжён: цель недостижима вовсе, решатель не сошёлся или
	// решение есть, но промах пока велик.
	probeStatus gfold.Status
	probeMiss   float64
	probeTof    float64
	probeGate   bool

	// tilt — предельный угол отклонения тяги от вертикали, с которым
	// решалась последняя задача (см. landingPointingLimit). Тем же
	// пределом ограничивается и команда обратной связи.
	tilt float64

	// gateAlongOffset — текущее продольное смещение ворот входа (+tower.along),
	// монотонно сужающееся вдоль луча глиссады к точке захвата, чтобы G-FOLD
	// никогда не разворачивал ступень наружу от башни после раннего выхода в створ.
	gateAlongOffset float64

	// Диагностика, уходящая в телеметрию.
	status            gfold.Status
	solves            int
	failures          int
	infeasible        int
	solverFailed      int
	missRejected      int
	lastFailureReason string
	miss              float64
	slack             float64
	timeOfFlig        float64
	trackPos          float64
	trackVel          float64
	nodes             int
	step              float64
	fuelPlan          float64
}

// landingFrame — оси посадочной системы координат: начало в точке посадки,
// X на восток, Y на север, Z вверх, всё в осях ECEF (то есть система
// связана с вращающейся Землёй).
//
// Почему во вращающейся, а не в инерциальной. Цель посадки неподвижна
// относительно поверхности, а не относительно звёзд: за девяносто секунд
// посадочного импульса площадка уезжает в инерциальном пространстве почти
// на сорок километров. В связанной с Землёй системе цель стоит на месте, а
// плата за это — силы Кориолиса и центробежная, которые входят в уравнение
// движения. Они линейны по скорости и положению, то есть по переменным
// задачи, и записать их прямо в динамику значило бы потерять её линейность
// вместе со всей выпуклостью. Поэтому они замораживаются по предыдущей
// найденной траектории и уходят в известное поузловое слагаемое (см.
// gfoldBias) — тем же приёмом, что и аэродинамическое сопротивление.
type landingFrame struct {
	origin physics.Vec3 // ECEF-положение точки посадки
	east   physics.Vec3
	north  physics.Vec3
	up     physics.Vec3
	// elapsed — момент, на который построена система (нужен для перевода
	// векторов обратно в ECI).
	elapsed float64
}

func (b *Booster) gfoldAcceptanceTolerance() float64 {
	if b.gfoldUsesCaptureGate() {
		return 14.0
	}
	return gfoldTouchdownTolerance
}

// gfoldUsesCaptureGate сообщает, что выпуклый планировщик ведёт ступень к
// наклонным воротам входа в створ рук Mechazilla (C¹-сшивка с captureThrust),
// а не тормозит в полный ноль высоко над башней.
func (b *Booster) gfoldUsesCaptureGate() bool {
	return b.landingPoweredPhase() && b.abortReason == landingAbortNone && !b.captureStaging
}

// gfoldAimPoint задаёт высоту ворот передачи управления в створ рук башни.
func (b *Booster) gfoldAimPoint() physics.Geodetic {
	aim := b.landingAimPoint()
	if b.gfoldUsesCaptureGate() {
		aim.Altitude += captureBrakingHeight
	}
	return aim
}

func (b *Booster) currentGateAlongOffset() float64 {
	if b.gfold.gateAlongOffset > 0 {
		return b.gfold.gateAlongOffset
	}
	return captureHandoverAlongOffset
}

func (b *Booster) newLandingFrame() landingFrame {
	origin := physics.GeodeticToECEF(b.gfoldAimPoint())
	if b.gfoldUsesCaptureGate() {
		// Смещаем ворота наружу вдоль открытого створа рук (+tower.along),
		// чтобы ступень подходила к башне по диагонали со стороны залива.
		origin = origin.Add(b.tower.along.Scale(b.currentGateAlongOffset()))
	}
	local := physics.NewLocalFrame(origin)
	return landingFrame{
		origin:  origin,
		east:    local.East,
		north:   local.North,
		up:      local.Up,
		elapsed: b.elapsed,
	}
}

func (b *Booster) gfoldTargetVelocity(nav orbit.NavState, f landingFrame) physics.Vec3 {
	if b.gfoldUsesCaptureGate() {
		alongSpeed := captureHandoverAlongSpeed * (b.currentGateAlongOffset() / captureHandoverAlongOffset)
		inward := b.tower.along.Scale(-alongSpeed)
		vGateZ := captureHandoverDescentSpeed
		if b.catchAltitude(nav.Altitude) < 220.0 {
			vGateZ = 14.8
		}
		if curDescent := -nav.RadialVelocity; curDescent > 0 && curDescent < vGateZ*1.18 {
			// При малом остатке топлива минимальная тяга 3 камер приближается к весу
			// (Tmin(3) ≈ m·g), поэтому ступень физически не может разгоняться вниз
			// быстрее текущей скорости снижения; целевая скорость в воротах обязана
			// оставаться достижимой торможением сверху вниз.
			vGateZ = physics.Clamp(curDescent*0.86, 4.8, vGateZ)
		}
		return physics.Vec3{
			X: inward.Dot(f.east),
			Y: inward.Dot(f.north),
			Z: -vGateZ,
		}
	}
	return physics.Vec3{Z: -gfoldCatchDescentSpeed}
}

// project переводит ECI-положение в координаты посадочной системы.
func (f landingFrame) project(positionECI physics.Vec3, elapsed float64) physics.Vec3 {
	d := physics.ECIToECEF(positionECI, elapsed).Sub(f.origin)
	return physics.Vec3{X: d.Dot(f.east), Y: d.Dot(f.north), Z: d.Dot(f.up)}
}

// projectVelocity переводит скорость ОТНОСИТЕЛЬНО ПОВЕРХНОСТИ (ECI-оси) в
// координаты посадочной системы.
func (f landingFrame) projectVelocity(groundVelocityECI physics.Vec3, elapsed float64) physics.Vec3 {
	v := physics.ECIToECEF(groundVelocityECI, elapsed)
	return physics.Vec3{X: v.Dot(f.east), Y: v.Dot(f.north), Z: v.Dot(f.up)}
}

// toECI переводит вектор из посадочной системы обратно в оси ECI.
func (f landingFrame) toECI(v physics.Vec3, elapsed float64) physics.Vec3 {
	ecef := f.east.Scale(v.X).Add(f.north.Scale(v.Y)).Add(f.up.Scale(v.Z))
	return physics.ECEFToECI(ecef, elapsed)
}

// rotationVector возвращает угловую скорость Земли в осях посадочной
// системы — нужна для сил Кориолиса и центробежной.
func (f landingFrame) rotationVector() physics.Vec3 {
	w := physics.Vec3{Z: physics.EarthAngularVelocity} // в ECEF ось вращения — Z
	return physics.Vec3{X: w.Dot(f.east), Y: w.Dot(f.north), Z: w.Dot(f.up)}
}

// gfoldState возвращает положение и скорость ступени в посадочной системе
// по ПОКАЗАНИЯМ навигации.
func (b *Booster) gfoldState(nav orbit.NavState, f landingFrame) gfold.State {
	return gfold.State{
		Position: f.project(nav.Position, b.elapsed),
		Velocity: f.projectVelocity(nav.GroundRelativeVelocity, b.elapsed),
	}
}

// gfoldStep выбирает шаг сетки под остаток времени полёта.
func gfoldStep(timeToGo float64) float64 {
	step := timeToGo / gfoldNodes
	return physics.Clamp(step, gfoldMinStep, gfoldMaxStep)
}

// landingPointingLimit возвращает предельный угол отклонения тяги от
// вертикали, который корпус способен УДЕРЖАТЬ на текущем скоростном напоре,
// рад.
//
// Это тот же вопрос, на который отвечает landingAuthorityConstrainedThrust
// (Stage 4.6), но заданный на этап раньше. Там наклон, уже назначенный
// наведением, урезается постфактум; здесь ограничение входит в САМУ задачу
// оптимизации, и наведение просто не может запланировать траекторию, для
// которой не хватит управляющего момента. Разница существенна: урезанная
// постфактум команда рассогласуется с траекторией, по которой считался
// весь остальной план, а ограничение внутри задачи учитывается всеми
// остальными узлами сразу.
//
// Считается двоичным поиском по углу: для каждого кандидата берётся
// предсказанный аэродинамический момент (landingPredictedAoAAndAeroTorque)
// и сравнивается с реально располагаемым (landingAvailableCorrectiveTorque)
// — те же две функции, которыми пользуется и постфактумное ограничение, а
// не отдельная упрощённая оценка.
func (b *Booster) landingPointingLimit(nav orbit.NavState, indices []int) float64 {
	mach := 0.0
	if ss := physics.Atmosphere(nav.Altitude).SoundSpeed; ss > 0 {
		mach = nav.AirRelativeVelocity.Norm() / ss
	}
	// Момент считается для ЗАДАННОГО состава камер, а не для работающих
	// сейчас: на пассивном участке (проверка «пора ли зажигать») камеры
	// ещё погашены, и располагаемый момент от них нулевой — предел,
	// посчитанный по ним, запретил бы любой наклон и объявил бы
	// достижимую площадку недостижимой.
	available := b.availableCorrectiveTorqueFor(nav, mach, indices)

	// Ось наклона выбирается в плоскости «вертикаль — направление сноса»:
	// именно туда наведение и захочет отклонить тягу, чтобы гасить снос.
	lateral := landingHorizontalVelocity(nav)
	if lateral.Norm() < 1e-6 {
		lateral = nav.Frame.East
	}
	lateral = lateral.Unit()

	holds := func(angle float64) bool {
		dir := nav.Frame.Up.Scale(math.Cos(angle)).Add(lateral.Scale(math.Sin(angle)))
		_, aero := b.landingPredictedAoAAndAeroTorque(nav, dir, mach)
		return available >= aero
	}

	if holds(gfoldMaxTilt) {
		return gfoldMaxTilt
	}
	lo, hi := 0.0, gfoldMaxTilt
	for i := 0; i < 12; i++ {
		mid := (lo + hi) / 2
		if holds(mid) {
			lo = mid
		} else {
			hi = mid
		}
	}
	return lo
}

func plannedLandingGroup(initial int, schedule []int, scheduleAt []float64, t float64) int {
	group := initial
	for i := 1; i < len(schedule) && i < len(scheduleAt); i++ {
		if scheduleAt[i] > t {
			break
		}
		if schedule[i] > 0 && schedule[i] < group {
			group = schedule[i]
		}
	}
	return group
}

// gfoldVehicle assembles node-wise thrust bounds for the independently
// predicted engine-group schedule. The discrete schedule is fixed outside
// the convex solve; changing it is a replan, not a decision variable.
func (b *Booster) gfoldVehicle(nav orbit.NavState, engines, nodes int,
	altitudes []float64, refVel []physics.Vec3, indices []int, schedule []int, scheduleAt []float64, step float64) gfold.Vehicle {

	stage := b.Config.FirstStage

	// Earlier attempts derived a switching schedule from G-FOLD's own
	// solution, creating a circular dependency. predictLanding is a separate
	// propulsion/drag forecast and supplies a fixed schedule before solving.
	// The actual group remains authoritative and is checked before executing
	// each command; any different handover causes an immediate replan.
	rho1 := make([]float64, nodes+1)
	rho2 := make([]float64, nodes+1)
	thetaMax := b.gfoldTilt(nav, indices)
	q0 := 0.5 * physics.Atmosphere(nav.Altitude).Density * nav.AirRelativeVelocity.Dot(nav.AirRelativeVelocity)
	sinTheta0 := math.Sin(thetaMax)
	thetaNodes := make([]float64, nodes+1)
	minThrottle := b.minimumPhysicalThrustFraction()
	for k := range rho1 {
		group := plannedLandingGroup(engines, schedule, scheduleAt, float64(k)*step)
		alt := nav.Altitude
		if altitudes != nil && k < len(altitudes) {
			alt = altitudes[k]
		}
		atm := physics.Atmosphere(alt)
		per := vehicle.ThrustAtAltitude(stage, atm.Pressure)
		rho2[k] = per * float64(group)
		rho1[k] = rho2[k] * minThrottle
		nodeAeroTilt := thetaMax
		if k > 0 && refVel != nil && k < len(refVel) && thetaMax < gfoldMaxTilt && q0 > 1.0 && engines > 0 {
			qk := 0.5 * atm.Density * refVel[k].Dot(refVel[k])
			groupRatio := float64(group) / float64(engines)
			if qk <= 1.0 {
				nodeAeroTilt = gfoldMaxTilt
			} else if scaledSin := sinTheta0 * groupRatio * (q0 / qk); scaledSin >= math.Sin(gfoldMaxTilt) {
				nodeAeroTilt = gfoldMaxTilt
			} else if scaledSin > 0 {
				nodeAeroTilt = math.Max(thetaMax, math.Asin(physics.Clamp(scaledSin, 0, 1)))
			}
		}
		thetaNodes[k] = math.Min(nodeAeroTilt, landingUprightTiltLimit(b.landingStoppingHeight(alt)))
	}

	// Удельный импульс — паспортная характеристика двигателя, не измерение
	// (см. NavState.ISP). Берётся на текущей высоте, между уровнем моря и
	// вакуумом, тем же интерполированием, что и тяга.
	isp := stage.VacuumISP
	if p0 := physics.Atmosphere(0).Pressure; p0 > 0 {
		ratio := physics.Clamp(physics.Atmosphere(nav.Altitude).Pressure/p0, 0, 1)
		isp = stage.VacuumISP - (stage.VacuumISP-stage.SeaLevelISP)*ratio
	}

	// Use the mass of the state being planned. The previous lower bound added
	// 15% of the original return budget (97.5 t) to structural dry mass even
	// when less propellant remained, making the terminal problem infeasible by
	// construction. Fuel contingency is checked by the outer landing plan.
	wet := nav.Mass
	if wet <= 0 {
		wet = b.dryMass() + b.sensedFuelMass
	}

	apexDepth := gfoldGlideApex
	if b.gfoldUsesCaptureGate() {
		apexDepth += 0.5 * captureBrakingHeight
	}

	return gfold.Vehicle{
		WetMass:        wet,
		DryMass:        b.dryMass(),
		Alpha:          1 / (isp * physics.G0),
		Rho1:           rho1,
		Rho2:           rho2,
		ThetaMax:       thetaMax,
		ThetaMaxNodes:  thetaNodes,
		PointAxis:      physics.Vec3{Z: 1},
		GlideSlope:     gfoldGlideSlope,
		GlideSkipNodes: 2,
		GlideApexDepth: apexDepth,
	}
}

// gfoldBias считает известное поузловое ускорение, не зависящее от
// управления: аэродинамическое сопротивление, силы Кориолиса и
// центробежную, поправку на изменение силы тяжести с высотой.
//
// Опорная траектория (pos/vel/mass) — либо предыдущее решение, либо
// баллистический прогноз, если решения ещё нет. В этом и состоит приём:
// величины, которые в честной постановке зависели бы от переменных задачи
// (сопротивление — квадратично по скорости, Кориолис — линейно), берутся
// по УЖЕ известной близкой траектории и входят в задачу как константы.
// Ошибка такого замораживания второго порядка малости и снимается
// повторным решением (итерация Пикара): поправки составляют единицы
// процентов от командного ускорения, и одного уточнения достаточно.
//
// Ветер сюда не входит намеренно: бортовая система не измеряет ветер и не
// может его знать (см. заголовок booster_sensing.go). Сопротивление
// считается по скорости относительно поверхности — то есть наведение
// систематически ошибается на ветровую составляющую, ровно как ошибался бы
// настоящий борт, и эта ошибка гасится обратной связью, а не отсутствует
// по построению.
func (b *Booster) gfoldBias(f landingFrame, gravity physics.Vec3,
	pos, vel []physics.Vec3, mass []float64) []physics.Vec3 {

	omega := f.rotationVector()
	side := b.aeroSideArea()
	padAlt := b.gfoldAimPoint().Altitude

	// Опорные значения в самой точке посадки: они уже учтены постоянным
	// членом gravity, и в поузловую поправку должна входить только разница.
	gOrigin := physics.GravityAcceleration(f.origin)
	cfOrigin := centrifugalAccel(f.origin)

	out := make([]physics.Vec3, len(pos))
	for k := range pos {
		r := pos[k]

		// Высота узла над поверхностью с поправкой на кривизну: при
		// удалении в десятки километров плоская модель завышала бы её на
		// сотни метров, а плотность воздуха меняется с высотой заметно.
		alt := r.Z + padAlt - (r.X*r.X+r.Y*r.Y)/(2*physics.EarthRadius)
		atm := physics.Atmosphere(alt)

		// Сопротивление.
		var drag physics.Vec3
		if m := mass[k]; m > 0 {
			v := vel[k]
			if speed := v.Norm(); speed > 1 && atm.Density > 0 && atm.SoundSpeed > 0 {
				q := 0.5 * atm.Density * speed * speed

				// Сопротивление — по ТОЙ ЖЕ формуле, что и у физики, и у
				// остальных прогнозов возврата (physics.BodyDragArea), и по
				// ТОЙ ЖЕ ориентации, в которой ступень проходит терминальный
				// участок: двигателями вперёд.
				//
				// Здесь стоял коэффициент обтекаемого тела носом вперёд
				// (DragCoefficient, около 0.35) по одному миделю. Ступень
				// же идёт тупым торцом, и её коэффициент на сверхзвуке около
				// 1.8 — впятеро больше. Ровно это расхождение однажды уже
				// нашли и починили в наведении посадочного импульса (см.
				// комментарий к physics.BodyDragArea), но в поузловую
				// поправку выпуклой задачи та правка не дошла: терминальная
				// задача планировала торможение по аэродинамике, которой у
				// этой ступени нет, и недобирала его впятеро.
				//
				// Угол атаки здесь 180° не по допущению, а по построению
				// задачи: тормозить, не выставив тягу против скорости,
				// нельзя, и весь терминальный участок корпус стоит
				// ретроградом. На этом угле поперечный член обращается в
				// ноль, и модель площади сводится к осевому коэффициенту по
				// миделю — то есть выбор формулы тут ни на что, кроме
				// величины Cd, не влияет.
				mach := speed / atm.SoundSpeed
				area := physics.BodyDragArea(mach, 180, b.aeroFrontalArea(mach), side)
				drag = v.Scale(-q * area / (m * speed))
			}
		}

		// Кориолис и центробежная — в осях посадочной системы.
		coriolis := omega.Cross(vel[k]).Scale(-2)

		ecef := f.origin.Add(f.east.Scale(r.X)).Add(f.north.Scale(r.Y)).Add(f.up.Scale(r.Z))
		dGrav := physics.GravityAcceleration(ecef).Sub(gOrigin)
		dCentri := centrifugalAccel(ecef).Sub(cfOrigin)
		extra := dGrav.Add(dCentri)
		local := physics.Vec3{
			X: extra.Dot(f.east),
			Y: extra.Dot(f.north),
			Z: extra.Dot(f.up),
		}

		out[k] = drag.Add(coriolis).Add(local)
	}
	_ = gravity
	return out
}

// centrifugalAccel — центробежное ускорение в точке ECEF, ось вращения Z.
// Не «поправка», а физическая сила инерции: посадочная система связана с
// вращающейся Землёй, и без этого члена уравнение движения в ней было бы
// просто неверным.
func centrifugalAccel(ecef physics.Vec3) physics.Vec3 {
	w := physics.EarthAngularVelocity
	return physics.Vec3{X: ecef.X * w * w, Y: ecef.Y * w * w}
}

// gfoldGravity возвращает постоянный член ускорения в посадочной системе:
// притяжение плюс центробежная сила в самой точке посадки.
func (f landingFrame) gfoldGravity() physics.Vec3 {
	a := physics.GravityAcceleration(f.origin).Add(centrifugalAccel(f.origin))
	return physics.Vec3{X: a.Dot(f.east), Y: a.Dot(f.north), Z: a.Dot(f.up)}
}

// brakingReference строит грубую опорную траекторию для ПЕРВОГО решения,
// когда предыдущего ещё нет: торможение на предельной тяге текущей группы
// камер до остановки снижения.
//
// Свободное падение в этой роли не годится, и это не мелочь. Опорная
// траектория нужна не только для замораживания сопротивления, но и для
// расписания гашения камер (gfoldThrustSchedule), а расписание решает,
// когда снижение станет достаточно малым, чтобы хватило меньшей группы.
// По свободному падению снижение НИКОГДА не становится малым — оно только
// растёт, — и расписание остаётся на тринадцати камерах до конца
// траектории. А тринадцать камер на минимальном газе дают вдвое больше
// веса, то есть аппарат, который не умеет снижаться: задача неразрешима
// почти при любом времени полёта. Измерено: решатель переставал сходиться
// на пятой секунде импульса и не сходился больше ни разу.
//
// Торможение на полной тяге — грубая, но качественно ВЕРНАЯ опора: она
// проходит те же этапы, что и настоящий импульс (быстрое снижение,
// торможение, малая скорость у земли), поэтому расписание получается
// осмысленным. Уточняется она первым же решением (см. gfoldSolve).
func brakingReference(st gfold.State, gravity physics.Vec3, mass, alpha, thrust float64,
	engines int, schedule []int, scheduleAt []float64, nodes int, step float64) (pos, vel []physics.Vec3, m []float64) {

	pos = make([]physics.Vec3, nodes+1)
	vel = make([]physics.Vec3, nodes+1)
	m = make([]float64, nodes+1)

	p, v, mm := st.Position, st.Velocity, mass
	for k := 0; k <= nodes; k++ {
		pos[k], vel[k], m[k] = p, v, mm
		commandThrust := thrust
		if engines > 0 {
			group := plannedLandingGroup(engines, schedule, scheduleAt, float64(k)*step)
			commandThrust *= float64(group) / float64(engines)
		}

		// Тяга направлена против скорости — так и тормозят.
		acc := gravity
		if speed := v.Norm(); speed > 1 && mm > 0 {
			acc = acc.Add(v.Scale(-commandThrust / (mm * speed)))
		}
		p = p.Add(v.Scale(step)).Add(acc.Scale(step * step / 2))
		v = v.Add(acc.Scale(step))
		mm -= alpha * commandThrust * step

		// Ниже поверхности и ниже сухой массы опора смысла не имеет:
		// дальше она просто держится на месте, чтобы расписание видело
		// «медленно и низко», а не улетающие в минус числа.
		if p.Z < 0 {
			p.Z = 0
			v = physics.Vec3{}
		}
		if mm < 1 {
			mm = 1
		}
	}
	return pos, vel, m
}

// resampleReference пересаживает предыдущую траекторию на новую сетку —
// линейным восполнением, тем же, на котором она решалась.
func resampleReference(prev *gfold.Trajectory, since float64, nodes int, step float64) (pos, vel []physics.Vec3, m []float64) {
	pos = make([]physics.Vec3, nodes+1)
	vel = make([]physics.Vec3, nodes+1)
	m = make([]float64, nodes+1)
	for k := 0; k <= nodes; k++ {
		t := since + float64(k)*step
		_, p, v := prev.Command(t)
		pos[k], vel[k], m[k] = p, v, prev.MassAt(t)
	}
	return pos, vel, m
}

// gfoldSolve решает задачу наведения от текущего (по показаниям) состояния.
//
// timeToGo — оценка остатка времени полёта, задающая шаг сетки и центр
// перебора по числу узлов. Перебор ведётся вокруг неё, а не по всему
// допустимому диапазону: время полёта меняется от такта к такту медленно и
// непрерывно, и полный поиск нужен только при первом решении.
func (b *Booster) gfoldSolve(nav orbit.NavState, engines int, indices []int,
	timeToGo float64, wide bool) *gfold.Trajectory {

	frame := b.newLandingFrame()
	st := b.gfoldState(nav, frame)
	gravity := frame.gfoldGravity()

	step := gfoldStep(timeToGo)
	center := int(math.Round(timeToGo / step))
	if center < 4 {
		center = 4
	}

	lo, hi := center-2, center+2
	opts := gfold.PlanOptions{Coarse: 3, Refine: 2}
	wideOpts := gfold.PlanOptions{MinNodes: 4, MaxNodes: 3 * gfoldNodes, Coarse: 8, Refine: 5}
	slewMinNodes := 4
	if b.landingPoweredPhase() {
		targetVel := b.gfoldTargetVelocity(nav, frame)
		zGate := math.Max(st.Position.Z, 0)
		const aSmoothLat = 3.2
		tMinLat := math.Max(
			pontryaginMinTime1D(st.Position.X, st.Velocity.X-targetVel.X, aSmoothLat),
			pontryaginMinTime1D(st.Position.Y, st.Velocity.Y-targetVel.Y, aSmoothLat),
		)
		minSlewToF := math.Min(15.5, math.Max(tMinLat, zGate/116.0))
		slewMinNodes = max(4, min(wideOpts.MaxNodes-2, int(math.Ceil(minSlewToF/step))))
	}
	briskPoweredSearch := false
	retryWide := !wide && b.landingPoweredPhase()
	if wide {
		// Первое решение (или проверка достижимости на пассивном участке):
		// опорного времени полёта ещё нет, и перебирать приходится широко.
		if b.landingPoweredPhase() && slewMinNodes > 4 {
			opts = gfold.PlanOptions{MinNodes: slewMinNodes, MaxNodes: wideOpts.MaxNodes, Coarse: 8, Refine: 5}
			lo, hi = opts.MinNodes, opts.MaxNodes
			briskPoweredSearch = true
		} else {
			opts = wideOpts
			lo, hi = opts.MinNodes, opts.MaxNodes
		}
	} else if b.landingPoweredPhase() && lo < slewMinNodes {
		lo = slewMinNodes
		if hi < lo+2 {
			hi = lo + 2
		}
	}
	if lo < 4 {
		lo = 4
	}
	opts.MinNodes, opts.MaxNodes = lo, hi
	refNodes := hi
	if retryWide || briskPoweredSearch {
		// All tested horizons need thrust bounds and aerodynamic bias for
		// every node. Short arrays silently invalidated longer trials.
		refNodes = max(hi, wideOpts.MaxNodes)
	}

	mass := nav.Mass
	if mass <= 0 {
		mass = b.dryMass() + b.sensedFuelMass
	}
	predictedGroups := b.predictLanding(nav, nav.Altitude, 180, 0)

	// Only a live previous trajectory is useful for freezing drag and inertial
	// terms. Beyond its end Command holds the terminal node fixed, which is no
	// longer a reference for a moving booster. The engine schedule is always
	// obtained from the independent physical predictor above.
	var refPos, refVel []physics.Vec3
	var refMass []float64
	prev := b.gfold.traj
	alive := prev != nil && prev.Status == gfold.StatusOptimal &&
		b.elapsed-b.gfold.solvedAt <= prev.TimeOfFlight()
	if alive {
		refPos, refVel, refMass = resampleReference(prev, b.elapsed-b.gfold.solvedAt, refNodes, step)
	} else {
		per := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
		isp := b.Config.FirstStage.VacuumISP
		refPos, refVel, refMass = brakingReference(st, gravity, mass,
			1/(isp*physics.G0), per*float64(engines), engines,
			predictedGroups.Schedule, predictedGroups.ScheduleAt, refNodes, step)
	}
	// The independent landing predictor fixes the future group schedule
	// before optimisation; its forecast never reads the convex solution.

	setup := gfold.Setup{
		Vehicle: b.gfoldVehicle(nav, engines, refNodes,
			altitudesOf(refPos, b.gfoldAimPoint().Altitude), refVel, indices,
			predictedGroups.Schedule, predictedGroups.ScheduleAt, step),
		State:          st,
		Gravity:        gravity,
		Bias:           b.gfoldBias(frame, gravity, refPos, refVel, refMass),
		TargetVelocity: b.gfoldTargetVelocity(nav, frame),
		Step:           step,
	}

	// Постановка: пока площадка достижима — точное попадание с минимумом
	// топлива (это и есть G-FOLD в своём прямом назначении: дальний увод к
	// заданной точке за минимальный расход). Как только достижимость
	// теряется — мягкая посадка со свободной точкой касания.
	//
	// Промежуточная постановка «минимум промаха» в замкнутом контуре не
	// используется намеренно: разбор — у gfold.Objective.
	acceptTol := b.gfoldAcceptanceTolerance()
	canWiden := !wide || briskPoweredSearch
	wideOpts.MaxNodes = min(wideOpts.MaxNodes, refNodes)
	slewWideOpts := wideOpts
	if slewMinNodes > slewWideOpts.MinNodes && slewMinNodes < slewWideOpts.MaxNodes {
		slewWideOpts.MinNodes = slewMinNodes
	}

	// Сначала всегда ищем ТОЧНОЕ попадание в цель (ObjectiveReachTarget): сначала
	// в окне с ограничением на физически отрабатываемый темп разворота корпуса
	// (slewWideOpts), и лишь при полной неразрешимости — во всём конусе wideOpts.
	setup.Objective = gfold.ObjectiveReachTarget
	traj := gfold.Plan(setup, opts)
	if canWiden && (traj.Status != gfold.StatusOptimal || traj.Miss > acceptTol) {
		if wider := gfold.Plan(setup, slewWideOpts); wider.Status == gfold.StatusOptimal &&
			(traj.Status != gfold.StatusOptimal || wider.Miss < traj.Miss) {
			traj = wider
		}
	}
	if canWiden && (traj.Status != gfold.StatusOptimal || traj.Miss > acceptTol) &&
		slewWideOpts.MinNodes > wideOpts.MinNodes {
		if wider := gfold.Plan(setup, wideOpts); wider.Status == gfold.StatusOptimal &&
			(traj.Status != gfold.StatusOptimal || wider.Miss < traj.Miss) {
			traj = wider
		}
	}
	if traj.Status != gfold.StatusOptimal || traj.Miss > acceptTol {
		setup.Objective = gfold.ObjectiveMinimumMiss
		cand := gfold.Plan(setup, opts)
		if canWiden && (cand.Status != gfold.StatusOptimal || cand.Miss > acceptTol) {
			if wider := gfold.Plan(setup, wideOpts); wider.Status == gfold.StatusOptimal &&
				(cand.Status != gfold.StatusOptimal || wider.Miss < cand.Miss) {
				cand = wider
			}
		}
		if cand.Status == gfold.StatusOptimal && (traj.Status != gfold.StatusOptimal || cand.Miss < traj.Miss) {
			traj = cand
		}
	}
	if traj.Status != gfold.StatusOptimal {
		setup.Objective = gfold.ObjectiveSoftLanding
		traj = gfold.Plan(setup, opts)
		if traj.Status != gfold.StatusOptimal && canWiden {
			if wider := gfold.Plan(setup, wideOpts); wider.Status == gfold.StatusOptimal {
				traj = wider
			}
		}
	}
	if traj.Status != gfold.StatusOptimal {
		return &traj
	}

	// Уточнение: сопротивление и силы инерции пересчитываются по найденной
	// траектории и задача решается ещё раз — уже на выбранном числе узлов,
	// без повторного перебора по времени полёта.
	refined := setup
	refined.Nodes = traj.Nodes
	refined.Objective = setup.Objective
	refined.Bias = b.gfoldBias(frame, gravity, traj.Position, traj.Velocity, traj.Mass)
	refined.Vehicle = b.gfoldVehicle(nav, engines, traj.Nodes,
		altitudesOf(traj.Position, b.gfoldAimPoint().Altitude), traj.Velocity, indices,
		predictedGroups.Schedule, predictedGroups.ScheduleAt, step)
	if second := gfold.Solve(refined); second.Status == gfold.StatusOptimal {
		return &second
	}
	return &traj
}

// altitudesOf возвращает высоты узлов опорной траектории над поверхностью
// с поправкой на кривизну — по ним берётся тяга камеры (она зависит от
// внешнего давления).
func altitudesOf(pos []physics.Vec3, padAltitude float64) []float64 {
	out := make([]float64, len(pos))
	for k, r := range pos {
		out[k] = r.Z + padAltitude - (r.X*r.X+r.Y*r.Y)/(2*physics.EarthRadius)
	}
	return out
}

// runningEngineIndices — индексы работающих камер (для оценки
// располагаемого управляющего момента).
func (b *Booster) runningEngineIndices() []int {
	idx := make([]int, 0, len(b.propulsion.Engines))
	for i, e := range b.propulsion.Engines {
		if e.Running {
			idx = append(idx, i)
		}
	}
	return idx
}

// gfoldUpdate ведёт контур наведения посадочного импульса на текущем такте:
// решает задачу заново, когда для этого есть повод, и возвращает требуемое
// УСКОРЕНИЕ от тяги в осях посадочной системы.
//
// Между пересчётами команда берётся с уже найденной траектории тем же
// линейным восполнением, на котором она решалась, плюс обратная связь по
// расхождению с ней (см. gfoldTrack). Разделение здесь принципиальное:
// G-FOLD — не регулятор, а генератор опорной траектории. Пытаться
// использовать его как регулятор (пересчитывать каждый такт и брать нулевой
// узел как команду) значило бы платить полную стоимость решения сто раз в
// секунду и при этом остаться без демпфирования по ошибке слежения.
func (b *Booster) gfoldUpdate(nav orbit.NavState, dt float64) (physics.Vec3, bool) {
	if !b.gfoldApplicable(nav) {
		b.gfold.traj = nil
		b.gfold.lastFailureReason = "not_applicable"
		return physics.Vec3{}, false
	}
	g := &b.gfold
	frame := b.newLandingFrame()
	st := b.gfoldState(nav, frame)
	engines := b.propulsion.Commissioned
	if engines <= 0 {
		engines = boosterLandingHigh
	}

	since := b.elapsed - g.solvedAt
	sinceAttempt := b.elapsed - g.attemptedAt
	timeToGo := 0.0
	if g.traj != nil && g.traj.Status == gfold.StatusOptimal {
		timeToGo = g.traj.TimeOfFlight() - since
	}

	// Поводы пересчитать: решения ещё нет; истёк период; сменилась группа
	// камер (обе границы тяги изменились скачком, и прежняя траектория
	// может стать не просто неоптимальной, а недопустимой).
	validPlan := g.traj != nil && g.traj.Status == gfold.StatusOptimal
	need := g.group != engines
	if g.consecutiveFailures > 0 {
		need = need || sinceAttempt >= gfoldRetryInterval(g.consecutiveFailures)
	} else if validPlan {
		need = need || since >= gfoldResolveInterval
	} else {
		need = need || sinceAttempt >= gfoldRetryInterval(g.consecutiveFailures)
	}

	// Ниже этого остатка времени пересчитывать нечего (см. gfoldMinTimeToGo):
	// добивается посадка по последней траектории с обратной связью.
	minReplanTgo := gfoldMinTimeToGo
	if b.gfoldUsesCaptureGate() {
		minReplanTgo = 1.5
	}
	if g.traj != nil && g.traj.Status == gfold.StatusOptimal && timeToGo < minReplanTgo {
		need = false
	}

	if need {
		prevGateOffset := b.currentGateAlongOffset()
		if b.gfoldUsesCaptureGate() {
			if g.gateAlongOffset <= 0 {
				g.gateAlongOffset = captureHandoverAlongOffset
			}
			upright := nav.Position.Add(nav.Frame.Up.Scale(b.tower.LugHeight))
			along, _, _ := b.tower.decompose(upright, b.elapsed)
			targetAlong, _ := b.tower.trackedTarget(b.towerArmAcross)
			relAlong := along - targetAlong
			hCatch := b.catchAltitude(nav.Altitude)
			if hCatch > captureBrakingHeight && hCatch < 260.0 && relAlong > 0 {
				rayOffset := physics.Clamp(relAlong*(captureBrakingHeight/hCatch), 8.2, captureHandoverAlongOffset)
				if rayOffset < g.gateAlongOffset {
					g.gateAlongOffset = rayOffset
				}
			}
		}
		hint := timeToGo
		wide := false
		if hint < minReplanTgo {
			// Опорного времени полёта нет (первое решение) — перебираем широко,
			// чтобы планировщик видел весь допустимый конус времени полёта.
			if b.landingPoweredPhase() && st.Position.Z > 0 {
				vAvg := 0.5 * (math.Max(-st.Velocity.Z, 20.0) + captureHandoverDescentSpeed)
				hint = physics.Clamp(st.Position.Z/vAvg+6.5, 14.0, 24.0)
			} else {
				hint = float64(gfoldNodes) * gfoldStep(30)
			}
			wide = true
		}
		traj := b.gfoldSolve(nav, engines, b.runningEngineIndices(), hint, wide)
		g.attemptedAt = b.elapsed
		g.group = engines
		g.solves++
		g.status = traj.Status
		if traj.Status == gfold.StatusOptimal && traj.Miss <= b.gfoldAcceptanceTolerance() {
			g.traj = traj
			g.solvedAt = b.elapsed
			g.group = engines
			g.miss = traj.Miss
			g.slack = traj.Slack
			g.timeOfFlig = traj.TimeOfFlight()
			g.nodes = traj.Nodes
			g.step = traj.Step
			g.fuelPlan = traj.FuelUsed
			since = 0
			g.consecutiveFailures = 0
			g.lastFailureReason = ""
			frame = b.newLandingFrame()
			st = b.gfoldState(nav, frame)
		} else {
			g.gateAlongOffset = prevGateOffset
			switch traj.Status {
			case gfold.StatusInfeasible:
				g.infeasible++
				g.lastFailureReason = "infeasible"
			case gfold.StatusFailed:
				g.solverFailed++
				g.lastFailureReason = "solver_failed"
			default:
				g.missRejected++
				g.lastFailureReason = "terminal_miss"
			}
			// Не сбрасываем уже действующую оптимальную траекторию при единичном
			// сбое пересчёта, пока аппарат остаётся внутри трубки слежения и
			// время плана не истекло (стандартная архитектура G-FOLD SpaceX):
			// иначе один шумный такт решателя на высоте 2–3 км срывает ступень
			// в резервный закон без физической причины.
			if g.traj == nil || since >= g.traj.TimeOfFlight() || g.consecutiveFailures >= 2 || g.trackPos > 18.0 || g.trackVel > 8.0 {
				g.traj = nil
			}
			g.failures++
			g.consecutiveFailures++
		}
	}

	// План, переживший собственное расчётное время полёта, больше ничего
	// не описывает: опорная точка в нём стоит на месте (Trajectory.Command
	// за концом отдаёт последний узел), а аппарат продолжает двигаться —
	// ошибка слежения растёт линейно, обратная связь по ней требует
	// всё большего ускорения, и наведение начинает бороться с собственным
	// устаревшим планом. Измерено: ошибка доходила до четырёх километров,
	// а команда разворачивала тягу ВНИЗ. Такой план объявляется
	// недействительным, и управление уходит на резервный закон
	// (см. landingDesiredThrust).
	if g.traj == nil || g.traj.Status != gfold.StatusOptimal || since > g.traj.TimeOfFlight() {
		return physics.Vec3{}, false
	}
	return b.gfoldTrack(frame, g.traj, st, since), true
}

// gfoldTrack — закон слежения за опорной траекторией.
//
//	u = u_опорн + Kp·(r_опорн − r) + Kd·(v_опорн − v) + Ka·(u_лат,опорн − u_лат,факт)
//
// Боковой канал включает внутреннее демпфирование фактического наклона корпуса
// по критерию Рауса–Гурвица для системы третьего порядка с инерционным звеном
// ориентации τ_att ≈ 2ζ/ω_n: без обратной связи по фактическому боковому
// ускорению фазовое запаздывание разворота 72-метровой ступени возбуждает
// перелёт S-кривой на последних сотнях метров перед воротами захвата.
func (b *Booster) gfoldTrack(_ landingFrame, traj *gfold.Trajectory, st gfold.State, since float64) physics.Vec3 {
	accel, refPos, refVel := traj.Command(since)
	remToF := math.Max(traj.TimeOfFlight()-since, 0)
	lead := math.Min(0.65, 0.22*math.Max(remToF-1.2, 0))
	futureAccel, _, _ := traj.Command(since + lead)
	accel.X, accel.Y = futureAccel.X, futureAccel.Y

	timeToGo := traj.TimeOfFlight() - since
	if timeToGo < gfoldMinTimeToGo {
		timeToGo = gfoldMinTimeToGo
	}

	omegaMax := 0.25
	if bw := b.attitude.Config.Bandwidth; bw > 0 {
		omegaMax = math.Min(bw/2, 0.45)
	}
	omega := math.Min(4/timeToGo, omegaMax)

	posErr := refPos.Sub(st.Position)
	velErr := refVel.Sub(st.Velocity)

	b.gfold.trackPos = posErr.Norm()
	b.gfold.trackVel = velErr.Norm()

	cmd := accel.
		Add(posErr.Scale(omega * omega)).
		Add(velErr.Scale(2 * omega))

	// Направление команды не выпускается за тот же конус, в котором
	// решалась сама задача. Без этого ограничения обратная связь по
	// большой ошибке способна развернуть требуемую тягу куда угодно, вплоть
	// до направления ВНИЗ (наблюдалось: наклон до 150° от вертикали —
	// аппарат разгонялся к воде вместо торможения). Ограничение по модулю
	// такого не ловит: команда остаётся в границах тяги, будучи направлена
	// в противоположную сторону.
	//
	// Урезается именно направление, модуль сохраняется: не хватает не
	// тяги, а разрешённого наклона.
	refAltitude := b.gfoldAimPoint().Altitude + refPos.Z
	return clampTilt(cmd, math.Min(b.gfold.tilt, landingUprightTiltLimit(b.landingStoppingHeight(refAltitude))))
}

// clampTilt возвращает вектор, отклонённый от вертикали не более чем на
// limit, с тем же модулем.
func clampTilt(v physics.Vec3, limit float64) physics.Vec3 {
	n := v.Norm()
	if n < 1e-9 || limit <= 0 {
		return physics.Vec3{Z: n}
	}
	dir := v.Scale(1 / n)
	cosA := physics.Clamp(dir.Z, -1, 1)
	if cosA >= math.Cos(limit) {
		return v
	}
	// Горизонтальная часть направления задаёт плоскость поворота; в ней
	// вектор кладётся ровно на образующую конуса.
	horiz := physics.Vec3{X: dir.X, Y: dir.Y}
	if horiz.Norm() < 1e-12 {
		return physics.Vec3{Z: n}
	}
	horiz = horiz.Unit()
	return physics.Vec3{Z: math.Cos(limit)}.
		Add(horiz.Scale(math.Sin(limit))).
		Scale(n)
}

// gfoldDesiredThrust возвращает требуемый вектор тяги (Н) в ОСЯХ ECI —
// то, что дальше по такту отрабатывают ограничение по управляющему моменту,
// выбор группы камер и дроссель.
//
// Модуль загоняется в физические границы текущей группы: команду ниже
// нижнего предела дросселирования двигательная установка всё равно поднимет
// до него сама (propulsion.Engine), и наведение, не учитывающее этого,
// планировало бы траекторию, по которой аппарат заведомо не полетит.
func (b *Booster) gfoldDesiredThrust(nav orbit.NavState, dt float64) (physics.Vec3, bool) {
	accel, ok := b.gfoldUpdate(nav, dt)
	if !ok {
		return physics.Vec3{}, false
	}

	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 {
		return physics.Vec3{}, false
	}

	thrust := accel.Scale(mass)
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	engines := float64(b.propulsion.Commissioned)
	if perEngine > 0 && engines > 0 {
		minThrottle := b.minimumPhysicalThrustFraction()
		hi := perEngine * engines
		terminalEngines := math.Min(engines, float64(max(b.terminalLandingEngineCount(), 1)))
		lo := perEngine * terminalEngines * minThrottle
		if n := thrust.Norm(); n > 1e-9 {
			thrust = thrust.Scale(physics.Clamp(n, lo, hi) / n)
		} else {
			thrust = nav.Frame.Up.Scale(lo)
			return thrust, true
		}
	}

	frame := b.newLandingFrame()
	return frame.toECI(thrust, b.elapsed), true
}

// updateLandingGuidance пересчитывает команду наведения посадочного
// импульса. Вызывается РОВНО ОДИН РАЗ за такт — из updatePhase, до выбора
// группы камер (см. поле gfoldGuidance.command).
func (b *Booster) updateLandingGuidance(nav orbit.NavState, dt float64) {
	if b.captureApproachActive() {
		b.gfold.valid = false
		return
	}
	vec, ok := b.gfoldDesiredThrust(nav, dt)
	b.gfold.command, b.gfold.valid = vec, ok
}

// gfoldCommandUsable is deliberately stricter than "the last solve was
// optimal": a plan for the old engine group, an expired plan, or a command
// with invalid components must never reach the actuators.
func (b *Booster) gfoldCommandUsable() bool {
	if b.captureApproachActive() {
		return false
	}
	if !b.landingPoweredPhase() || !b.gfold.valid ||
		b.gfold.group != b.propulsion.Commissioned || !b.gfoldPlanUsable() {
		return false
	}
	v := b.gfold.command
	return !math.IsNaN(v.X) && !math.IsNaN(v.Y) && !math.IsNaN(v.Z) &&
		!math.IsInf(v.X, 0) && !math.IsInf(v.Y, 0) && !math.IsInf(v.Z, 0) &&
		v.Norm() > 0
}

func (b *Booster) gfoldFallbackReason() string {
	switch {
	case b.phase == BoosterCatchMissed:
		return "catch_missed"
	case b.gfold.solves == 0:
		return "no_solution_yet"
	case b.gfold.group != b.propulsion.Commissioned:
		return "engine_group_changed"
	case b.gfold.lastFailureReason != "":
		return b.gfold.lastFailureReason
	case b.gfold.traj == nil:
		return "no_valid_plan"
	case !b.gfold.valid:
		return "expired_plan"
	default:
		return "invalid_command"
	}
}

func (b *Booster) gfoldCommandDelta() float64 {
	if b.landingGuidanceSource != "gfold" || !b.landingActuatorReady {
		return math.NaN()
	}
	return b.landingActuatorCommand.Sub(b.gfold.command).Norm()
}

// prepareLandingActuatorCommand runs after engine-group selection. The exact
// same constrained request is then used by the attitude and throttle loops.
func (b *Booster) prepareLandingActuatorCommand(nav orbit.NavState) {
	source, reason := "fallback", b.gfoldFallbackReason()
	if b.captureApproachActive() {
		source, reason = "capture", ""
	} else if b.gfoldActiveFor(nav) {
		source, reason = "gfold", ""
	}
	vec, saturated, marginLimited, margin := b.landingAuthorityConstrainedThrust(nav)
	b.landingActuatorCommand = vec
	b.landingActuatorSaturated = saturated
	b.landingActuatorMarginLimited = marginLimited
	b.landingActuatorMargin = margin
	b.landingActuatorReady = true
	if source == "gfold" {
		b.gfold.executed = true
		b.lateralPosErr = b.landingHorizontalPositionError(nav)
		b.lateralVelErr = landingHorizontalVelocity(nav)
		if mass := b.dryMass() + b.sensedFuelMass; mass > 0 {
			up := nav.Frame.Up
			latForce := vec.Sub(up.Scale(vec.Dot(up)))
			b.lateralAccelRaw = latForce.Scale(1 / mass)
			_, maxThrustAccel, vertAccel := b.landingThrustEnvelope(nav)
			b.lateralAccelAvailable = math.Sqrt(math.Max(maxThrustAccel*maxThrustAccel-vertAccel*vertAccel, 0))
		}
	}
	if source != b.landingGuidanceSource || reason != b.landingFallbackReason {
		log.Printf("🪂 Посадочное наведение T+%.1f с: источник=%s причина=%s группа=%d",
			b.elapsed, source, reason, b.propulsion.Commissioned)
	}
	b.landingGuidanceSource, b.landingFallbackReason = source, reason
}

// gfoldReachable — необходимое (но не достаточное) условие того, что
// площадка вообще достижима: существует ли время t, за которое аппарат,
// разгоняясь В ЛЮБУЮ сторону предельной тягой, успевает свести расхождение
// с целью к нулю.
//
//	‖r_цель − r₀ − v₀·t − ½·g·t²‖ ≤ ½·(ρ₂/m)·t²
//
// Это ослабление настоящей задачи: отброшены нижняя граница тяги, расход
// массы, сопротивление, ограничение на угол тяги и посадочный конус —
// то есть множество достижимых точек здесь заведомо ШИРЕ настоящего. Если
// условие не выполняется, решения нет наверняка, и запускать решатель
// незачем. Проверка стоит микросекунды против десятков миллисекунд на
// решение, а на пассивном участке она отсекает большую часть проверок.
func gfoldReachable(st gfold.State, gravity physics.Vec3, aMax, tMin, tMax float64) bool {
	if aMax <= 0 || tMax <= tMin {
		return false
	}
	const samples = 24
	for i := 0; i <= samples; i++ {
		t := tMin + (tMax-tMin)*float64(i)/samples
		if t <= 0 {
			continue
		}
		drift := st.Position.Add(st.Velocity.Scale(t)).Add(gravity.Scale(t * t / 2))
		if drift.Norm() <= 0.5*aMax*t*t {
			return true
		}
	}
	return false
}

// gfoldIgnitionReady решает, пора ли зажигать посадочный импульс.
//
// Критерий — не высота и не таймер, а ОБЛАСТЬ РАЗРЕШИМОСТИ самой задачи
// наведения, и он двусторонний.
//
// Снизу всё привычно: высоты должно хватить, чтобы погасить снижение на
// полной тяге группы, иначе тормозить уже поздно.
//
// Сверху — то, чего у прежнего критерия не было вовсе. Тринадцать камер
// даже на нижнем пределе дросселирования дают около 18 м/с², вдвое больше
// веса: ступень с зажжённой посадочной группой не умеет снижаться, она
// умеет только тормозить. Значит, зажечь СЛИШКОМ РАНО — такая же ошибка,
// как зажечь слишком поздно: аппарат погасит снижение высоко над водой,
// после чего начнёт набирать высоту, и никакая последующая работа
// наведения этого не исправит — топливо будет потрачено на подъём. Ровно
// это и наблюдалось: ступень «зависала» на десяти километрах и уходила
// вверх, выжигая остаток.
//
//	v²/(2·(ρ₂/m − g))  ≤  h  ≤  v²/(2·(ρ₁/m − g))
//
// Розжиг — по НИЖНЕЙ границе с запасом (landingBurnIgnitionAltitude,
// кинематический тормозной путь на доле landingDecelBudget располагаемого
// замедления), а не по верхней. Розжиг у верхней границы был опробован и
// отклонён: он выглядит привлекательно (чем раньше зажечь, тем больше
// свободы у наведения), но область разрешимости после розжига СЖИМАЕТСЯ —
// на минимальном газе тринадцати камер ступень тормозит, скорость падает,
// а вместе с ней и верхняя граница v²/(2·(ρ₁/m − g)), причём быстрее, чем
// убывает высота. Аппарат выпадает из области сверху через десяток секунд
// после розжига и остаток пути идёт без плана (измерено: розжиг на 51.7 км
// при границах 12.5…52.1 км, потеря разрешимости на тринадцатой секунде).
//
// Розжиг у нижней границы с запасом лежит внутри области с полуторным
// запасом по обеим сторонам (отношение границ равно отношению предельного
// и минимального замедления, около четырёх) и оставляет наведению именно
// тот участок, для которого группа и предназначена, — торможение.
//
// Границы области при этом считаются и публикуются (gfoldIgnitionBand):
// по ним видно, в каком месте своей области разрешимости идёт импульс.
func (b *Booster) gfoldIgnitionReady(nav orbit.NavState) bool {
	altitude, _ := b.landingIgnitionThreshold(nav)
	return nav.Altitude <= altitude
}

func (b *Booster) landingIgnitionThreshold(nav orbit.NavState) (float64, bool) {
	requestedAlt, feasible := b.landingBurnIgnitionAltitude(nav)
	alt := b.lateralIgnitionAltitude(nav, requestedAlt)
	lateralAlt := alt

	// Отказ поиска не должен превращаться в розжиг где попало.
	//
	// Когда ни одна ступенька лестницы не даёт мягкого касания, поиск
	// возвращает ТЕКУЩУЮ высоту (см. landingBurnIgnitionAltitudePredicted),
	// а «текущая высота» в этой проверке означает «зажигай сейчас» — где бы
	// ступень ни находилась. Признак «зажигать уже поздно» имеет смысл
	// только внутри области разрешимости: выше её верхней границы даже
	// минимальный газ гасит снижение раньше земли, то есть опоздать там
	// физически невозможно, и розжиг там — не торможение, а зависание.
	//
	// Наблюдалось на опытной модели сопротивления пассивного участка (см.
	// коммент к coastAngleOfAttack): посадочный импульс на тридцати
	// километрах, три сотни тонн в никуда, касание на тридцати м/с. Ограничение
	// относится ИМЕННО к отказу поиска: годную высоту выше границы
	// (лестница берёт её с запасом на разворот) урезать нельзя — это
	// отняло бы сотню-другую метров у настоящего торможения.
	// Верхняя граница области разрешимости — это высота, выше которой даже
	// МИНИМАЛЬНЫЙ газ гасит снижение раньше земли. Розжиг там — не
	// торможение, а зависание с запасом высоты, и он запрещён независимо
	// от того, нашла лестница высоту или отказалась.
	//
	// Прежде ограничение относилось только к отказу поиска: годной высоте
	// выше границы верили, поскольку лестница берёт запас на разворот.
	// Замерено, к чему это приводит: розжиг на 2882 м при границе 2286 м,
	// снижение погашено до нуля ещё на 64 м, дальше минимальный газ трёх
	// камер (4.02 МН) против веса (3.08 МН) — и ступень ПОШЛА ВВЕРХ,
	// набрав полсотни метров, пока не потеряла ориентацию. Запас на
	// разворот при этом не понадобился: к розжигу корпус был уже
	// развёрнут (наклон 5.5°) — его доворачивает пассивный участок
	// (landingAlignPending), а не посадочный импульс.
	// Never ignite above the upper edge of the current group's feasible band:
	// even minimum throttle would stop the vehicle before the catch plane.
	// The attitude lead belongs in the pre-ignition Coast guidance and must not
	// turn into extra powered-hover altitude once the body is already aligned.
	lo, hi, bandOK := b.gfoldIgnitionBand(nav)
	clippedByBand := bandOK && hi < alt
	if clippedByBand {
		alt = hi
	}
	b.logIgnitionAltitudeDiagnostic(requestedAlt, lateralAlt, lo, hi, alt, bandOK, clippedByBand)
	return alt, feasible
}

// logIgnitionAltitudeDiagnostic — Stage 4.26, ДИАГНОСТИКА ONLY: отвечает на
// вопрос "почему запрошенный landingIgnitionVerticalRatioTarget=0.80
// (Stage 4.25) на практике даёт ratio~1.1 на розжиге" — requestedAlt
// (чистая вертикаль, без запаса), lateralAlt (после добавки Stage 4.25),
// lo/hi (область разрешимости группы 13, gfoldIgnitionBand),
// clippedIgnitionAlt (то, что реально используется), reasonForHi
// (сработал ли верхний клип и почему). Троттлится, как остальные логи этой
// секции (раз в секунду по модельному времени, а не по такту).
func (b *Booster) logIgnitionAltitudeDiagnostic(requestedAlt, lateralAlt, lo, hi, clippedAlt float64, bandOK, clippedByBand bool) {
	if b.ignitionAltLogLastAt == math.Trunc(b.elapsed) {
		return
	}
	b.ignitionAltLogLastAt = math.Trunc(b.elapsed)

	var reason string
	switch {
	case !bandOK:
		reason = "band недостижима (bandOK=false) — снижения ещё нет или расчёт не сошёлся"
	case clippedByBand:
		reason = "верхний клип band сработал: lateralAlt выше hi"
	default:
		reason = "клипа нет: lateralAlt внутри band"
	}

	log.Printf("🚦 IGNITION ALT T+%.1f с: requestedAlt=%.0f м lateralAlt=%.0f м "+
		"(добавка=%.0f м) bandLo=%.0f м bandHi=%.0f м clippedAlt=%.0f м — %s",
		b.elapsed, requestedAlt, lateralAlt, lateralAlt-requestedAlt, lo, hi, clippedAlt, reason)
}

// landingIgnitionVerticalRatioTarget — Stage 4.25, ДИАГНОСТИЧЕСКИЙ параметр
// первого A/B, не откалиброванный физический закон и не joint-feasibility
// (см. обсуждение FinalDivert): игнорирует реальную боковую ошибку и просто
// требует, чтобы группа 13 на розжиге тратила не больше этой доли своего
// макс. ускорения на вертикаль — оставляя разницу боковому каналу с самого
// начала импульса, а не только после того, как vertAccelReq сам по себе
// упадёт ниже maxThrustAccel через несколько секунд горения.
//
// Числа с живых прогонов (T+312-321, «Посадочный импульс бустера»):
// vertAccelReq/maxThrustAccel держится 1.0-1.25 первые 5-6 секунд, latAccelCmd
// в эти же такты около нуля — не потому что боковому каналу нечего просить
// (xErr уже 275-440 м), а потому что вертикали физически нечем поделиться.
const landingIgnitionVerticalRatioTarget = 0.80

// lateralIgnitionAltitude adds the time required to translate to the tower
// and return upright to the vertical-only suicide-burn altitude. The old gate
// reserved time only for braking descent, so hundreds of metres of lateral
// correction were first presented to guidance a few seconds before capture.
//
// Stage 4.25 fills in what was a no-op stub: extra altitude, so that
// ignition happens with only landingIgnitionVerticalRatioTarget of group 13's
// max acceleration already spoken for by the vertical channel, instead of
// the ~1.0 implied by igniting right at the suicide-burn boundary
// (verticalAltitude). The extra distance is the classic kinematic
// difference between stopping at full authority and stopping at a derated
// one — same landingStoppingDistance used everywhere else in this file, not
// a new formula. This is the diagnostic knob the terminal-guidance
// investigation asked for (Stage 4.25 A/B), not the eventual joint
// vertical+lateral feasibility criterion — it does not look at the actual
// lateral error at all, only at how much headroom group 13 has in principle.
// pontryaginMinTime1D возвращает точное минимальное время приведения двойного
// интегратора x” = u, |u| <= aMax из состояния (x, v) в (0, 0).
func pontryaginMinTime1D(x, v, aMax float64) float64 {
	if aMax <= 1e-6 {
		return 0
	}
	sw := x + v*math.Abs(v)/(2*aMax)
	if sw >= 0 {
		rad := 2*v*v/(aMax*aMax) + 4*x/aMax
		return math.Max(0, v/aMax+math.Sqrt(math.Max(0, rad)))
	}
	rad := 2*v*v/(aMax*aMax) - 4*x/aMax
	return math.Max(0, -v/aMax+math.Sqrt(math.Max(0, rad)))
}

func (b *Booster) lateralIgnitionAltitude(nav orbit.NavState, verticalAltitude float64) float64 {
	descent := -nav.RadialVelocity
	if descent <= 0 {
		return verticalAltitude
	}
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 {
		return verticalAltitude
	}
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	if perEngine <= 0 {
		return verticalAltitude
	}
	g := physics.GravityMagnitudeAtAltitude(nav.Altitude)
	drag := b.dragDecel(nav)
	aMax := perEngine*float64(boosterLandingHigh)/mass - g + drag
	if aMax <= 0 {
		return verticalAltitude
	}

	target := aMax * landingIgnitionVerticalRatioTarget
	if target <= 0 {
		return verticalAltitude
	}

	dFull := landingStoppingDistance(descent, aMax)
	dTarget := landingStoppingDistance(descent, target)
	const spoolLeadTime = 0.8
	alt := verticalAltitude + math.Max(0, dTarget-dFull) + 0.5*descent*spoolLeadTime

	// В нижних слоях атмосферы решаем связанную пространственно-временную задачу
	// входа в ворота Mechazilla: минимальное время бокового манёвра Понтрягина
	// переводится в высоту двухступенчатого вертикального торможения 13→5 камер.
	if nav.Altitude < 8000.0 {
		posErr := b.coastPredPosErr
		velErr := b.coastPredVelErr
		tgoPred := b.coastPredTgo
		if tgoPred <= 0 {
			posErr = b.landingHorizontalPositionError(nav)
			velErr = landingHorizontalVelocity(nav)
			tgoPred = 0
		}

		mouthBias := physics.Vec3{}
		targetGateVel := physics.Vec3{}
		if b.abortReason == landingAbortNone && b.tower.along != (physics.Vec3{}) {
			alongECI := physics.ECEFToECI(b.tower.along, b.elapsed+tgoPred)
			me, mn, _ := nav.Frame.Decompose(alongECI.Scale(captureHandoverAlongOffset))
			mouthBias = nav.Frame.East.Scale(me).Add(nav.Frame.North.Scale(mn))
			ve, vn, _ := nav.Frame.Decompose(alongECI.Scale(-captureHandoverAlongSpeed))
			targetGateVel = nav.Frame.East.Scale(ve).Add(nav.Frame.North.Scale(vn))
		}

		const ignSpoolTime = 0.50
		posGate := posErr.Sub(mouthBias)
		velGate := velErr.Sub(targetGateVel)

		v0 := math.Max(descent, captureHandoverDescentSpeed)
		vGate := captureHandoverDescentSpeed
		vHandover13 := math.Min(v0, math.Max(0.38*v0, 95.0))
		a1 := physics.Clamp(0.572*aMax, 24.5, 44.9)
		t1 := 0.0
		if v0 > vHandover13 && a1 > 0 {
			t1 = (v0 - vHandover13) / a1
		}
		retroScale := 1.0
		if v0 > 1.0 {
			retroScale = vHandover13 / v0
		}
		posAfter13 := posGate.Add(velGate.Scale(ignSpoolTime + 0.5*(1.0+retroScale)*t1))
		velAfter13 := velGate.Scale(retroScale)

		aLat2 := math.Max(1.32*g*math.Tan(gfoldMaxTilt), 6.0)
		r2 := posAfter13.Norm()
		t2 := 0.0
		if r2 > 1e-3 {
			uRad := posAfter13.Scale(1 / r2)
			uCross := nav.Frame.Up.Cross(uRad)
			tRad := pontryaginMinTime1D(r2, velAfter13.Dot(uRad), aLat2)
			tCross := math.Abs(velAfter13.Dot(uCross)) / aLat2
			t2 = math.Hypot(tRad, tCross)
		} else {
			t2 = velAfter13.Norm() / aLat2
		}

		gateAlt := b.tower.CatchHeight + captureBrakingHeight
		posAfterSpool := posGate.Add(velGate.Scale(ignSpoolTime))
		coneAlt := gateAlt + 1.05*posAfterSpool.Norm() + 0.5*descent*ignSpoolTime

		drop1 := v0*ignSpoolTime + 0.5*(v0+vHandover13)*t1
		drop2 := 0.528 * (vHandover13 + vGate) * t2
		divertAlt := gateAlt + drop1 + drop2
		alt = math.Max(alt, math.Max(coneAlt, divertAlt))
	}

	return alt
}

// gfoldIgnitionBand возвращает границы высоты, в которых задача посадки
// разрешима для последовательности 13→5→3. Нижняя граница lo задаётся
// максимальным замедлением группы 13 камер; верхняя hi строится как гармоническое
// среднее минимального замедления по долям кинетической энергии ступеней 13→5.
func (b *Booster) gfoldIgnitionBand(nav orbit.NavState) (lo, hi float64, ok bool) {
	descent := -nav.RadialVelocity
	if descent <= 0 {
		return 0, 0, false
	}
	mass := b.dryMass() + b.sensedFuelMass
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	if mass <= 0 || perEngine <= 0 {
		return 0, 0, false
	}
	minThrottle := b.minimumPhysicalThrustFraction()

	highGroup := float64(boosterLandingHigh)
	midGroup := float64(boosterLandingMid)
	g := physics.GravityMagnitudeAtAltitude(nav.Altitude)
	drag := b.dragDecel(nav)

	aMax := perEngine*highGroup/mass - g + drag
	if aMax <= 0 {
		return 0, 0, false
	}
	lo = landingStoppingDistance(descent, aMax)

	aMinHigh := perEngine*highGroup*minThrottle/mass - g + 0.5*drag
	if aMinHigh <= 0 {
		return lo, math.Inf(1), true
	}
	aMinMid := math.Max(perEngine*midGroup*minThrottle/mass-g, 6.2)
	invAEff := 0.90/aMinHigh + 0.10/aMinMid
	if invAEff <= 0 {
		return lo, math.Inf(1), true
	}
	return lo, landingStoppingDistance(descent, 1.0/invAEff), true
}

// gfoldStatusString — исход последнего решения задачи наведения для
// телеметрии. Пустая строка, пока задача ни разу не решалась (до
// посадочного импульса): пустое поле честнее выдуманного «optimal».
func gfoldStatusString(b *Booster) string {
	if b.gfold.solves == 0 {
		return ""
	}
	return b.gfold.status.String()
}

// gfoldTilt возвращает предельный угол отклонения тяги и запоминает его:
// тем же пределом ограничивается не только сама задача, но и команда
// обратной связи (см. gfoldTrack).
func (b *Booster) gfoldTilt(nav orbit.NavState, indices []int) float64 {
	b.gfold.tilt = b.landingPointingLimit(nav, indices)
	return b.gfold.tilt
}

// gfoldApplicable сообщает, находится ли ступень в том режиме, для которого
// выпуклая постановка вообще верна.
//
// Ограничение не в решателе и не в реализации — оно в самой МОДЕЛИ. G-FOLD
// требует, чтобы всё, кроме тяги, входило в динамику известным слагаемым,
// не зависящим от управления (см. gfold.Setup.Bias). На участке
// высокоскоростного торможения это неверно: сопротивление зависит от того,
// КАК корпус повёрнут к потоку, а поворот — это и есть управление. Площадь
// миделя 64 м², площадь борта 639 м² — разница на порядок, и наклон тяги на
// полсотни градусов меняет сопротивление в разы. План, посчитанный по
// сопротивлению «вдоль оси», расходится с действительностью на десятки
// м/с² — измерено: ступень тормозила втрое сильнее плана, выходила из
// области разрешимости и остаток пути шла без плана вовсе.
//
// Признак применимости — ТЕРМИНАЛЬНАЯ группа камер (три), и это физический
// признак, а не подобранный порог. Именно у неё, и только у неё, границы
// тяги охватывают вес: ρ₁/m < g < ρ₂/m. Это значит, что ступень способна и
// снижаться, и зависать, и тормозить, — то есть множество достижимых
// траекторий имеет ненулевой объём, а не вырождается в узкий коридор. На
// тринадцати камерах ρ₁/m вдвое больше веса: снижаться нельзя, и любая
// ошибка сразу выносит состояние за пределы разрешимости. К этому моменту
// ступень уже прошла плотные слои на сверхзвуке, скоростной напор упал, и
// оба возражения — и по аэродинамике, и по вырожденности — снимаются
// одновременно, потому что причина у них общая: это конец участка
// торможения и начало собственно посадки.
//
// До этого момента посадочным импульсом распоряжается кинематический
// профиль торможения (landingTerminalThrust) — тот, что ведёт посадку и
// раньше, и который на своём участке работает.
func (b *Booster) gfoldApplicable(nav orbit.NavState) bool {
	n := b.propulsion.Commissioned
	if n <= 0 || len(b.propulsion.Engines) == 0 {
		return false
	}

	// A minimum thrust above weight prevents hovering, but it does not prevent
	// a finite powered descent: the vehicle can decelerate for a bounded time
	// and then downselect engines. Both thrust bounds are explicit constraints
	// in G-FOLD. Requiring hover capability here disabled the optimiser for all
	// useful landing groups and left the heuristic backup in control.
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage,
		physics.Atmosphere(nav.Altitude).Pressure)
	return perEngine > 0 && nav.Mass > b.dryMass()
}

// gfoldPlanUsable checks the absolute terminal tolerance. A numerically
// optimal soft-landing plan with a large miss is useful diagnostics but is
// not a tower-catch command; the fallback law handles that state.
func (b *Booster) gfoldPlanUsable() bool {
	if b.gfold.traj == nil || b.gfold.traj.Status != gfold.StatusOptimal {
		return false
	}
	// Порог абсолютный — допуск на касание, а не сравнение с текущей
	// ошибкой положения. Сравнение с ней пробовалось и отвергнуто замером:
	// после увода точка прицеливания уезжает, ошибка положения растёт
	// вместе с ней, и порог сам себя ослабляет — план с промахом в
	// четыре с половиной километра проходил и вёл ступень к воде на
	// пятидесяти двух м/с с семью тоннами в баках.
	//
	// Смысл порога прост: наведение по траектории имеет право командовать
	// тогда, когда его траектория действительно приводит в точку. Если не
	// приводит — спуск ведёт резервный закон, который гасит снос и садится
	// мягко там, где окажется. Промах при этом принимается; скорость
	// касания — нет.
	return b.gfold.miss <= b.gfoldAcceptanceTolerance()
}

// gfoldRetryInterval — выдержка до следующей попытки решить задачу
// наведения, с, по числу отказов подряд.
//
// При нормальной работе — штатный период пересчёта. После отказов интервал
// удваивается с каждым разом до gfoldMaxRetryInterval: задача, которая не
// решилась сейчас, почти наверняка не решится и через две секунды —
// состояние за это время меняется несопоставимо меньше, чем нужно, чтобы
// неразрешимая постановка стала разрешимой.
//
// Это не только экономия. Отказ стоит дороже удачи: не сошедшийся перебор
// по времени полёта запускает ещё и широкий, вчетверо более дорогой (см.
// gfoldSolve). Без выдержки участок, на котором задача не даётся, съедал
// больше машинного времени, чем весь остальной полёт (измерено: полный
// прогон под -race переставал укладываться в десять минут против прежних
// семи секунд).
func gfoldRetryInterval(failures int) float64 {
	interval := gfoldResolveInterval
	for i := 0; i < failures && interval < gfoldMaxRetryInterval; i++ {
		interval *= 2
	}
	return math.Min(interval, gfoldMaxRetryInterval)
}

// gfoldMaxRetryInterval — предел выдержки между попытками, с. Дальше
// растягивать нельзя: состояние всё-таки меняется, и задача, неразрешимая
// минуту назад, может стать разрешимой.
const gfoldMaxRetryInterval = 30.0
