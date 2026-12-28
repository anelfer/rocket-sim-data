package simulator

import (
	"math"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

// -----------------------------------------------------------------------------
// Момент розжига посадочного импульса.
//
// Прежняя оценка — кинематический тормозной путь v²/(2a) от ТЕКУЩЕЙ скорости
// — завышала высоту розжига, и не на проценты. Она исходит из того, что до
// самого касания ничего, кроме тяги, скорость не меняет. Для бустера это
// неверно: он спускается двигателями вперёд, тупым торцом, и ниже тридцати
// километров плотность растёт на порядок каждые несколько километров.
// Сопротивление гасит заметную часть скорости САМО, ещё до всякой тяги, —
// и тормозной путь, посчитанный по скорости на большой высоте, описывает
// торможение, которого не потребуется.
//
// Здесь вместо формулы — прямой прогноз до касания. Состояние продвигается
// вперёд тем же шагом и по той же физике, что и полёт: атмосфера по высоте,
// число Маха, ориентация и подставленная потоку площадь (physics.BodyDragArea),
// скоростной напор, расход массы, выход камер на режим, располагаемая тяга
// выбранной группы и переход на меньшие группы. Ищется САМАЯ ПОЗДНЯЯ высота
// розжига, при которой мягкое касание ещё достижимо.
//
// Прогноз ведёт оба канала — вертикальный и горизонтальный: тяга и
// сопротивление гасят их вместе, одним вектором против скорости. Одного
// вертикального недостаточно — бустер приходит к импульсу с горизонтальной
// скоростью того же порядка, и высота, посчитанная по одной вертикали,
// оказывается достаточной ровно настолько, насколько мала горизонталь.
//
// Упрощение осталось одно: тяга считается чисто ретроградной. Наведение
// (G-FOLD) распорядится ею точнее, добавив боковую составляющую на вынос
// в точку, — но потребная тяга от этого только растёт, так что ретроградная
// оценка остаётся нижней границей потребного, а не завышением.
// -----------------------------------------------------------------------------

// Resolve the dwell timer and combustion transient before passing a
// discrete shutdown schedule to G-FOLD.
const ignitionPredictStep = 0.1

// ignitionPredictLimit — предел числа шагов прогноза (четверть часа).
const ignitionPredictLimit = int(900 / ignitionPredictStep)

// The first-order response has the same missing impulse as a linear ramp
// of duration boosterIgnitionLeadTime. Integrate the step analytically:
// mean is used for velocity and propellant, end is the next initial state.
func landingResponseStep(initial, demand, dt float64) (mean, end float64) {
	if dt <= 0 {
		return initial, initial
	}
	const tau = boosterIgnitionLeadTime / 2
	change := (demand - initial) * -math.Expm1(-dt/tau)
	return demand - change*tau/dt, initial + change
}

// ignitionAlignMax — предел времени, которое прогноз отводит на разворот
// корпуса двигателями вперёд перед импульсом, с. Само время считается по
// ФАКТИЧЕСКИ оставшемуся углу (см. ignitionAlignDelay), а это лишь потолок
// на случай, когда управлять нечем.
const ignitionAlignMax = 20.0

// ignitionSearchFloor — нижняя ступенька поиска высоты розжига, м. Ниже
// неё разговор бессмыслен: на один только разворот корпуса двигателями
// вперёд уходит ignitionAlignTime.
const ignitionSearchFloor = 300.0

// ignitionSearchSteps — сколько ступенек в лестнице поиска. Шестнадцать
// ступенек от трёхсот метров до сотни километров — шаг около 1.4 по
// высоте; между соседними ступеньками ответ доуточняется делением пополам.
const ignitionSearchSteps = 16

// ignitionRefineSteps — сколько делений пополам между соседними ступеньками.
const ignitionRefineSteps = 4

// landingPrediction — итог прогноза посадки от заданной высоты розжига.
type landingPrediction struct {
	// Touchdown — вертикальная скорость касания, м/с (положительная — вниз).
	Touchdown float64

	// PeakDecel — наибольшее замедление за импульс, м/с².
	PeakDecel float64

	// IgnitionDemand — доля располагаемой тяги группы, которую закон
	// требует на ПЕРВОМ шаге импульса. Единица означает, что импульс
	// начинается на упоре: запаса нет ни на ошибку прогноза, ни на
	// боковую коррекцию, ни на удержание ориентации.
	IgnitionDemand float64

	// FuelUsed — израсходованное топливо, кг.
	FuelUsed float64

	// Ran означает, что прогноз пришёл к определённому исходу, а не упёрся
	// в предел шагов. Недошедший прогноз не значит «сядем мягко»: он не
	// значит ничего.
	Ran bool

	// Reached означает, что до розжига дело дошло: с текущей высоты аппарат
	// действительно опустился до заданной.
	Reached bool

	// Stalled — снижение погашено ДО земли: зажгли слишком рано и повисли.
	// Это не жёсткая посадка, а перерасход: исход мягкий, но не поздний.
	Stalled bool

	// Dry — топливо кончилось раньше касания.
	Dry bool

	// Состояние в точке РОЗЖИГА — то, с чем ступень придёт к импульсу,
	// если зажечь на заданной высоте. Из него строится проверка
	// достижимости терминального участка выпуклой задачей (см.
	// booster_plan.go): решать её от ТЕКУЩЕГО состояния бессмысленно —
	// на пассивном участке аппарат ещё в той области, где модель
	// невалидна.
	ArrivalAltitude   float64
	ArrivalVertical   float64
	ArrivalHorizontal float64
	ArrivalMass       float64
	ArrivalGroup      int

	// Состояние в точке ПЕРЕДАЧИ УПРАВЛЕНИЯ терминальному наведению —
	// там, где минимальная тяга группы становится меньше веса и выпуклая
	// задача впервые делается применимой (см. gfoldApplicable). Именно это
	// состояние G-FOLD и унаследует, и именно про него имеет смысл
	// спрашивать «существует ли мягкая посадка».
	HandoverAltitude   float64
	HandoverVertical   float64
	HandoverHorizontal float64
	HandoverMass       float64
	HandoverGroup      int
	HandoverFound      bool

	// HandoverTravel — горизонтальное расстояние, которое ступень пройдёт
	// от ТЕКУЩЕГО положения до точки передачи управления, м. Без него
	// проба терминальной задачи ставила будущий аппарат в нынешнюю точку
	// — на высоте семисот метров, но в сотнях километров от площадки, где
	// ступень находится посреди пассивного участка. Задача выходила
	// неразрешимой всегда, и по этой неразрешимости объявлялся увод.
	HandoverTravel float64

	// MinMargin — наименьший запас по тормозному пути вдоль всего
	// прогноза, м. Отрицательный означает, что где-то на траектории
	// располагаемой тяги уже не хватает.
	MinMargin float64

	// Schedule — последовательность групп камер, которую прогноз назначил.
	Schedule []int
	// ScheduleAt is the time from ignition at which each group in Schedule
	// first becomes active. It allows the convex landing problem to use the
	// same independently predicted, non-increasing actuator envelope.
	ScheduleAt []float64
}

// coastAngleOfAttack возвращает текущую команду пассивного участка:
// tail-first плюс отклонение, которое требуется по промаху и удерживается
// располагаемым моментом. Для телеметрии и первого условия прогноза нужен
// именно этот снимок; сам прогноз больше не замораживает его на весь спуск,
// а пересчитывает допустимое отклонение по будущим q и Mach в
// predictCoastIntercept.
func (b *Booster) coastAngleOfAttack(nav orbit.NavState) float64 {
	mach := 0.0
	if ss := physics.Atmosphere(nav.Altitude).SoundSpeed; ss > 0 {
		mach = nav.AirRelativeVelocity.Norm() / ss
	}
	return 180 - b.coastTrimAngle(nav, mach)
}

// ignitionAlignDelay — сколько секунд прогноз обязан отдать даром на
// разворот корпуса двигателями вперёд перед розжигом, с.
//
// Считается по ФАКТИЧЕСКИ оставшемуся углу, а не постоянной. Постоянная в
// пятнадцать секунд обходилась дорого: на высоте розжига бустер уже стоит
// ретроградом (косинус между тягой и ретроградом 0.99), доворачивать
// нечего, — а прогноз всё равно платил за разворот пятнадцатью секундами
// свободного падения, то есть на скорости в девятьсот метров в секунду
// добрым десятком километров высоты. Розжиг от этого уезжал вверх ровно на
// эту величину.
//
// Время разворота — по разгонно-тормозному профилю: половину угла
// раскручиваемся с располагаемым угловым ускорением, половину гасим,
// откуда t = 2·√(θ/α). Тот же α, которым пользуется и само наведение
// (reorientAngularAccel).
func (b *Booster) ignitionAlignDelay(nav orbit.NavState) float64 {
	v := nav.GroundRelativeVelocity
	if v.Norm() < 1 {
		return 0
	}
	retro := v.Scale(-1 / v.Norm())
	forward := b.attitude.Orientation.Rotate(physics.Vec3{X: 1})

	theta := math.Acos(physics.Clamp(forward.Unit().Dot(retro), -1, 1))
	alpha := b.reorientAngularAccel()
	if alpha <= 0 {
		return ignitionAlignMax
	}
	return physics.Clamp(2*math.Sqrt(theta/alpha), 0, ignitionAlignMax)
}

// descentComponents раскладывает скорость относительно поверхности на
// вертикальную (вниз положительная) и горизонтальную составляющие.
func descentComponents(nav orbit.NavState) (vz, vh float64) {
	up := nav.Position.Unit()
	v := nav.GroundRelativeVelocity
	radial := v.Dot(up)
	return -radial, v.Sub(up.Scale(radial)).Norm()
}

// predictLanding прогоняет движение от текущего состояния до касания:
// свободное снижение с сопротивлением до высоты ignitionAltitude, затем
// выход камер на режим, затем торможение располагаемой тягой с переходом на
// меньшие группы по мере падения потребной тяги.
//
// Каналов два — вертикальный и горизонтальный. Одного вертикального мало:
// бустер приходит к посадочному импульсу с горизонтальной скоростью того же
// порядка, что и вертикальная, тормозит их ОБЕ одной и той же тягой против
// вектора скорости, и высота розжига, посчитанная по одной вертикали,
// оказывается достаточной ровно настолько, насколько мала горизонталь.
// Прогноз с одной вертикалью зажигал в километре над водой и приводил
// ступень к поверхности с сотней метров в секунду — почти целиком
// горизонтальных.
//
// Наведение (G-FOLD) распорядится тягой точнее, чем чистый ретроград:
// у него есть и боковая составляющая на вынос в точку. Но потребная тяга
// от этого только растёт, поэтому ретроградная оценка — нижняя граница
// потребного, а не завышение.
func (b *Booster) predictLanding(nav orbit.NavState,
	ignitionAltitude, aoaCoast, alignTime float64) landingPrediction {
	stage := b.Config.FirstStage
	side := b.aeroSideArea()
	minThrottle := b.minimumPhysicalThrustFraction()

	dry := b.dryMass()
	// Прогноз посадки — бортовой расчёт, и стартует он от бортовой ОЦЕНКИ
	// остатка топлива (sensedFuelMass), а не от истинной массы в баках:
	// настоящий борт тоже не знает точный остаток, только то, что говорит
	// датчик (см. booster_sensing.go, fuelSensor).
	fuel := b.sensedFuelMass
	alt := nav.Altitude
	vz, vh := descentComponents(nav)

	// Predict the same restart group as the controller. After ignition only
	// use the actual remaining engines and preserve the current dwell timer.
	groupIdx := b.landingIgnitionGroup(nav)
	liveGroup := b.landingPoweredPhase() && b.landingGroupIndex >= 0 &&
		b.landingGroupIndex < len(landingEngineSequence)
	dwell := 0.0
	if liveGroup {
		groupIdx = b.landingGroupIndex
		dwell = b.landingGroupDwell
	}
	out := landingPrediction{MinMargin: math.Inf(1)}
	groups := landingEngineSequence
	if liveGroup {
		// Cap the forecast by the live set. Later shutdowns cannot
		// bring a failed chamber back or enlarge a selected pair.
		groups = append([]int(nil), landingEngineSequence...)
		live := b.propulsion.RunningEngines()
		if live == 0 {
			return out
		}
		for i := groupIdx; i < len(groups); i++ {
			groups[i] = min(groups[i], live)
		}
	}
	out.ArrivalGroup = groups[groupIdx]
	travel := 0.0
	burning := true
	// Continue the measured transient across the Coast → Landing change.
	applied := 0.0
	startupAge := 0.0
	starting := b.startup != nil && (!liveGroup || (b.landingIgnitedAt > 0 && groupIdx == 0))
	if liveGroup {
		startupAge = math.Max(0, b.elapsed-b.landingIgnitedAt)
	}
	if b.landingPoweredPhase() {
		applied = b.attitude.ResultantThrust(b.propulsion.TotalThrust) / math.Max(dry+fuel, 1)
	}

	// Прогноз о посадке имеет смысл только на снижении.
	if vz <= 0 {
		return out
	}

	// Пассивный участок теперь считается тем же трёхмерным прогнозом, что
	// использует бустбэк и наведение Coast. Он проходит через реальный для
	// этого пуска ветер и множитель плотности, а допустимое отклонение от
	// tail-first пересчитывает на каждом шаге по будущим q и Mach. Старый
	// двумерный цикл замораживал один угол атаки на весь спуск и поэтому
	// обещал торможение, которого настоящий контур в плотных слоях удержать
	// не мог.
	if !b.landingPoweredPhase() && nav.Altitude > ignitionAltitude {
		coast, ok := b.predictCoastIntercept(nav, ignitionAltitude,
			180-aoaCoast, alignTime)
		if !ok {
			return out
		}
		alt = coast.Position.Norm() - physics.EarthRadius
		up := coast.Position.Unit()
		ground := coast.Velocity.Sub(physics.CorotatingVelocity(coast.Position))
		vz = -ground.Dot(up)
		vh = ground.Sub(up.Scale(ground.Dot(up))).Norm()
		travel = coast.HorizontalTravel
		if vz <= 0 {
			return out
		}
	}

	out.Reached = true
	out.ArrivalAltitude = alt
	out.ArrivalVertical = vz
	out.ArrivalHorizontal = vh
	out.ArrivalMass = dry + fuel

	// left — остаток пути до ПЛОСКОСТИ ЗАХВАТА, а alt по-прежнему истинная
	// высота: по ней считаются атмосфера, тяжесть и тяга камер. Путать их
	// нельзя — первая отвечает на «сколько осталось тормозить», вторая на
	// «в каких условиях».
	catchAlt := b.tower.CatchHeight

	for i := 0; i < ignitionPredictLimit; i++ {
		left := alt - catchAlt
		if left <= 0 {
			out.Ran = true
			out.Touchdown = math.Hypot(vz, vh)
			return out
		}
		mass := dry + fuel
		if mass <= 0 {
			return out
		}

		// Ориентация по участкам: доворот от текущего положения к
		// командному углу пассивного участка, затем сам пассивный угол, а
		// с розжигом — чистый ретроград: тормозить, не выставив тягу
		// против скорости, нельзя.
		//
		// Переключение стоит РАНЬШЕ расчёта сопротивления, и это
		// принципиально. Пока оно стояло после, шаг розжига считал
		// сопротивление по тормозному боковому положению корпуса
		// (~900 м², под сорок м/с² на двадцати километрах) — и по нему же
		// выбирал группу камер. Выходило, что тормозить почти нечего:
		// потребная тяга получалась отрицательной, группа падала сразу до
		// трёх камер, а на следующем же шаге корпус разворачивался
		// двигателями вперёд, сопротивление падало в пять раз, — и
		// необратимо выбранная тройка везла ступень в воду на 400 м/с.
		// Разворот двигателями вперёд идёт с САМОГО НАЧАЛА прогноза, а не
		// от высоты розжига: корпус доворачивается на пассивном участке,
		// задолго до импульса, и к моменту розжига стоит ретроградом
		// (измерено: косинус между тягой и ретроградом 0.99 уже на
		// подходе).
		//
		// Отсчёт разворота ОТ высоты розжига обходился дорого: на двухстах
		// пятидесяти метрах в секунду шесть секунд — это полтора километра
		// падения, и любая ступенька поиска ниже двух километров означала
		// импульс, начинающийся под землёй. Прогноз для таких высот честно
		// сжигал ноль тонн и приводил ступень к воде на 250 м/с, поиск их
		// отвергал — и розжиг уезжал к четырём километрам. Разворота при
		// этом никакого не требовалось: он давно был сделан.
		aoa := 180.0

		v := math.Hypot(vz, vh)
		if v < 1e-6 {
			v = 1e-6
		}
		atm := physics.Atmosphere(alt)
		atm.Density *= b.returnDensityFactor()
		mach := 0.0
		if atm.SoundSpeed > 0 {
			mach = v / atm.SoundSpeed
		}
		q := physics.DynamicPressure(atm.Density, v)
		// Прогноз плоский, поперечной оси в нём нет — поэтому
		// аэродинамика раскладывается на две составляющие в ПЛОСКОСТИ
		// траектории: торможение против скорости и подъёмная сила поперёк
		// неё (physics.BodyAeroSplit). Считать всю силу торможением значило
		// бы обещать торможение, которого у отклонённого корпуса нет.
		frontal := b.aeroFrontalArea(mach)
		full := q * physics.BodyDragArea(mach, aoa, frontal, side) / mass
		axialShare, lateralShare := physics.BodyAeroSplit(mach, aoa, frontal, side)
		dragAcc := full * axialShare
		liftAcc := full * lateralShare
		g := physics.GravityMagnitudeAtAltitude(alt)

		thrustAcc := 0.0
		if burning {
			if fuel <= 0 {
				out.Ran = true
				out.Dry = true
				out.Touchdown = math.Inf(1)
				return out
			}
			perEngine := vehicle.ThrustAtAltitude(stage, atm.Pressure)

			// Потребное замедление вдоль траектории, чтобы прийти к земле
			// со скоростью касания: v² = v_кас² + 2·a·s, где s — остаток
			// ПУТИ, а не остаток высоты (они различаются во столько же
			// раз, во сколько полная скорость больше вертикальной).
			// Это обратная связь по текущему состоянию, а не разомкнутая
			// уставка: прежняя редакция сравнивала скорость с опорным
			// профилем и, пока скорость была НИЖЕ профиля, всё равно
			// командовала торможение — знак получался обратный нужному,
			// снижение гасилось в воздухе, и прогноз не заканчивался
			// ничем до предела шагов.
			path := left * v / vz
			need := (v*v - landingTouchdownSpeed*landingTouchdownSpeed) / (2 * path)

			// Тяжесть вдоль вектора скорости разгоняет ступень; поперёк —
			// заворачивает траекторию, и на торможение не работает.
			gAlong := g * vz / v
			// Сопротивление в план не закладывается — см.
			// landingRequiredThrust: оно падает как квадрат скорости и к
			// концу импульса исчезает, а располагаемая тяга конечна.
			required := (need + gAlong) * mass

			// Переход на меньшую группу — по тому же признаку, что и в
			// полёте (updateLandingEngineGroup): потребная тяга ушла ниже
			// минимума текущей группы, а следующая ещё успевает погасить
			// скорость на оставшемся пути.
			if groupIdx < len(landingEngineSequence)-1 {
				cur := float64(groups[groupIdx])
				next := float64(groups[groupIdx+1])
				aNext := perEngine*next/mass - gAlong
				// As in flight, demand must remain low continuously, and
				// the next group must brake without relying on drag.
				if required < perEngine*cur*minThrottle && required <= perEngine*next &&
					aNext > 0 && landingStoppingDistance(v, aNext) <= path {
					dwell += ignitionPredictStep
				} else {
					dwell = 0
				}
				if i > 0 && dwell >= landingGroupDwellTime {
					groupIdx++
					dwell = 0
				}
			}

			if g := groups[groupIdx]; len(out.Schedule) == 0 ||
				out.Schedule[len(out.Schedule)-1] != g {
				out.Schedule = append(out.Schedule, g)
				out.ScheduleAt = append(out.ScheduleAt, float64(i)*ignitionPredictStep)
			}

			n := float64(groups[groupIdx])
			full := perEngine * n / mass

			// Точка передачи управления: минимальная тяга группы стала
			// меньше веса, то есть аппарат впервые способен снижаться на
			// работающих камерах.
			if !out.HandoverFound &&
				minThrottle*full < gfoldDescentMargin*g {
				out.HandoverFound = true
				out.HandoverTravel = travel
				out.HandoverAltitude = alt
				out.HandoverVertical = vz
				out.HandoverHorizontal = vh
				out.HandoverMass = mass
				out.HandoverGroup = groups[groupIdx]
			}

			// Запас по тормозному пути на полной тяге текущей группы.
			if aStop := full - gAlong + dragAcc; aStop > 0 {
				if m := left - landingStoppingDistance(v, aStop)*vz/v; m < out.MinMargin {
					out.MinMargin = m
				}
			} else {
				out.MinMargin = math.Inf(-1)
			}

			// Тяга берётся ВСЯ располагаемая, без резерва.
			//
			// Резерв здесь был и стоил дорого. Прогноз планировал
			// торможение на трёх четвертях располагаемого, и поиск, честно
			// отвечая на свой вопрос, находил ту высоту, с которой хватает
			// СЛАБОГО импульса, — двадцать с лишним километров вместо
			// нескольких. Резерв, заложенный в саму опорную траекторию
			// торможения, перестаёт быть резервом: он становится планом.
			//
			// Самый поздний допустимый розжиг определяется предельными
			// возможностями, а не долей от них. Запас появляется сам:
			// поиск берёт первую подходящую ступеньку лестницы снизу,
			// решение пересчитывается каждую секунду, и на разворот перед
			// импульсом отведено ignitionAlignTime без тяги.
			//
			// Нижний предел — настоящий: ниже minThrottle работающая группа
			// не дросселируется. Это предел привода, и прогноз обязан его
			// видеть, иначе он спланирует то, чего камеры не смогут.
			floor := minThrottle * full

			if out.IgnitionDemand == 0 && full > 0 {
				out.IgnitionDemand = (need + gAlong) / full
			}
			want := physics.Clamp(need+gAlong, floor, full)
			if groupIdx < len(landingEngineSequence)-1 && minThrottle*full >= gfoldDescentMargin*g && v > 38.0 {
				// Промежуточные группы (13 и 5 камер) имеют Tmin > m·g и физически не
				// могут завершить посадку без повторного набора высоты; их задача —
				// активно сбросить кинетическую энергию до окна передачи управления
				// терминальной группе 3 центральных двигателей, а не застревать на
				// инварианте постоянного замедления d(need)/dt ≡ 0.
				want = physics.Clamp(math.Max(need+gAlong, 0.78*full), floor, full)
			}

			flowAcc := 0.0
			if starting && groupIdx == 0 && full > 0 {
				age := startupAge + float64(i)*ignitionPredictStep
				thrustAcc, flowAcc, applied = b.startup.advance(age, ignitionPredictStep, full, applied, want)
			} else {
				thrustAcc, applied = landingResponseStep(applied, want, ignitionPredictStep)
				flowAcc = thrustAcc
			}
			isp := stage.VacuumISP - (stage.VacuumISP-stage.SeaLevelISP)*physics.Clamp(atm.Pressure/physics.Atmosphere(0).Pressure, 0, 1)
			flow := flowAcc * mass / (isp * physics.G0)
			fuel -= flow * ignitionPredictStep
			if fuel < 0 {
				fuel = 0
			}
			out.FuelUsed += flow * ignitionPredictStep
		}

		// Тяга и сопротивление — против вектора скорости, тяжесть — вниз.
		brake := thrustAcc + dragAcc
		if decel := brake - g*vz/v; decel > out.PeakDecel {
			out.PeakDecel = decel
		}
		travel += vh * ignitionPredictStep

		// Нормаль к скорости в плоскости траектории, направленная вверх:
		// (vz, vh)/v при скорости (vh, −vz). Нос на пассивном участке
		// отклонён к зениту, значит подъёмная сила идёт против этой нормали
		// — к земле (см. openLoopBodyAxis).
		prevVz := vz
		vz += (g - brake*vz/v + liftAcc*vh/v) * ignitionPredictStep
		vh += (-brake*vh/v - liftAcc*vz/v) * ignitionPredictStep
		if vh < 0 {
			vh = 0
		}
		alt -= 0.5 * (prevVz + vz) * ignitionPredictStep

		if vz <= 0 {
			if !burning {
				// Ещё поднимаемся — прогноз о посадке бессмыслен.
				return out
			}
			// Снижение погашено, а земли нет: розжиг был слишком ранним.
			out.Ran = true
			out.Stalled = true
			out.Touchdown = 0
			return out
		}
	}
	return out
}

// landingBurnIgnitionAltitudePredicted ищет САМУЮ ПОЗДНЮЮ высоту розжига,
// при которой прогноз (см. predictLanding) ещё даёт мягкое касание.
// Устройство самого поиска — в комментарии к лестнице внутри.
// ignitionRecomputeInterval — как часто пересчитывается прогнозная высота
// розжига, с модельного времени.
//
// Прогноз стоит дорого: деление пополам это десяток полных прогонов до
// касания. Считать его на каждом такте (двадцать раз в секунду) незачем —
// высота розжига меняется медленно и непрерывно, а между пересчётами
// достаточно сравнивать с ней текущую высоту. Секунда — тот же порядок, что
// и период пересчёта самой траектории посадки (gfoldResolveInterval).
const ignitionRecomputeInterval = 1.0

// ignitionRecomputeDrop — наибольшая потеря высоты между пересчётами, м.
// Двадцать пять метров — доля длины корпуса: меньше этого решение о розжиге
// всё равно не уточняется, а прогноз стоит дорого.
const ignitionRecomputeDrop = 25.0

// ignitionRecomputeMin — нижний предел периода пересчёта, с. Чаще, чем
// работает сам контур наведения, пересчитывать бессмысленно.
const ignitionRecomputeMin = 0.05

// landingBurnIgnitionAltitude возвращает прогнозную высоту розжига, пересчитывая
// её не чаще ignitionRecomputeInterval.
func (b *Booster) landingBurnIgnitionAltitude(nav orbit.NavState) (altitude float64, feasible bool) {
	if b.ignitionAltValid && b.elapsed-b.ignitionAltAt < b.ignitionRecomputePeriod(nav) {
		return b.ignitionAltCached, b.ignitionFeasible
	}
	b.ignitionAltCached, b.ignitionFeasible = b.landingBurnIgnitionAltitudePredicted(nav)
	b.ignitionAltAt = b.elapsed
	b.ignitionAltValid = true
	return b.ignitionAltCached, b.ignitionFeasible
}

// ignitionRecomputePeriod — через сколько секунд пересчитывать прогнозную
// высоту розжига, с.
//
// Период задан не временем, а ВЫСОТОЙ: между пересчётами ступень не должна
// проходить больше ignitionRecomputeDrop метров. Постоянная секунда была
// рассчитана на подход в двести метров в секунду — там это двести метров
// высоты, мелочь против высоты розжига в два километра. На честной
// аэродинамике ступень подходит вчетверо быстрее, и та же секунда означает
// уже полкилометра: решение о розжиге принималось по высоте, которую
// ступень успевала проскочить раньше, чем проверка срабатывала. Замерено:
// поиск возвращал триста метров, а импульс начинался на ста двадцати.
func (b *Booster) ignitionRecomputePeriod(nav orbit.NavState) float64 {
	vz, _ := descentComponents(nav)
	if vz <= 0 {
		return ignitionRecomputeInterval
	}
	if b.ignitionAltValid && nav.Altitude > math.Max(b.ignitionAltCached, 5000.0)+3000.0 {
		return ignitionRecomputeInterval
	}
	return physics.Clamp(ignitionRecomputeDrop/vz, ignitionRecomputeMin, ignitionRecomputeInterval)
}

// Второе возвращаемое значение — достижима ли вообще мягкая посадка: если
// ни одна высота розжига не даёт её, посадку пора не уточнять, а отменять
// (см. updateLandingAbort).
func (b *Booster) landingBurnIgnitionAltitudePredicted(nav orbit.NavState) (float64, bool) {
	// Пока ступень не снижается, о розжиге говорить нечего.
	if vz, _ := descentComponents(nav); vz <= 0 {
		return 0, true
	}

	// Признак, по которому идёт поиск, — «ОПОЗДАЛИ»: прогноз дошёл до земли
	// и пришёл туда быстрее допустимого. Он монотонен по высоте розжига
	// (ниже зажёг — жёстче касание), и только на нём деление пополам законно.
	//
	// Все прочие исходы прогноза означают не «поздно», а «рано», и потому
	// считаются приемлемыми:
	//
	//   - Stalled — снижение погашено раньше земли: перерасход, не удар;
	//   - Dry     — топливо кончилось за десятки километров до земли:
	//               это признак СЛИШКОМ РАННЕГО розжига, а не позднего;
	//   - !Ran    — прогноз не пришёл ни к чему за отведённое ему время:
	//               до земли ещё далеко, значит и до розжига тоже.
	//
	// Смешение этих случаев обходится дорого. Пока Dry читался как «жёсткое
	// касание», немедленный розжиг на восьмидесяти шести километрах —
	// сжигающий весь остаток за двести секунд в тридцати километрах над
	// водой — выглядел для поиска как «зажигать уже поздно», и поиск честно
	// зажигал.
	aoaCoast := b.coastAngleOfAttack(nav)
	align := b.ignitionAlignDelay(nav)
	// Признак «не годится» в двух строгостях.
	//
	// Строгая (stallOK=false) отвергает и жёсткое касание, и ЗАВИСАНИЕ:
	// погасить снижение в воздухе — не мягкая посадка, а повод падать
	// второй раз. Пока зависание считалось приемлемым, поиск честно
	// выбирал высоту, с которой ступень тормозила до нуля на шестистах
	// метрах и оттуда сваливалась к воде на тридцати м/с, не израсходовав
	// двухсот семидесяти тонн топлива.
	//
	// Мягкая (stallOK=true) — запасная: если строгого решения на лестнице
	// не нашлось (полоса допустимых высот у́же шага лестницы), лучше взять
	// самое низкое зависание, чем объявить посадку недостижимой.
	reject := func(h float64, stallOK bool) bool {
		p := b.predictLanding(nav, h, aoaCoast, align)
		if !p.Ran {
			// Прогноз не дошёл ни до чего за отведённые шаги: до земли ещё
			// далеко, значит и до розжига тоже — «рано», не «поздно».
			return false
		}
		if !p.Reached && h < nav.Altitude {
			// Высота розжига НИЖЕ текущей, но импульс так и не начался:
			// на разворот двигателями вперёд уходит больше, чем осталось
			// падать. Такая ступенька не «слишком ранняя» — она
			// неисполнимая, и принимать её нельзя.
			//
			// Пока она принималась, поиск объявлял достижимой посадку,
			// которой нет: замерено — на пустых баках возвращалась годная
			// высота розжига, расход выходил нулевым, и увод не объявлялся
			// вовсе.
			return true
		}
		if !p.Reached {
			return false
		}
		if p.Dry {
			// Посадка, сжигающая баки досуха, посадкой не является — это
			// отказ при любой высоте розжига.
			//
			// Прежде Dry считался признаком «зажгли рано» и отказом НЕ
			// был. При остатке топлива это верно, при нулевом — нет:
			// сухими оказываются все высоты сразу, поиск берёт самую
			// нижнюю ступеньку и объявляет посадку достижимой. Измерено:
			// на пустых баках возвращался розжиг на девятнадцати метрах с
			// признаком «достижимо», и увод не объявлялся.
			return true
		}
		if p.Stalled {
			return !stallOK
		}
		if p.Touchdown > landingTouchdownSpeed*ignitionSoftFactor {
			return true
		}

		// Запас по тяге на розжиге НЕ требуется, и это проверено.
		//
		// Соблазн понятен: лестница берёт самую нижнюю годную ступеньку, а
		// это ровно та, где потребная тяга почти равна располагаемой.
		// Требование оставить четверть тяги в запасе было опробовано и
		// отвергнуто замером: посадочный импульс тяжёлой ступени — это по
		// своей природе торможение на упоре, и доля потребной тяги падает
		// ниже трёх четвертей только километрах на двенадцати-четырнадцати,
		// где импульс становится вдвое дороже по топливу. Два требования
		// вместе не оставляли годных высот вовсе, поиск проваливался в
		// запасной выход и зажигал на тридцати километрах.
		//
		// Запас, который здесь действительно нужен, — топливный: см. ниже.

		// Запас по топливу — ПРОПОРЦИОНАЛЬНЫЙ расходу самого импульса, тот
		// же, которым план оценивает обеспеченность курса на башню
		// (landingPlanFuelMargin). Одна мера на оба места: иначе лестница
		// отвергает высоту, которую план считает обеспеченной, и наоборот.
		//
		// Прежде здесь вычитался boosterFuelReserveFraction·FuelReserve —
		// доля бюджета РАЗВОРОТНОГО импульса, та самая, которой разворот не
		// имеет права касаться. На посадочном участке разворот уже позади, и
		// то, что от бюджета осталось, и ЕСТЬ посадочный бюджет: вычитать
		// из него разворотный пол значит считать его дважды.
		//
		// Замерено, чего это стоило. На 81.6 км при остатке 182.3 т розжиг
		// на 3.4 км давал касание 3.0 м/с и расход 89.3 т — высота годная.
		// Она отвергалась, потому что 182.3 − 97.5 = 84.8 < 89.3: не хватало
		// четырёх с половиной тонн. Отвергались при этом ВСЕ высоты сразу,
		// а «ни одна не годится» читается как «мягкое касание недостижимо»
		// и даёт необратимый увод. Половина зёрен приходила к воде с
		// восемьюдесятью тоннами в баках, ни разу не включив посадочный
		// импульс.
		return p.FuelUsed*landingPlanFuelMargin > b.sensedFuelMass
	}

	top := nav.Altitude
	if top <= ignitionSearchFloor {
		return top, !reject(top, true)
	}

	// Поиск — лестница снизу вверх, а НЕ деление пополам.
	//
	// Деление пополам требует монотонности: «выше зажёг — мягче сел». Она
	// держалась, пока прогноз считал разворот бесплатным. Как только на
	// разворот отведено время, монотонность исчезает, и достижимость
	// становится ИНТЕРВАЛОМ: зажечь слишком низко — не хватит высоты на
	// торможение; зажечь слишком высоко — корпус разворачивается
	// двигателями вперёд на километровой скорости и теряет всё
	// аэродинамическое торможение, которым иначе гасил бы её даром
	// (площадь бортом — 900 м² против 114 м² у торца). Деление пополам на
	// таком признаке честно сходилось к ВЕРХНЕЙ границе интервала —
	// двадцать два километра и шесть g торможения там, где хватало
	// нескольких километров.
	//
	// Лестница идёт снизу и берёт ПЕРВУЮ подходящую высоту — то есть самый
	// поздний из физически допустимых розжигов, как и требуется.
	step := math.Pow(top/ignitionSearchFloor, 1/float64(ignitionSearchSteps))

	climb := func(stallOK bool) (float64, bool) {
		prev := 0.0
		for h := ignitionSearchFloor; ; h *= step {
			if h > top {
				h = top
			}
			if !reject(h, stallOK) {
				if prev <= 0 {
					// Годится первая же ступенька — уточнять ниже нечего.
					//
					// Раньше уточнение шло от нуля, и деление пополам
					// возвращало высоту НИЖЕ ignitionSearchFloor: прогноз
					// с такой высоты не успевает взвестись (на разворот
					// двигателями вперёд уходит больше, чем остаётся), в
					// reject это читается как «слишком рано» и принимается.
					// Замерено на быстром входе: поиск возвращал 19 метров,
					// то есть посадочный импульс не начинался вовсе.
					return h, true
				}
				// Уточнение между последней негодной ступенькой и этой.
				lo, hi := prev, h
				for i := 0; i < ignitionRefineSteps; i++ {
					mid := (lo + hi) / 2
					if reject(mid, stallOK) {
						lo = mid
					} else {
						hi = mid
					}
				}
				return hi, true
			}
			prev = h
			if h >= top {
				return top, false
			}
		}
	}

	if h, ok := climb(false); ok {
		return h, true
	}

	if h, ok := climb(true); ok {
		return h, true
	}

	// Ни одна высота не даёт мягкого касания. Зажигать всё равно надо —
	// тормозить чем есть лучше, чем не тормозить, — но это же состояние и
	// есть повод для увода (см. landingAbortReason).
	return top, false
}

// ignitionSoftFactor — во сколько раз прогнозируемая скорость касания может
// превышать целевую и всё ещё считаться мягкой посадкой при поиске высоты
// розжига.
//
// Запас нужен потому, что прогноз огрублён (полусекундный шаг, только
// вертикальный канал, ориентация взята постоянной): требовать от него
// попадания в саму целевую скорость значило бы принимать решение по
// точности, которой у него нет. Тройка — тот масштаб, на котором грубость
// прогноза уже не решает, а запас ещё не съедает поздний розжиг.
const ignitionSoftFactor = 3.0
