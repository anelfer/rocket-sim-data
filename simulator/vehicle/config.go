package vehicle

import (
	"fmt"
	"math"

	"rocketTelemetrySim/simulator/physics"
)

// -----------------------------------------------------------------------------
// Конфигурация ракеты-носителя.
//
// Все характеристики собраны в одном месте и связаны между собой формулами,
// а не разбросаны магическими числами по условиям смены фаз. Раньше, например,
// в проверке MECO стоял литерал 523454.0 — это масса топлива первой ступени
// из конструктора; при изменении массы ракеты логика молча ломалась.
// -----------------------------------------------------------------------------

// StageConfig — параметры одной ступени.
type StageConfig struct {
	Name string

	DryMass  float64 // сухая масса ступени, кг
	FuelMass float64 // масса топлива, кг

	EngineCount   float64 // число двигателей
	VacuumThrust  float64 // тяга одного двигателя в вакууме, Н
	SeaLevelThust float64 // тяга одного двигателя на уровне моря, Н
	VacuumISP     float64 // удельный импульс в вакууме, с
	SeaLevelISP   float64 // удельный импульс на уровне моря, с

	// EngineMass — сухая масса одного двигателя, кг. Двигатели — тяжёлая,
	// сосредоточенная у среза сопел масса: для центра масс и момента
	// инерции их нельзя размазывать по длине ступени вместе с баками.
	// Оценочная величина, как и другие калибровки в проекте.
	EngineMass float64

	// MinThrottle — минимальный уровень дросселирования. Для Merlin 1D
	// это примерно 40 %: спуститься до 0.1 % от номинала, как позволяла
	// прежняя модель (MinThrust = 1000 Н при MaxThrust = 975 кН), нельзя.
	MinThrottle float64

	// FuelReserve — остаток топлива, который нельзя расходовать
	// (для возврата и посадки первой ступени), кг.
	FuelReserve float64

	// MixtureRatio — проектное соотношение компонентов при заправке.
	// Определяет, как масса топлива делится между баками горючего
	// и окислителя.
	MixtureRatio float64

	// TankPressure — поддерживаемое давление наддува баков, Па.
	FuelTankPressure float64
	OxTankPressure   float64

	// PressurantMass — запас газа наддува на бак, кг.
	FuelPressurantMass float64
	OxPressurantMass   float64

	// TankHeight — высота баков, м.
	FuelTankHeight float64
	OxTankHeight   float64
}

// Config — конфигурация носителя целиком.
type Config struct {
	Name string

	FirstStage  StageConfig
	SecondStage StageConfig

	// PayloadMass — масса полезной нагрузки, кг.
	//
	// Двенадцать тонн — это то, что модель выводит на орбиту 400 км с
	// наклонением 51.6° при программе тангажа, заданной таблицей. Реальный
	// носитель этого класса поднимает больше: его программа выведения
	// оптимизирована численно, а здесь профиль подобран вручную, и потери
	// на неоптимальность траектории выше.
	PayloadMass float64

	// FairingMass — масса головного обтекателя, кг.
	FairingMass float64

	// FairingJettisonAltitude — высота сброса обтекателя, м.
	FairingJettisonAltitude float64

	// Diameter — диаметр корпуса, м (для площади миделя).
	Diameter float64

	// EngineRingRadius — радиус кольца двигателей, м.
	EngineRingRadius float64

	// FirstStageLength — длина первой ступени, м. Нужна для расчёта моментов
	// инерции и аэродинамических моментов при неуправляемом входе.
	FirstStageLength float64

	// RCSMoment — располагаемый момент двигателей ориентации, Н·м.
	//
	// Величина конструктивная: тяга блока умноженная на плечо. У среднего
	// носителя это единицы килоньютон-метров, у сверхтяжёлого корабля —
	// сотни: развернуть триста тонн за разумное время меньшим моментом
	// невозможно, и с прежним общим значением корабль просто кувыркался,
	// выдавая тормозной импульс куда попало.
	RCSMoment float64

	// RCSPropellantMass — бюджет топлива двигателей ориентации на ступень, кг.
	//
	// РСУ не бесплатны: у каждого блока свой запас рабочего тела, и он
	// расходуется, пока двигатели ориентации молотят на пассивном участке.
	// Истощение бюджета — реальный отказ: ступень теряет ориентацию так же,
	// как и настоящий аппарат, оставшийся без рабочего тела.
	RCSPropellantMass float64

	// RCSPropellantFlow — расход рабочего тела при полном располагаемом
	// моменте (RCSMoment), кг/с. При частичном моменте расход пропорционален
	// доле от располагаемого.
	RCSPropellantFlow float64

	// Flaps сообщает, что верхняя ступень несёт аэродинамические плавники
	// и рассчитана на возвращение в атмосферу.
	Flaps bool

	// BoosterReturn сообщает, что первая ступень несёт решётчатые рули
	// и возвращается к площадке (RTLS) вместо пассивного баллистического
	// падения. Опор и перехвата вышкой нет — посадка мягкая, на воду,
	// и без опор бустер после касания заваливается и разрушается.
	BoosterReturn bool

	// TotalLength — длина носителя в сборе, м. В физике не участвует: нужна
	// развёртке, чтобы отсеки верхней ступени сошлись с реальным габаритом.
	// Ноль означает, что длину верхней ступени придётся оценить по бакам.
	TotalLength float64

	// LaunchLatitude, LaunchLongitude — координаты стартового комплекса.
	LaunchLatitude  float64
	LaunchLongitude float64

	// LaunchPadAzimuth — азимут, по которому ориентировано пусковое устройство,
	// градусы от севера. Стартовое сооружение стоит неподвижно, а азимут пуска
	// зависит от целевого наклонения, поэтому после отрыва носитель
	// разворачивается вокруг продольной оси на разницу между этими азимутами.
	// Именно этот манёвр и называется ролл-программой.
	LaunchPadAzimuth float64

	// TargetOrbitAltitude — целевая высота круговой орбиты, м.
	TargetOrbitAltitude float64

	// TargetPeriapsisAltitude — целевая высота перицентра, м.
	//
	// Ноль означает «как апоцентр», то есть круговую орбиту: так ведут себя
	// все конфигурации, которые о задании ничего не знают. Отрицательная
	// величина означает трансатмосферную траекторию — перицентр внутри
	// атмосферы, возвращение без тормозного импульса.
	TargetPeriapsisAltitude float64

	// TargetInclination — целевое наклонение орбиты, градусы.
	TargetInclination float64

	// MECOVelocity — горизонтальная скорость, при которой выключается
	// первая ступень, м/с.
	MECOVelocity float64

	// MECOMinAltitude — минимальная высота выключения первой ступени, м.
	MECOMinAltitude float64

	// FirstStagePostMaxQThrottle caps the ascent command after Max Q.
	// Zero selects the guidance system's default limit.
	FirstStagePostMaxQThrottle float64

	// StageSeparationDelay — пауза между MECO и запуском второй ступени, с.
	StageSeparationDelay float64

	// PitchProgramStretch — растяжение программы тангажа по высоте.
	//
	// Единица соответствует носителю со стартовой тяговооружённостью около
	// 1.4 и обычным для среднего класса темпом набора высоты. Более тяжёлому
	// носителю, который на той же высоте идёт медленнее, программу надо
	// растягивать, иначе он ляжет в горизонт раньше, чем разгонится,
	// и пойдёт под большим углом атаки.
	PitchProgramStretch float64

	// BoosterTargetApoapsis — плановая высота апоцентра дуги разворота
	// (боостбэка), м. Ноль означает «не ограничивать» (годится для
	// носителей без активного возврата, где поле не используется).
	//
	// Разворотный импульс гасит горизонтальный снос, но сам по себе не
	// обязан гасить и вертикальную скорость — тягу вдоль вертикали
	// исторически не считали нужной (см. booster.go, boostbackAccelCommand).
	// На практике это означает, что апоцентр целиком определяется тем,
	// сколько вертикальной скорости у бустера осталось на момент, когда
	// разворотный импульс решит выключиться, — величина, которая зависит
	// от продолжительности этого импульса, а не управляется им. Реальный
	// Super Heavy, наоборот, гасит импульсом ОБЕ составляющие: по записям
	// пусков (IFT-14) апоцентр бустера — порядка 95 км. Это поле — плановая
	// высота именно такого, физически обоснованного апоцентра; бортовой
	// компьютер расходует на его достижение тот же бюджет тяги, что и на
	// горизонтальную коррекцию (см. boostbackVerticalAccelCommand).
	//
	// Известное расхождение: плановая продолжительность всего разворотного
	// импульса (boostbackTotalDuration, booster.go — по числу камер и их
	// работе, тоже по записям реальных пусков) — около тридцати секунд.
	// Этого времени боевому бюджету тяги (33→13→3 камеры) не хватает, чтобы
	// одновременно догасить вертикальную скорость до цели этого поля —
	// апоцентр в текущей модели выходит порядка 105 км, а не 95. Приоритет
	// (сознательный выбор) — за продолжительностью манёвра, она ближе к
	// первичным данным (хронометраж), чем оценка апоцентра по видео; поле
	// оставлено как плановая цель, а не как гарантированный результат.
	BoosterTargetApoapsis float64

	// MaxGimbalDegrees — предельное отклонение камер от оси, градусы. Ноль
	// означает «использовать общий по умолчанию» (см. DefaultAttitudeControl,
	// пять градусов — паспортная величина для двигателей типа Merlin).
	// У Raptor (Starship, обе ступени) привод качания заметно шире — около
	// пятнадцати градусов, — и общий default его занижал бы.
	MaxGimbalDegrees float64
}

// CrossSectionArea возвращает площадь миделя, м².
func (c Config) CrossSectionArea() float64 {
	r := c.Diameter / 2
	return math.Pi * r * r
}

// LiftoffMass возвращает стартовую массу, кг.
func (c Config) LiftoffMass() float64 {
	return c.FirstStage.DryMass + c.FirstStage.FuelMass +
		c.SecondStage.DryMass + c.SecondStage.FuelMass +
		c.PayloadMass + c.FairingMass
}

// FirstStageDryMass возвращает сухую массу, которую «везёт» первая ступень:
// собственная конструкция плюс вся вторая ступень с топливом, нагрузкой
// и обтекателем.
func (c Config) FirstStageDryMass() float64 {
	return c.FirstStage.DryMass +
		c.SecondStage.DryMass + c.SecondStage.FuelMass +
		c.PayloadMass + c.FairingMass
}

// SecondStageDryMass возвращает сухую массу связки «вторая ступень + нагрузка».
func (c Config) SecondStageDryMass() float64 {
	return c.SecondStage.DryMass + c.PayloadMass + c.FairingMass
}

// Falcon9Config возвращает конфигурацию, приближённую к Falcon 9 Block 5.
func Falcon9Config() Config {
	return Config{
		Name: "Falcon 9 Block 5",

		FirstStage: StageConfig{
			Name:          "Stage 1 (9 × Merlin 1D)",
			DryMass:       25600,
			FuelMass:      411000,
			EngineCount:   9,
			VacuumThrust:  934000,
			SeaLevelThust: 845000,
			VacuumISP:     311,
			SeaLevelISP:   282,
			EngineMass:    470,
			MinThrottle:   0.40,
			FuelReserve:   18000,

			MixtureRatio:       2.34,
			FuelTankPressure:   3.0e5,
			OxTankPressure:     3.4e5,
			FuelPressurantMass: 30,
			OxPressurantMass:   75,
			FuelTankHeight:     13.5,
			OxTankHeight:       25.0,
		},

		SecondStage: StageConfig{
			Name:          "Stage 2 (1 × Merlin 1D Vacuum)",
			DryMass:       4000,
			FuelMass:      107500,
			EngineCount:   1,
			VacuumThrust:  981000,
			SeaLevelThust: 981000, // вакуумный двигатель, противодавления нет
			VacuumISP:     348,
			SeaLevelISP:   348,
			EngineMass:    470,
			MinThrottle:   0.39,
			FuelReserve:   0,

			MixtureRatio:       2.34,
			FuelTankPressure:   3.0e5,
			OxTankPressure:     3.4e5,
			FuelPressurantMass: 12,
			OxPressurantMass:   28,
			FuelTankHeight:     5.5,
			OxTankHeight:       9.0,
		},

		PayloadMass:             12000,
		FairingMass:             1900,
		FairingJettisonAltitude: 110000,

		RCSMoment: 4000,

		// Холодный газ (азот), Isp≈65 с: восемь блоков по 200 Н дают
		// 1600 Н суммарной тяги при полном разбросе, 1600/(65·9.80665) ≈
		// 2.5 кг/с. Бюджет — порядок типичного баллона высокого давления
		// такого класса, оценочно.
		RCSPropellantMass: 100,
		RCSPropellantFlow: 2.5,

		Diameter:         3.66,
		EngineRingRadius: 1.30,
		FirstStageLength: 42.6,
		TotalLength:      70.0,

		LaunchLatitude:   45.9647, // Байконур
		LaunchLongitude:  63.3050,
		LaunchPadAzimuth: 90, // пусковое устройство ориентировано на восток

		TargetOrbitAltitude: 400000,
		TargetInclination:   51.6,

		MECOVelocity:         2350,
		MECOMinAltitude:      60000,
		StageSeparationDelay: 4.0,
	}
}

// BuildFirstStageEngines собирает блок двигателей первой ступени:
// один центральный и восемь по кольцу (компоновка Octaweb).
func BuildFirstStageEngines(cfg Config, ambientTempK float64) []Engine {
	stage := cfg.FirstStage
	count := int(stage.EngineCount)
	engines := make([]Engine, count)

	ringCount := count - 1
	for i := 0; i < count; i++ {
		thermal := DefaultEngineThermalConfig()

		e := Engine{
			ID:        fmt.Sprintf("S1-%d", i+1),
			MaxThrust: stage.SeaLevelThust,
			MinThrust: stage.SeaLevelThust * stage.MinThrottle,
			Thrust:    stage.SeaLevelThust,
			VacIsp:    stage.VacuumISP,
			SeaIsp:    stage.SeaLevelISP,
			ISP:       stage.SeaLevelISP,
			Running:   true,
			Thermal:   thermal,
		}

		if i == 0 {
			// Центральный двигатель.
			e.AngleRad = 0
			e.Radius = 0
		} else {
			e.AngleRad = 2 * math.Pi * float64(i-1) / float64(ringCount)
			e.Radius = cfg.EngineRingRadius
		}

		e.SetTemperatures(ambientTempK)
		engines[i] = e
	}
	return engines
}

// BuildSecondStageEngine собирает двигатель второй ступени.
// Тепловое состояние задаётся заново: после разделения это физически другой
// двигатель, и переносить на него прогрев первой ступени неправильно.
// BuildSecondStageEngine собирает набор двигателей второй ступени.
//
// Число двигателей берётся из конфигурации носителя: у среднего класса он один,
// у сверхтяжёлого — шесть. Прежде здесь всегда создавался ровно один двигатель,
// и суммарная тяга второй ступени в телеметрии оказывалась вшестеро меньше
// фактической.
func BuildSecondStageEngine(cfg Config, ambientTempK float64) []Engine {
	stage := cfg.SecondStage

	thermal := DefaultEngineThermalConfig()
	// У вакуумного сопла степень расширения намного выше, газ на срезе холоднее.
	thermal.ExitPressureRatio = 0.0004
	thermal.ExternalArea = 9.0 // большое сопло с радиационным охлаждением

	total := int(stage.EngineCount)
	if total < 1 {
		total = 1
	}

	// Идентификаторы обязаны совпадать с теми, что раздаёт двигательная
	// установка (PropulsionSystem.addEngineGroup), а не просто идти подряд.
	// У методановой ступени это не сквозная нумерация: основная группа —
	// "S2-1"…"S2-3", вакуумная — "S2-V1"…"S2-V3". Раньше здесь всегда были
	// "S2-1"…"S2-6", и телеметрия трёх вакуумных камер либо синхронизировалась
	// по чужому имени (индексом, а не ID), либо не находила себе камеры вовсе —
	// в счётчике проходили несуществующие "S2-4", "S2-5", "S2-6".
	primary := total
	var groups []EngineGroup
	if IsMethalox(cfg) {
		primary = SecondStagePrimaryCount(cfg)
		groups = SecondStageGroups(cfg)
	}

	type slot struct {
		suffix string
		index  int
	}
	slots := make([]slot, 0, total)
	for i := 0; i < primary; i++ {
		slots = append(slots, slot{"", i})
	}
	for _, g := range groups {
		for i := 0; i < g.Count; i++ {
			slots = append(slots, slot{g.Suffix, i})
		}
	}

	engines := make([]Engine, len(slots))
	for idx, sl := range slots {
		e := Engine{
			ID:        fmt.Sprintf("S2-%s%d", sl.suffix, sl.index+1),
			MaxThrust: stage.VacuumThrust,
			MinThrust: stage.VacuumThrust * stage.MinThrottle,
			Thrust:    stage.VacuumThrust,
			VacIsp:    stage.VacuumISP,
			SeaIsp:    stage.SeaLevelISP,
			ISP:       stage.VacuumISP,
			Running:   true,
			Thermal:   thermal,
		}
		if len(slots) > 1 {
			// Двигатели расставлены по кольцу вокруг оси.
			e.AngleRad = 2 * math.Pi * float64(idx) / float64(len(slots))
			e.Radius = cfg.EngineRingRadius * 0.5
		}
		e.SetTemperatures(ambientTempK)
		engines[idx] = e
	}
	return engines
}

// InitialRoll возвращает крен на стартовом столе относительно плоскости
// выведения, градусы.
//
// Пусковое устройство ориентировано жёстко, а азимут пуска определяется целевым
// наклонением. Разница между ними и есть угол, на который носитель должен
// довернуться вокруг продольной оси после отрыва.
func (c Config) InitialRoll() float64 {
	launchAzimuth, _ := physics.LaunchAzimuthForInclination(
		c.LaunchLatitude, c.TargetInclination, true,
	)
	return physics.ShortestAngle(c.LaunchPadAzimuth - launchAzimuth)
}

// ThrustAtAltitude возвращает тягу одного двигателя ступени с поправкой
// на противодавление.
//
//	F(h) = F_вак − (F_вак − F_мор) · p(h)/p₀
//
// Зависимость от давления, а не косинусная интерполяция по высоте до 50 км,
// как было раньше.
func ThrustAtAltitude(stage StageConfig, ambientPressure float64) float64 {
	const seaLevelPressure = 101325.0
	ratio := physics.Clamp(ambientPressure/seaLevelPressure, 0, 1)
	return stage.VacuumThrust - (stage.VacuumThrust-stage.SeaLevelThust)*ratio
}

// StarshipConfig возвращает конфигурацию сверхтяжёлого носителя.
//
// Масштаб здесь другой во всём: стартовая масса впятеро больше, тяга вдесятеро,
// диаметр девять метров против трёх с половиной. Тридцать три двигателя на
// первой ступени и шесть на второй, причём вторая ступень несёт двигатели двух
// типов — три с атмосферными соплами и три с вакуумными.
//
// Числа соответствуют третьей версии носителя (2026): высота 124.4 м,
// стартовая масса около 5300 т, двигатели третьего поколения с давлением
// в камере 350 бар. Открытые источники расходятся между собой: стартовую
// массу называют и 5250, и 5300 т, суммарную тягу — от 80.8 до 90.6 МН,
// запас топлива первой ступени — от 3400 до 4050 т. Здесь взят внутренне
// согласованный набор: тяга и удельный импульс считаются моделью из
// давления, геометрии сопла и расхода, а не задаются отдельно, поэтому
// подгонять их под конкретную публикацию бессмысленно.
//
// Обе ступени рассчитаны на возврат; первая ступень после разделения активно
// возвращается к площадке (simulator/booster.go) на резерве, заложенном
// ниже (FuelReserve) — вторая садится не моделируется и несёт тот же резерв
// нерастраченным.
func StarshipConfig() Config {
	return Config{
		Name: "Starship / Super Heavy",

		FirstStage: StageConfig{
			Name:    "Super Heavy (33 × Raptor 3)",
			DryMass: 275000,

			// Опубликованная SpaceX вместимость баков Super Heavy V3.
			// Номинальный сценарий использует полную заправку.
			FuelMass:    3650000,
			EngineCount: 33,

			// Паспортные величины сверены с установившимся режимом модели:
			// у земли двигатель даёт 2.56 МН при удельном импульсе 321 с,
			// в вакууме — 2.70 МН при 344 с. Публикуемые для третьего
			// поколения 280 тс и 350 с относятся к вакууму и отличаются
			// от расчёта на пару процентов.
			VacuumThrust:  2700000,
			SeaLevelThust: 2560000,
			VacuumISP:     344,
			SeaLevelISP:   321,
			EngineMass:    1600,
			MinThrottle:   0.40,

			// Резерв на возврат: разворотный импульс, торможение при входе
			// и посадочный импульс. При полной заправке на подъём остаётся
			// примерно три тысячи тонн. Резерв включает запас на увод.
			//
			// Шестьсот тонн (прежнее значение) по формуле Циолковского
			// давали от силы ~900 м/с характеристической скорости, тогда
			// как отделение происходит на скорости порядка 1750-1800 м/с,
			// а модель не даёт заметной аэродинамической помощи в развороте:
			// бустер идёт носом по потоку, а не боком, как корабль на входе.
			// Разворотного импульса на этом бюджете не хватало даже на то,
			// чтобы догасить снос до нуля — топливо кончалось раньше, чем
			// проекция скорости на исходное направление успевала перейти
			// через ноль (см. updatePhase, booster.go), апогей выходил
			// вдвое ниже наблюдаемого на записях реальных пусков (95-96 км).
			// Девятьсот тонн — по той же формуле около 1500-1600 м/с —
			// хватает и на полный разворот с запасом, и на апогей того же
			// порядка, что и на видео.
			// Замер (39 полных миссий, пять заправок) показал, что резерв
			// в девятьсот тонн завышен примерно на двести пятьдесят:
			// разворотный импульс тратит 476–483 т, посадочный около
			// девяноста, а 325–332 т доезжают до воды нетронутыми — их
			// поднимают на всю высоту выведения и потом тормозят на спуске
			// без всякой пользы.
			//
			// НО СНИЖЕНИЕ ОТЛОЖЕНО, и вот почему. При 3450 т разворотный
			// импульс прицеливается ЛУЧШЕ (промах на его завершении
			// 158–228 м против 928 м), однако промах затем РАСТЁТ по ходу
			// пассивного участка до 1.5–1.9 км, тогда как при 3700 т он,
			// наоборот, сходится к 290–430 м. Причина не в заправке: на
			// пассивном участке нет бокового наведения вовсе, корпус лишь
			// держит тормозную ориентацию, а фактический угол атаки
			// расходится с командным (38° против 90°). Чем легче ступень,
			// тем ниже её баллистический коэффициент и тем сильнее это
			// расхождение искажает траекторию. Снимать резерв имеет смысл
			// только после того, как на пассивном участке появится
			// коррекция промаха.
			//
			// Шестьсот пятьдесят — минимум, при котором ещё соблюдается
			// резерв на увод (boosterFuelReserveFraction, 15 % бюджета):
			// при шестистах ступень заканчивает с 66–81 т против
			// требуемых 90 на всех зёрнах, при пятистах пятидесяти — с
			// 44–46 против 82.
			//
			// Снятие этих тонн выгодно трижды, и все три эффекта измерены:
			// скорость разделения растёт с 1288 до 1454 м/с (те же 2800 т
			// разгоняют более лёгкую ракету); сам разворотный импульс
			// дешевеет с 483 до 463 т; масса прибытия падает с 692 до
			// 461 т, а скорость на розжиге — с 244 до 131 м/с.
			//
			// Альтернатива «сжечь излишек в развороте» проверена и
			// отвергнута: прогон с надбавкой в тридцать секунд дал числа,
			// совпадающие с исходными до последнего знака. Манёвр
			// заканчивается не по плановому времени, а по достижении цели
			// (shutdownByMiss), и заставить его жечь дольше значило бы
			// тратить топливо без нужды траектории.
			// Резерв на возврат (остаток топлива к моменту горячего разделения):
			// разворотный импульс, аэродинамический спуск и посадочный импульс.
			// При заправке 3650 т ступень расходует на выведении ~3170 т и
			// отделяется на скорости ~1620–1650 м/с с ~13 % остатка (~480 т):
			// около 385–395 т уходит на переворот и разворотный импульс к башне,
			// на пассивный участок ступень выходит с массой ~360–365 т, гасит
			// основную скорость атмосферой и решётчатыми рулями, сжигает ~50–55 т
			// в посадочном импульсе (13→5→3 центральных камеры) и приходит в
			// руки Mechazilla с сухой массой 275 т и ~25–35 т гарантийного запаса
			// в расходных баках (TWR трёх центральных камер на 40 % Pc < 1).
			FuelReserve: 480000,

			MixtureRatio:       3.6,
			FuelTankPressure:   3.5e5,
			OxTankPressure:     3.8e5,
			FuelPressurantMass: 2600,
			OxPressurantMass:   5200,
			FuelTankHeight:     20.0,
			OxTankHeight:       32.0,
		},

		SecondStage: StageConfig{
			Name: "Starship (3 × Raptor 3 + 3 × Raptor Vacuum)",

			// Вторая ступень Starship V3 (~1565 т заправки при сухой массе 100 т).
			DryMass:     100000,
			FuelMass:    1565000,
			EngineCount: 6,

			// Три двигателя с атмосферным соплом и три с вакуумным.
			// Паспортные величины здесь усреднены по шести двигателям:
			// модель считает каждый отдельно, по своей геометрии сопла.
			VacuumThrust:  2820000,
			SeaLevelThust: 2560000,
			VacuumISP:     358,
			SeaLevelISP:   321,
			EngineMass:    1600,
			MinThrottle:   0.40,
			FuelReserve:   0,

			MixtureRatio:       3.6,
			FuelTankPressure:   3.5e5,
			OxTankPressure:     3.8e5,
			FuelPressurantMass: 1400,
			OxPressurantMass:   2800,
			FuelTankHeight:     14.0,
			OxTankHeight:       21.0,
		},

		// Возвращаемая полезная нагрузка внутри корабля (в сценариях возврата и
		// посадки корабля на Землю остаётся на борту до касания), обтекателя как
		// отдельного сбрасываемого элемента нет: створки открываются и закрываются.
		PayloadMass:             35000,
		FairingMass:             0,
		FairingJettisonAltitude: 1e9, // сброса не происходит

		Flaps:     true,
		RCSMoment: 2.5e5,

		// Бустер возвращается к площадке старта (LaunchLatitude/Longitude
		// ниже — Stage 4.11/4.12: LandingTargetPosition = LaunchPosition)
		// и садится там же — без вышки и без опор, мягко на воду.
		BoosterReturn: true,

		// Горячий газ (пары метан/кислород из наддува баков), Isp заметно
		// выше азотного. Открытой раскладки на блоки для этого носителя нет —
		// расход и бюджет масштабированы от Falcon 9 пропорционально росту
		// располагаемого момента, оценочно.
		RCSPropellantMass: 3600,
		RCSPropellantFlow: 6,

		Diameter:         9.0,
		EngineRingRadius: 3.6,
		FirstStageLength: 72.3,  // третий блок выше прежнего на метр с лишним
		TotalLength:      124.4, // самая высокая ракета из летавших

		LaunchLatitude:   25.997, // Бока-Чика
		LaunchLongitude:  -97.155,
		LaunchPadAzimuth: 95,

		TargetOrbitAltitude: 400000,
		TargetInclination:   30.0,

		MECOVelocity:         2300,
		MECOMinAltitude:      62000,
		StageSeparationDelay: 2.0,
		// Post-Max-Q valve command calibrated against Flight 15's ascent duration
		// with the published V3 tank capacity and the simulated return reserve.
		FirstStagePostMaxQThrottle: 0.58,

		// Стартовая тяговооружённость около 1.45 против 1.38 у среднего
		// носителя, но масса впятеро больше и разгон идёт положе: программу
		// приходится растягивать почти вдвое.
		PitchProgramStretch: 1.9,

		// Плановый ориентир апогея дуги возврата для формирования вертикального канала бустбэка.
		BoosterTargetApoapsis: 103000,

		// Raptor: привод качания камер — около пятнадцати градусов от оси.
		MaxGimbalDegrees: 15,
	}
}

// PeriapsisTarget возвращает целевую высоту перицентра.
//
// Незаданное значение означает круговую орбиту: перицентр совпадает
// с апоцентром.
func (c Config) PeriapsisTarget() float64 {
	if c.TargetPeriapsisAltitude == 0 {
		return c.TargetOrbitAltitude
	}
	return c.TargetPeriapsisAltitude
}

// Suborbital сообщает, что задание не предполагает замкнутой орбиты:
// перицентр лежит в плотных слоях, и корабль вернётся сам.
func (c Config) Suborbital() bool {
	return c.PeriapsisTarget() < atmosphereInterface
}
