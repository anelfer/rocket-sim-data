package simulator

import (
	"log"
	"math"

	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

// -----------------------------------------------------------------------------
// Башня-ловушка.
//
// До сих пор цель возврата бустера была ТОЧКОЙ НА ЗЕМЛЕ: наведение целилось в
// координаты стартового комплекса, а успехом считалось касание поверхности с
// малой скоростью. Настоящая же цель Super Heavy — не земля: ступень обязана
// прийти в ПРОСВЕТ МЕЖДУ РУКАМИ башни на высоте нескольких десятков метров над
// стартовым столом, с подходящими скоростью и ориентацией, и быть пойманной.
// Разница не косметическая: горизонтальный промах, безобидный для посадки на
// опоры, здесь означает удар о руку или о ферму, а «мягкое касание» на нулевой
// высоте означает, что ступень пролетела мимо зоны захвата насквозь.
//
// Здесь описана геометрия башни и зона захвата, и считается промах ОТНОСИТЕЛЬНО
// ЦЕНТРА ЭТОЙ ЗОНЫ, а не относительно основания башни.
//
// Терминальное наведение целится в неподвижный номинальный центр, а наземный
// контур в последние метры подводит ограниченную по ходу и динамике каретку к
// прогнозируемой точке прохода. Поэтому ни одна сторона не получает права
// телепортировать цель вслед за собственной ошибкой.
// -----------------------------------------------------------------------------

// CatchTower — башня-ловушка (Mechazilla) и её зона захвата.
//
// Система координат башни, в которой считается всё остальное:
//
//	X — вдоль рук, от фермы наружу (к центру захвата);
//	Y — поперёк рук, то есть ПОПЕРЁК ПРОСВЕТА между ними;
//	Z — вверх от грунта у основания фермы.
//
// Разделение на «вдоль» и «поперёк» — не украшение. Допуск вдоль рук велик:
// руки длинные, и точка подхвата вдоль них смещается почти безнаказанно.
// Допуск поперёк — это половина просвета минус радиус корпуса, полтора-два
// метра: мимо него ступень бьётся о руку.
type CatchTower struct {
	// Pad — центр стартового стола. Он же точка прицеливания возврата
	// (launchTarget): центр зоны захвата стоит РОВНО НАД ним, поэтому
	// горизонтальная цель наведения не меняется, а вертикальная появляется.
	Pad physics.Geodetic `json:"pad"`

	// ArmAzimuth — азимут оси «ферма → просвет», градусы от севера к востоку.
	// Совпадает с азимутом пуска: бустер возвращается с того же направления,
	// куда уходил, и потому приходит ВДОЛЬ рук, а не поперёк.
	ArmAzimuth float64 `json:"armAzimuth"`

	// ArmReach — вынос центра захвата от оси фермы, м. Ферма стоит рядом со
	// столом, а не над ним.
	ArmReach float64 `json:"armReach"`

	TowerHeight float64 `json:"towerHeight"` // полная высота решётчатой фермы, м
	TowerWidth  float64 `json:"towerWidth"`  // сторона фермы в плане, м
	TowerBays   int     `json:"towerBays"`   // число секций фермы

	TableHeight float64 `json:"tableHeight"` // высота стартового стола, м
	TableRadius float64 `json:"tableRadius"` // радиус стола, м

	ArmLength    float64 `json:"armLength"`    // длина руки, м
	ArmGap       float64 `json:"armGap"`       // просвет между руками, м
	ArmThickness float64 `json:"armThickness"` // толщина руки по вертикали, м
	ArmWidth     float64 `json:"armWidth"`     // ширина руки в плане, м
	// ArmTrack* describe the small lateral trim of the moving catch carriage.
	// Public SpaceX material confirms active vehicle tracking, but does not
	// publish travel, speed or acceleration; these remain explicit simulator
	// assumptions rather than hidden catch tolerances.
	ArmTrackRange float64 `json:"armTrackRange"`
	ArmTrackSpeed float64 `json:"armTrackSpeed"`
	ArmTrackAccel float64 `json:"armTrackAccel"`
	ArmOpenGap    float64 `json:"armOpenGap"`
	ArmCloseSpeed float64 `json:"armCloseSpeed"`

	// ArmHeight — высота рук над грунтом, м. На этом уровне руки смыкаются
	// вокруг корпуса, и на нём же они рисуются.
	ArmHeight float64 `json:"armHeight"`

	// CatchHeight — высота ОПОРНОЙ ТОЧКИ корпуса (среза сопел, от которого
	// отсчитывается высота в телеметрии) в момент захвата, м. Именно её
	// пересечение и есть момент истины: горизонтальная ошибка снимается
	// здесь, а не после падения или заваливания корпуса.
	//
	// Она заметно НИЖЕ рук, и это не описка: ступень висит на цапфах под
	// решётчатыми рулями, то есть почти у самого верха корпуса, а срез
	// сопел при этом оказывается на три десятка метров над столом. Мерить
	// проход зоны по высоте рук значило бы сравнивать высоту корпуса с
	// высотой точки, в которой корпуса нет.
	CatchHeight float64 `json:"catchHeight"`

	// LugHeight — высота цапф над срезом сопел, м.
	LugHeight float64 `json:"lugHeight"`

	// Коридор захвата: допуски по осям башни, м.
	CorridorAlong  float64 `json:"corridorAlong"`
	CorridorAcross float64 `json:"corridorAcross"`
	CatchWindow    float64 `json:"catchWindow"` // полувысота окна захвата, м

	// Допуски на состояние в момент захвата.
	MaxVertical    float64 `json:"maxVertical"`    // скорость снижения, м/с
	MaxHorizontal  float64 `json:"maxHorizontal"`  // боковая скорость, м/с
	MaxTilt        float64 `json:"maxTilt"`        // наклон корпуса, град
	MaxAngularRate float64 `json:"maxAngularRate"` // угловая скорость, град/с

	// BodyRadius — радиус корпуса, который надо провести между руками.
	// Хранится здесь, а не берётся из конфигурации на месте: зона захвата
	// без него не определена, а сцене нужна та же величина.
	BodyRadius float64 `json:"bodyRadius"`

	// Орты и основание в ECEF считаются один раз при постройке: площадка
	// не движется, а раскладывать положение по осям башни приходится
	// каждый такт посадочного участка.
	along, across, up physics.Vec3
	base              physics.Vec3
}

// Геометрия башни Starbase, округлённая до целых метров.
//
// Числа не выдуманы: ферма — 146 м на девяти секциях со стороной около
// двенадцати; стартовый стол — двадцатиметровая тумба; руки — сорокапятиметровые
// балки с просветом, в который девятиметровый корпус проходит с зазором около
// двух с половиной метров на сторону. Высота захвата взята по точкам подхвата
// на уровне решётчатых рулей: пойманная ступень висит срезом сопел заметно выше
// стола, а не стоит на нём.
const (
	catchTowerHeight   = 146.0
	catchTowerWidth    = 12.0
	catchTowerBays     = 9
	catchTableHeight   = 20.0
	catchTableRadius   = 18.0
	catchArmLength     = 45.0
	catchArmGap        = 11.4
	catchArmThickness  = 3.0
	catchArmWidth      = 4.0
	catchArmReach      = 40.0
	catchArmHeight     = 96.0
	catchArmTrackRange = 5.0
	catchArmTrackSpeed = 2.0
	catchArmTrackAccel = 1.0
	catchArmOpenGap    = 48.0
	catchArmCloseSpeed = 8.4

	// catchLugFraction — где по длине корпуса стоят цапфы: под решётчатыми
	// рулями, у самого верха ступени.
	catchLugFraction = 0.93
)

// Допуски захвата.
//
// Поперечный — половина просвета минус радиус корпуса, и ещё полметра на то,
// чтобы руки успели сомкнуться: пройти в притык и быть пойманным — разные
// события. Продольный — свободный ход точки подхвата вдоль рук. Скорости и
// углы — те же порядки, что у стыковки: подходить к неподвижной конструкции
// быстрее нескольких метров в секунду не во что.
const (
	catchCorridorAlong  = 6.0
	catchCorridorAcross = 1.15
	catchWindowHalf     = 5.0
	catchMaxVertical    = 3.0
	catchMaxHorizontal  = 2.0
	catchMaxTilt        = 5.0
	catchMaxAngularRate = 3.0
)

// CatchTowerFor — та же башня для внешних вызывающих (REST отдаёт геометрию
// сцене один раз, а не двадцать раз в секунду в каждом кадре).
func CatchTowerFor(cfg vehicle.Config) CatchTower { return newCatchTower(cfg) }

// newCatchTower строит башню для площадки из конфигурации носителя.
func newCatchTower(cfg vehicle.Config) CatchTower {
	azimuth, ok := physics.LaunchAzimuthForInclination(
		cfg.LaunchLatitude, cfg.TargetInclination, true)
	if !ok {
		azimuth = cfg.LaunchPadAzimuth
	}

	t := CatchTower{
		Pad: physics.Geodetic{
			Latitude:  cfg.LaunchLatitude,
			Longitude: cfg.LaunchLongitude,
		},
		ArmAzimuth:     azimuth,
		ArmReach:       catchArmReach,
		TowerHeight:    catchTowerHeight,
		TowerWidth:     catchTowerWidth,
		TowerBays:      catchTowerBays,
		TableHeight:    catchTableHeight,
		TableRadius:    catchTableRadius,
		ArmLength:      catchArmLength,
		ArmGap:         catchArmGap,
		ArmThickness:   catchArmThickness,
		ArmWidth:       catchArmWidth,
		ArmTrackRange:  catchArmTrackRange,
		ArmTrackSpeed:  catchArmTrackSpeed,
		ArmTrackAccel:  catchArmTrackAccel,
		ArmOpenGap:     catchArmOpenGap,
		ArmCloseSpeed:  catchArmCloseSpeed,
		ArmHeight:      catchArmHeight,
		LugHeight:      catchLugFraction * cfg.FirstStageLength,
		CatchHeight:    catchArmHeight - catchLugFraction*cfg.FirstStageLength,
		CorridorAlong:  catchCorridorAlong,
		CorridorAcross: catchCorridorAcross,
		CatchWindow:    catchWindowHalf,
		MaxVertical:    catchMaxVertical,
		MaxHorizontal:  catchMaxHorizontal,
		MaxTilt:        catchMaxTilt,
		MaxAngularRate: catchMaxAngularRate,
		BodyRadius:     cfg.Diameter / 2,
	}
	t.buildAxes()
	return t
}

// buildAxes считает орты системы башни в ECEF и основание фермы.
// Ферма стоит не над столом, а рядом: смещение от центра стола назад
// вдоль рук на ArmReach.
func (t *CatchTower) buildAxes() {
	padECEF := physics.GeodeticToECEF(t.Pad)
	local := physics.NewLocalFrame(padECEF)

	a := t.ArmAzimuth * physics.DegToRad
	t.along = local.East.Scale(math.Sin(a)).Add(local.North.Scale(math.Cos(a))).Unit()
	t.up = local.Up
	// Правая тройка: вдоль × поперёк = вверх.
	t.across = t.up.Cross(t.along).Unit()
	t.base = padECEF.Sub(t.along.Scale(t.ArmReach))
}

// Target возвращает центр зоны захвата в осях башни, м.
//
// Это и есть та самая точка, ради которой всё: середина между руками на высоте
// захвата, ровно над центром стартового стола.
func (t CatchTower) Target() (along, across, up float64) {
	return t.ArmReach, 0, t.CatchHeight
}

// armMouthOffset is the distance outward from the capture centre to where
// the hull clears the ends of the arms.
func (t CatchTower) armMouthOffset() float64 {
	return t.ArmLength + t.TowerWidth/2 - t.ArmReach + t.BodyRadius
}

// trackedTarget переводит ограниченный ход каретки из метров дуги в точку
// на окружности вокруг башни. Chopsticks не переносятся параллельно в воздухе:
// обе балки поворачиваются на своих шарнирах, а центр просвета движется по
// радиусу ArmReach.
func (t CatchTower) trackedTarget(arc float64) (along, across float64) {
	if t.ArmReach <= 0 {
		return 0, 0
	}
	angle := arc / t.ArmReach
	return t.ArmReach * math.Cos(angle), t.ArmReach * math.Sin(angle)
}

type towerArmGeometry struct {
	pivot     physics.Vec3
	direction physics.Vec3
	normal    physics.Vec3
	target    physics.Vec3
}

// armGeometry строит одну руку в горизонтальной плоскости башни. Шарнир
// закреплён на углу каретки, а балка проходит через требуемую сторону просвета
// на радиусе захвата. Изменение gap поэтому меняет угол балки, а armAcross
// совместно поворачивает обе руки вокруг башни.
func (t CatchTower) armGeometry(side, armAcross, gap float64) towerArmGeometry {
	if gap <= 0 {
		gap = t.ArmOpenGap
	}
	angle := 0.0
	if t.ArmReach > 0 {
		angle = armAcross / t.ArmReach
	}
	radial := physics.Vec3{X: math.Cos(angle), Y: math.Sin(angle)}
	tangent := physics.Vec3{X: -radial.Y, Y: radial.X}
	center := radial.Scale(t.ArmReach)
	target := center.Add(tangent.Scale(side * (gap/2 + t.ArmWidth/2)))
	target.Z = t.ArmHeight

	w := t.TowerWidth / 2
	pivot := physics.Vec3{X: w, Y: side * w, Z: t.ArmHeight}
	direction := target.Sub(pivot)
	direction.Z = 0
	if direction.Norm() < 1e-9 {
		direction = radial
	} else {
		direction = direction.Unit()
	}
	normal := physics.Vec3{X: -direction.Y, Y: direction.X}
	return towerArmGeometry{pivot: pivot, direction: direction, normal: normal, target: target}
}

// TargetECEF returns the centre of the catch envelope in the rotating Earth
// frame. Terminal navigation measures the vehicle relative to this point.
func (t CatchTower) TargetECEF() physics.Vec3 {
	along, across, up := t.Target()
	return t.base.
		Add(t.along.Scale(along)).
		Add(t.across.Scale(across)).
		Add(t.up.Scale(up))
}

// decompose раскладывает точку (ECI на момент elapsedAt) по осям башни.
func (t CatchTower) decompose(positionECI physics.Vec3, elapsedAt float64) (along, across, up float64) {
	d := physics.ECIToECEF(positionECI, elapsedAt).Sub(t.base)
	return d.Dot(t.along), d.Dot(t.across), d.Dot(t.up)
}

// Offset возвращает вектор ОТ заданной точки К основанию фермы, разложенный
// в местном горизонте этой точки (восток, север, верх), — якорь, по которому
// трёхмерная сцена ставит башню относительно корпуса. Один вектор вместо
// широт и долгот: сцена не должна повторять преобразования координат, а на
// плоской земле кривизна на десятках километров даёт заметную ошибку.
func (t CatchTower) Offset(positionECI physics.Vec3, elapsedAt float64) SceneVector {
	baseECI := physics.ECEFToECI(t.base, elapsedAt)
	return toScene(physics.NewLocalFrame(positionECI), baseECI.Sub(positionECI))
}

// -----------------------------------------------------------------------------
// Прохождение плоскости захвата
// -----------------------------------------------------------------------------

// catchPass — что произошло на высоте захвата.
//
// Записывается РОВНО ОДИН РАЗ за полёт, в момент пересечения плоскости рук
// сверху вниз, и больше не меняется. Так и задумано: горизонтальную ошибку
// наведения нельзя оценивать по тому, где корпус оказался после того, как
// прошёл зону насквозь, упал и завалился, — это уже другая величина.
type catchPass struct {
	Valid   bool // плоскость пересечена, числа ниже осмысленны
	Crossed bool // пересечена сверху вниз (а не «ближайший подход»)

	Along, Across, Up float64 // положение в осях башни, м
	Vertical          float64 // скорость снижения, м/с
	Horizontal        float64 // боковая скорость, м/с
	Tilt              float64 // наклон корпуса от вертикали, град
	AngularRate       float64 // модуль угловой скорости, град/с
	ArmAcross         float64 // положение центра просвета, м
	ArmVelocity       float64 // скорость сопровождения поперёк рук, м/с
	ArmGap            float64 // фактический просвет между руками, м
	Contact           bool    // руки коснулись корпуса/узлов захвата
	Impact            bool    // контакт превысил условия штатного захвата

	Downrange  float64 // продольный промах вдоль курса отлёта, м
	Crossrange float64 // боковой промах поперёк него, м

	Success bool
}

// catchWatchAltitude — с какой высоты над плоскостью захвата начинается
// слежение за ближайшим подходом, м.
const catchWatchAltitude = 5000.0

// Смыкание начинается раньше поперечного сопровождения: каретке достаточно
// небольшого хода, а каждой руке надо пройти восемь метров от безопасного
// стартового раскрытия до рабочего просвета.
const catchArmCloseAltitude = 1500.0

// Последние 300 м над плоскостью — терминальное сопровождение: выше прогноз
// ещё заметно меняется под действием бортового контура, а тяжёлой каретке нет
// смысла гоняться за каждым его переходным процессом.
const catchArmTrackAltitude = 300.0

// updateTowerArms advances the lateral catch-carriage trim. The controller is
// critically damped and then limited by the configured mechanical travel,
// speed and acceleration. It follows the tower's own geometric observation,
// independent of the booster's guidance estimate.
func (b *Booster) updateTowerArms(prev VehicleState, prevElapsed, dt float64) {
	if dt <= 0 || b.catch.Crossed || b.phase == BoosterCaught || b.phase == BoosterDestroyed {
		return
	}

	if b.towerArmGap <= 0 {
		b.towerArmGap = b.tower.ArmOpenGap
	}

	const bandwidth = 0.8
	along, across, up := b.tower.decompose(b.state.Position, b.elapsed)
	hullSectionAlong, hullSectionAcross := along, across
	var bodyAxis physics.Vec3
	hasBodyAxis := false
	if q := b.attitude.Orientation; q != (physics.Quaternion{}) {
		if fwd := q.Rotate(physics.Vec3{X: 1}); fwd.Norm() > 1e-9 {
			bodyAxis = fwd.Unit()
			hasBodyAxis = true
			sMid := physics.Clamp(b.tower.ArmHeight-up, 0, b.Config.FirstStageLength)
			midPt := b.state.Position.Add(bodyAxis.Scale(sMid))
			hullSectionAlong, hullSectionAcross, _ = b.tower.decompose(midPt, b.elapsed)
		}
	}
	groundECI := b.state.Velocity.Sub(physics.CorotatingVelocity(b.state.Position))
	groundECEF := physics.ECIToECEF(groundECI, b.elapsed)
	descending := groundECEF.Dot(b.tower.up) < 0
	if descending && up >= b.tower.CatchHeight && up-b.tower.CatchHeight <= catchArmCloseAltitude {
		gap := b.tower.ArmGap
		if b.landingPoweredPhase() && b.abortReason == landingAbortNone && !b.captureRecovery {
			// Keep the entrance open while the hull is making the side
			// approach, narrow to a guiding funnel while the mid-hull
			// descends between the chopsticks, then lock to capture gap
			// without slapping the hull before the trunnions arrive.
			const closeHeight = 62.0
			const lockHeight = 20.0
			closeAcrossMargin := math.Max(12.0, 0.5*b.tower.ArmOpenGap-b.tower.BodyRadius-2.0)
			heightAboveCatch := up - b.tower.CatchHeight
			armAngle := 0.0
			if b.tower.ArmReach > 0 {
				armAngle = b.towerArmAcross / b.tower.ArmReach
			}
			cosA, sinA := math.Cos(armAngle), math.Sin(armAngle)
			tangentErr := func(al, ac float64) float64 {
				return math.Abs(ac*cosA - al*sinA)
			}
			hullAlong := hullSectionAlong*cosA + hullSectionAcross*sinA
			acrossErr := tangentErr(hullSectionAlong, hullSectionAcross)
			halfSlabZ := b.tower.ArmThickness/2 + b.tower.BodyRadius
			if hasBodyAxis {
				for _, dz := range []float64{-halfSlabZ, halfSlabZ} {
					s := physics.Clamp(b.tower.ArmHeight+dz-up, 0, b.Config.FirstStageLength)
					alNow, acNow, _ := b.tower.decompose(b.state.Position.Add(bodyAxis.Scale(s)), b.elapsed)
					acrossErr = math.Max(acrossErr, tangentErr(alNow, acNow))
					if prev.Position != (physics.Vec3{}) {
						alPrev, acPrev, _ := b.tower.decompose(prev.Position.Add(bodyAxis.Scale(s)), prevElapsed)
						acrossErr = math.Max(acrossErr, tangentErr(alPrev, acPrev))
					}
				}
			}
			acrossSpeed := math.Abs(groundECEF.Dot(b.tower.across))
			taperGap := func(reqHalfGap float64) float64 {
				pivotHalfGap := 0.5 * (b.tower.TowerWidth - b.tower.ArmWidth)
				if hullAlong < b.tower.ArmReach && reqHalfGap > pivotHalfGap && b.tower.ArmReach > b.tower.TowerWidth/2 {
					taper := physics.Clamp((hullAlong-b.tower.TowerWidth/2)/(b.tower.ArmReach-b.tower.TowerWidth/2), 0.5, 1.0)
					reqHalfGap = pivotHalfGap + (reqHalfGap-pivotHalfGap)/taper
				}
				return 2.0 * reqHalfGap
			}
			if heightAboveCatch > closeHeight ||
				math.Abs(hullAlong-b.tower.ArmReach) > b.tower.armMouthOffset()+6.0 ||
				acrossErr > closeAcrossMargin {
				gap = b.tower.ArmOpenGap
			} else if heightAboveCatch > lockHeight {
				funnelGap := math.Min(b.tower.ArmOpenGap, b.tower.ArmGap+4.6)
				hullClearGap := taperGap(acrossErr + b.tower.BodyRadius + 0.9 + 0.25*acrossSpeed)
				gap = math.Min(b.tower.ArmOpenGap, math.Max(funnelGap, hullClearGap))
			} else {
				clearance := (0.85 + 0.25*acrossSpeed) * physics.Clamp((heightAboveCatch-2.5)/10.0, 0, 1)
				hullClearGap := taperGap(acrossErr + b.tower.BodyRadius + clearance)
				gap = math.Min(b.tower.ArmOpenGap, math.Max(b.tower.ArmGap, hullClearGap))
			}
		}
		closeStep := b.tower.ArmCloseSpeed * dt
		openStep := 2.0 * closeStep
		b.towerArmGap += physics.Clamp(gap-b.towerArmGap, -closeStep, openStep)
	}
	baseTarget := 0.0
	armTarget := 0.0
	if descending && up >= b.tower.CatchHeight && up-b.tower.CatchHeight <= catchArmTrackAltitude {
		acrossVelocity := groundECEF.Dot(b.tower.across)
		alongVelocity := groundECEF.Dot(b.tower.along)
		descent := math.Max(-groundECEF.Dot(b.tower.up), 1)
		heightAboveCatch := up - b.tower.CatchHeight
		timeToPlane := physics.Clamp(heightAboveCatch/descent, 0, 20)

		var interceptAlong, interceptAcross float64
		if b.captureApproachActive() {
			// The stage is closing its own lateral feedback loop. Preview
			// only the arm servo response while tracking this approach.
			preview := math.Min(timeToPlane, 1/bandwidth)
			interceptAlong = along + alongVelocity*preview
			interceptAcross = across + acrossVelocity*preview
		} else {
			prevGroundECI := prev.Velocity.Sub(physics.CorotatingVelocity(prev.Position))
			prevGroundECEF := physics.ECIToECEF(prevGroundECI, prevElapsed)
			alongAccel := physics.Clamp((alongVelocity-prevGroundECEF.Dot(b.tower.along))/dt, -10, 10)
			acrossAccel := physics.Clamp((acrossVelocity-prevGroundECEF.Dot(b.tower.across))/dt, -10, 10)
			interceptAlong = along + alongVelocity*timeToPlane + 0.5*alongAccel*timeToPlane*timeToPlane
			interceptAcross = across + acrossVelocity*timeToPlane + 0.5*acrossAccel*timeToPlane*timeToPlane
		}
		baseAngle := math.Atan2(interceptAcross, math.Max(interceptAlong, 1))
		baseTarget = physics.Clamp(baseAngle*b.tower.ArmReach,
			-b.tower.ArmTrackRange, b.tower.ArmTrackRange)
		armTarget = baseTarget

		// Когда верхняя часть 72-метрового корпуса и цапфы уже входят в плоскость
		// рук (последние 26 м снижения), наземная каретка плавно переводит слежение
		// со среза сопел на фактическое сечение корпуса на высоте рук (ArmHeight),
		// компенсируя кинематический вынос цапф L·sin(θ) при ветровом угле крена/тангажа.
		if hasBodyAxis && b.landingPoweredPhase() && b.abortReason == landingAbortNone && !b.captureRecovery && heightAboveCatch <= 26.0 {
			hullBlend := 1.0 - physics.Clamp(heightAboveCatch/26.0, 0, 1)
			hullInterceptAlong := interceptAlong + hullBlend*(hullSectionAlong-along)
			hullInterceptAcross := interceptAcross + hullBlend*(hullSectionAcross-across)
			hullAngle := math.Atan2(hullInterceptAcross, math.Max(hullInterceptAlong, 1))
			armTarget = physics.Clamp(hullAngle*b.tower.ArmReach,
				-b.tower.ArmTrackRange, b.tower.ArmTrackRange)
		}
	}

	stepCarriage := func(pos, vel, tgt float64) (float64, float64) {
		acc := bandwidth*bandwidth*(tgt-pos) - 2*bandwidth*vel
		acc = physics.Clamp(acc, -b.tower.ArmTrackAccel, b.tower.ArmTrackAccel)
		vel = physics.Clamp(vel+acc*dt, -b.tower.ArmTrackSpeed, b.tower.ArmTrackSpeed)
		nxt := pos + vel*dt
		if (tgt-pos)*(tgt-nxt) < 0 {
			nxt = tgt
			vel = 0
		}
		return physics.Clamp(nxt, -b.tower.ArmTrackRange, b.tower.ArmTrackRange), vel
	}
	b.towerBaseArmAcross, b.towerBaseArmVelocity = stepCarriage(b.towerBaseArmAcross, b.towerBaseArmVelocity, baseTarget)
	b.towerArmAcross, b.towerArmVelocity = stepCarriage(b.towerArmAcross, b.towerArmVelocity, armTarget)
}

// updateCatch следит за пересечением плоскости захвата.
//
// prev — состояние ДО шага интегрирования: момент пересечения ищется между
// двумя тактами и берётся линейной интерполяцией. Без неё на скорости в
// десяток метров в секунду и такте в пятьдесят миллисекунд точка прохода
// уезжала бы на полметра — соизмеримо с самим допуском поперёк рук.
func (b *Booster) updateCatch(prev VehicleState, prevOrientation physics.Quaternion, prevElapsed float64) {
	if b.catch.Valid && b.catch.Crossed {
		return
	}

	wasPoint, _ := b.catchPointAt(prev, prevOrientation)
	nowPoint, _ := b.catchPoint(b.state)
	_, _, wasUp := b.tower.decompose(wasPoint, prevElapsed)
	_, _, nowUp := b.tower.decompose(nowPoint, b.elapsed)
	h := b.tower.ArmHeight

	// Ближайший подход — на случай, если плоскость так и не будет пересечена
	// (ступень зависла выше, разрушилась, ушла в сторону). Тогда промах по
	// вертикали не ноль, и это честнее, чем не показать ничего.
	//
	// Следить начинаем не с отделения, а с последних километров: снимок
	// состояния стоит пары преобразований координат, а «ближайший подход»
	// с восьмидесяти километров — это просто текущая высота, никому не
	// нужная.
	nowReferenceUp := nowUp - b.tower.LugHeight
	if nowReferenceUp < b.tower.CatchHeight+catchWatchAltitude &&
		(!b.catch.Valid || nowReferenceUp < b.catch.Up) {
		b.recordCatch(b.state, b.elapsed, false)
	}

	// Контакт проверяется по всему корпусу, а не только по идеальной точке
	// цапф. Это ловит удар наклонённого корпуса о балку и не позволяет
	// перескочить тонкую руку за один шаг интегратора.
	if at, atElapsed, hit := b.sweptArmImpact(prev, prevElapsed); hit {
		b.recordCatch(at, atElapsed, false)
		b.impactTower(at)
		return
	}

	if !(wasUp > h && nowUp <= h) {
		return
	}

	f := 0.0
	if d := wasUp - nowUp; d > 1e-9 {
		f = (wasUp - h) / d
	}
	at := VehicleState{
		Position: prev.Position.Add(b.state.Position.Sub(prev.Position).Scale(f)),
		Velocity: prev.Velocity.Add(b.state.Velocity.Sub(prev.Velocity).Scale(f)),
		FuelMass: b.state.FuelMass,
	}
	b.recordCatch(at, prevElapsed+(b.elapsed-prevElapsed)*f, true)

	if b.catch.Success {
		b.captureByTower(at)
	} else if b.tower.armContact(b.catch) {
		b.impactTower(at)
	} else if b.landingPoweredPhase() {
		// Stage 4.28 — прошла мимо допустимого объёма чисто (не поймана,
		// но и не задела руку): дальше гнаться за along/across уже не за
		// чем, см. BoosterCatchMissed.
		targetAlong, targetAcross := b.tower.trackedTarget(b.catch.ArmAcross)
		along, across := b.catch.Along-targetAlong, b.catch.Across-targetAcross
		log.Printf("🚫 Промах мимо зоны захвата на T+%.1f с: %.1f м (вдоль %.1f, поперёк %.1f)",
			b.elapsed, math.Hypot(along, across), along, across)
		b.phase = BoosterCatchMissed
	}
}

// catchPoint возвращает положение и скорость узла захвата у верхней части
// бустера. Скорость включает ω×r: при наклоне или вращении цапфа движется не
// так же, как опорная точка у среза сопел.
func (b *Booster) catchPoint(st VehicleState) (physics.Vec3, physics.Vec3) {
	return b.catchPointAt(st, b.attitude.Orientation)
}

func (b *Booster) catchPointAt(st VehicleState, orientation physics.Quaternion) (physics.Vec3, physics.Vec3) {
	if orientation == (physics.Quaternion{}) {
		orientation = b.attitude.Orientation
	}
	forward := orientation.Rotate(physics.Vec3{X: 1}).Unit()
	offset := forward.Scale(b.tower.LugHeight)
	omega := orientation.Rotate(b.attitude.Omega)
	return st.Position.Add(offset), st.Velocity.Add(omega.Cross(offset))
}

// segmentIntersectsBox проверяет пересечение отрезка с AABB методом slabs.
func segmentIntersectsBox(a, c, lo, hi physics.Vec3) bool {
	d := c.Sub(a)
	t0, t1 := 0.0, 1.0
	for _, axis := range []struct{ p, v, min, max float64 }{
		{a.X, d.X, lo.X, hi.X},
		{a.Y, d.Y, lo.Y, hi.Y},
		{a.Z, d.Z, lo.Z, hi.Z},
	} {
		if math.Abs(axis.v) < 1e-12 {
			if axis.p < axis.min || axis.p > axis.max {
				return false
			}
			continue
		}
		near, far := (axis.min-axis.p)/axis.v, (axis.max-axis.p)/axis.v
		if near > far {
			near, far = far, near
		}
		t0 = math.Max(t0, near)
		t1 = math.Min(t1, far)
		if t0 > t1 {
			return false
		}
	}
	return true
}

// intersectsArms аппроксимирует корпус капсулой: ось от среза сопел до носа
// и радиус корпуса. Каждая балка проверяется в собственной системе координат,
// повернутой вокруг реального шарнира; геометрия столкновения и рисунок башни
// поэтому используют одно и то же угловое раскрытие.
func (b *Booster) intersectsArms(st VehicleState, at float64) bool {
	forward := b.attitude.Orientation.Rotate(physics.Vec3{X: 1}).Unit()
	nose := st.Position.Add(forward.Scale(b.Config.FirstStageLength))
	na, nc, nz := b.tower.decompose(st.Position, at)
	fa, fc, fz := b.tower.decompose(nose, at)
	a := physics.Vec3{X: na, Y: nc, Z: nz}
	c := physics.Vec3{X: fa, Y: fc, Z: fz}

	gap := b.towerArmGap
	if gap <= 0 {
		gap = b.tower.ArmOpenGap
	}
	r := b.tower.BodyRadius
	for _, side := range []float64{-1, 1} {
		arm := b.tower.armGeometry(side, b.towerArmAcross, gap)
		toArm := func(p physics.Vec3) physics.Vec3 {
			d := p.Sub(arm.pivot)
			return physics.Vec3{
				X: d.Dot(arm.direction),
				Y: d.Dot(arm.normal),
				Z: d.Z,
			}
		}
		lo := physics.Vec3{
			X: -r,
			Y: -b.tower.ArmWidth/2 - r,
			Z: -b.tower.ArmThickness/2 - r,
		}
		hi := physics.Vec3{
			X: b.tower.ArmLength + r,
			Y: b.tower.ArmWidth/2 + r,
			Z: b.tower.ArmThickness/2 + r,
		}
		if segmentIntersectsBox(toArm(a), toArm(c), lo, hi) {
			return true
		}
	}
	return false
}

// sweptArmImpact дробит только проверку контакта, не динамику полёта. Поэтому
// быстрый корпус не может оказаться по разные стороны трёхметровой балки в
// соседних кадрах и пройти сквозь неё незамеченным.
func (b *Booster) sweptArmImpact(prev VehicleState, prevElapsed float64) (VehicleState, float64, bool) {
	distance := b.state.Position.Sub(prev.Position).Norm()
	steps := int(math.Ceil(distance / math.Max(b.tower.BodyRadius/2, 1)))
	steps = int(physics.Clamp(float64(steps), 1, 32))
	for i := 0; i <= steps; i++ {
		f := float64(i) / float64(steps)
		st := VehicleState{
			Position: prev.Position.Add(b.state.Position.Sub(prev.Position).Scale(f)),
			Velocity: prev.Velocity.Add(b.state.Velocity.Sub(prev.Velocity).Scale(f)),
			FuelMass: prev.FuelMass + (b.state.FuelMass-prev.FuelMass)*f,
		}
		at := prevElapsed + (b.elapsed-prevElapsed)*f
		if b.intersectsArms(st, at) {
			return st, at, true
		}
	}
	return VehicleState{}, 0, false
}

// captureByTower останавливает ступень в руках башни.
//
// Это единственное штатное окончание возврата Super Heavy. Ступень не
// касается ни воды, ни грунта: руки смыкаются на цапфах, и дальше она висит
// неподвижно относительно площадки — поэтому скорость приводится к
// переносной (вместе с Землёй), а не к нулю в инерциальных осях, где
// «неподвижно» означало бы падение.
func (b *Booster) captureByTower(at VehicleState) {
	b.catch.Contact = true
	b.state.Position = at.Position
	b.state.Velocity = physics.CorotatingVelocity(at.Position)
	b.phase = BoosterCaught
	b.propulsion.StopAll()
	b.freezePosition()

	targetAlong, targetAcross := b.tower.trackedTarget(b.catch.ArmAcross)
	relAcross := b.catch.Across - targetAcross
	log.Printf("🤝 Бустер пойман башней на T+%.1f с: промах %.1f м "+
		"(вдоль %.1f, поперёк рук %.1f), снижение %.1f м/с, снос %.1f м/с, "+
		"наклон %.1f°, вращение %.1f°/с",
		b.elapsed, math.Hypot(b.catch.Along-targetAlong, relAcross),
		b.catch.Along-targetAlong, relAcross,
		b.catch.Vertical, b.catch.Horizontal, b.catch.Tilt, b.catch.AngularRate)
	b.logCatchPlaneState()
}

// impactTower terminates propulsion at the first physical contact with a
// chopstick. The structural collision itself is not resolved as deformable
// mechanics; the vehicle is frozen at contact and marked destroyed instead of
// being allowed to tunnel through the solid tower geometry.
func (b *Booster) impactTower(at VehicleState) {
	b.catch.Contact = true
	b.catch.Impact = true
	b.state.Position = at.Position
	b.state.Velocity = physics.CorotatingVelocity(at.Position)
	b.phase = BoosterDestroyed
	b.propulsion.StopAll()
	b.freezePosition()

	targetAlong, targetAcross := b.tower.trackedTarget(b.catch.ArmAcross)
	relAcross := b.catch.Across - targetAcross
	log.Printf("💥 Бустер ударился о руки башни на T+%.1f с: промах %.1f м "+
		"(вдоль %.1f, поперёк рук %.1f; корпус %.1f, руки %.1f м), снижение %.1f м/с, снос %.1f м/с",
		b.elapsed, math.Hypot(b.catch.Along-targetAlong, relAcross),
		b.catch.Along-targetAlong, relAcross, b.catch.Across, targetAcross,
		b.catch.Vertical, b.catch.Horizontal)
	b.logCatchPlaneState()
}

// recordCatch снимает состояние в точке сравнения.
func (b *Booster) recordCatch(st VehicleState, at float64, crossed bool) {
	point, pointVelocity := b.catchPoint(st)
	along, across, lugUp := b.tower.decompose(point, at)
	up := lugUp - b.tower.LugHeight

	frame := physics.NewLocalFrame(point)
	ground := pointVelocity.Sub(physics.CorotatingVelocity(point))
	vertical := -ground.Dot(frame.Up)
	horizontal := ground.Sub(frame.Up.Scale(ground.Dot(frame.Up))).Norm()

	tilt := 0.0
	if f := b.attitude.Orientation.Rotate(physics.Vec3{X: 1}); f.Norm() > 1e-9 {
		tilt = math.Acos(physics.Clamp(f.Unit().Dot(frame.Up), -1, 1)) * physics.RadToDeg
	}

	_, downrange, crossrange := b.landingMiss(st.Position, at)

	p := catchPass{
		Valid:       true,
		Crossed:     crossed,
		Along:       along,
		Across:      across,
		Up:          up,
		Vertical:    vertical,
		Horizontal:  horizontal,
		Tilt:        tilt,
		AngularRate: b.attitude.Omega.Norm() * physics.RadToDeg,
		ArmAcross:   b.towerArmAcross,
		ArmVelocity: b.towerArmVelocity,
		ArmGap:      b.towerArmGap,
		Downrange:   downrange,
		Crossrange:  crossrange,
	}
	p.Success = crossed && b.phase != BoosterCatchMissed && b.abortReason == landingAbortNone && b.tower.caught(p)
	b.catch = p
}

// logCatchPlaneState — Stage 4.18: срез состояния относительно ПЛОСКОСТИ
// ЗАХВАТА, а не относительно точки на земле (ту показывает checkSplashdown
// отдельно) — реальный критерий успеха теперь не "попал ли в точку", а
// "вошёл ли бустер в объём между руками с допустимыми x/y/vx/vy и остатком
// топлива" (см. разбор terminal guidance). b.catch — уже накопленный
// ближайший подход к плоскости захвата (recordCatch выше); эта функция
// только показывает его, ничего не пересчитывая заново.
func (b *Booster) logCatchPlaneState() {
	if !b.catch.Valid {
		return
	}
	log.Printf("📐 CATCH PLANE T+%.1f с: высота_над_рукам=%.1f м вдоль=%.1f м поперёк=%.1f м "+
		"снижение=%.1f м/с снос=%.1f м/с наклон=%.1f° вращение=%.1f°/с топливо=%.1f т "+
		"пройдена=%v захвачена=%v",
		b.elapsed, b.catch.Up, b.catch.Along, b.catch.Across,
		b.catch.Vertical, b.catch.Horizontal, b.catch.Tilt, b.catch.AngularRate,
		b.propulsion.PropellantMass()/1000, b.catch.Crossed, b.catch.Success)
}

// caught — условие успешного захвата.
//
// Мимо просвета пройти нельзя: корпус радиуса BodyRadius должен уместиться
// между руками, и это требование ЖЁСТЧЕ коридора наведения — коридор задаёт,
// с какой точностью хотелось бы прийти, а просвет задаёт, что физически
// помещается. Проверяются оба: первый — качество наведения, второй — сам факт
// отсутствия удара о руку.
func (t CatchTower) caught(p catchPass) bool {
	_, _, tUp := t.Target()
	tAlong, tAcross := t.trackedTarget(p.ArmAcross)
	gap := p.ArmGap
	if gap <= 0 {
		gap = t.ArmGap
	}
	if gap > t.ArmGap+0.5 {
		return false
	}

	if math.Abs(p.Along-tAlong) > t.CorridorAlong {
		return false
	}
	if math.Abs(p.Across-tAcross) > t.CorridorAcross {
		return false
	}
	if math.Abs(p.Across-tAcross) > gap/2-t.BodyRadius {
		return false
	}
	if math.Abs(p.Up-tUp) > t.CatchWindow {
		return false
	}
	if p.Vertical > t.MaxVertical || p.Vertical < -t.MaxVertical {
		return false
	}
	if p.Horizontal > t.MaxHorizontal {
		return false
	}
	if p.Tilt > t.MaxTilt || p.AngularRate > t.MaxAngularRate {
		return false
	}
	return true
}

// armContact reports physical overlap with either arm or a reachable closure
// on the catch fittings. The arms span a finite interval along their length;
// outside it the booster genuinely misses the tower and keeps falling.
func (t CatchTower) armContact(p catchPass) bool {
	if !p.Crossed {
		return false
	}
	gap := p.ArmGap
	if gap <= 0 {
		gap = t.ArmGap
	}
	point := physics.Vec3{X: p.Along, Y: p.Across, Z: t.ArmHeight}
	for _, side := range []float64{-1, 1} {
		arm := t.armGeometry(side, p.ArmAcross, gap)
		d := point.Sub(arm.pivot)
		x := physics.Clamp(d.Dot(arm.direction), 0, t.ArmLength)
		closest := arm.pivot.Add(arm.direction.Scale(x))
		if point.Sub(closest).Norm() <= t.BodyRadius+t.ArmWidth/2 {
			return true
		}
	}

	// Центрированный быстрый проход касается не корпуса балки, а выносных
	// узлов захвата под решётчатыми рулями.
	targetAlong, targetAcross := t.trackedTarget(p.ArmAcross)
	angle := 0.0
	if t.ArmReach > 0 {
		angle = p.ArmAcross / t.ArmReach
	}
	radial := physics.Vec3{X: math.Cos(angle), Y: math.Sin(angle)}
	tangent := physics.Vec3{X: -radial.Y, Y: radial.X}
	d := physics.Vec3{X: p.Along - targetAlong, Y: p.Across - targetAcross}
	return math.Abs(d.Dot(radial)) <= t.CorridorAlong+t.BodyRadius &&
		math.Abs(d.Dot(tangent)) <= gap/2+t.BodyRadius
}

// -----------------------------------------------------------------------------
// Телеметрия захвата
// -----------------------------------------------------------------------------

// CatchTelemetry — цель, факт и промах в осях башни.
//
// Величины публикуются как NaN, пока сравнивать не с чем: ноль здесь —
// осмысленное «промах нулевой», и подменять им «ещё не долетели» нельзя.
type CatchTelemetry struct {
	// Геометрия — чтобы сцена и пульт не повторяли константы.
	TargetX float64 `json:"catchTargetX"`
	TargetY float64 `json:"catchTargetY"`
	TargetZ float64 `json:"catchTargetZ"`

	ActualX Float `json:"catchActualX"`
	ActualY Float `json:"catchActualY"`
	ActualZ Float `json:"catchActualZ"`

	MissX Float `json:"catchMissX"`
	MissY Float `json:"catchMissY"`
	MissZ Float `json:"catchMissZ"`

	MissHorizontal Float `json:"catchMissHorizontal"`
	Miss3D         Float `json:"catchMiss3D"`

	Downrange  Float `json:"catchMissDownrange"`
	Crossrange Float `json:"catchMissCrossrange"`

	VerticalVelocity   Float `json:"catchVerticalVelocity"`
	HorizontalVelocity Float `json:"catchHorizontalVelocity"`
	Tilt               Float `json:"catchTilt"`
	AngularRate        Float `json:"catchAngularRate"`
	ArmAcross          Float `json:"armAcross"`
	ArmVelocity        Float `json:"armVelocity"`
	ArmGap             Float `json:"armGapCurrent"`

	// Crossed — плоскость захвата пересечена сверху вниз. Пока false,
	// числа выше описывают ближайший подход, а не проход зоны.
	Crossed bool `json:"catchCrossed"`
	Success bool `json:"catchSuccess"`
	Contact bool `json:"catchContact"`
	Impact  bool `json:"catchImpact"`
}

// catchTelemetry собирает телеметрию захвата.
func catchTelemetry(t CatchTower, p catchPass) CatchTelemetry {
	tx, ty, tz := t.Target()
	out := CatchTelemetry{
		TargetX: tx, TargetY: ty, TargetZ: tz,
		ActualX: Float(math.NaN()), ActualY: Float(math.NaN()), ActualZ: Float(math.NaN()),
		MissX: Float(math.NaN()), MissY: Float(math.NaN()), MissZ: Float(math.NaN()),
		MissHorizontal: Float(math.NaN()), Miss3D: Float(math.NaN()),
		Downrange: Float(math.NaN()), Crossrange: Float(math.NaN()),
		VerticalVelocity:   Float(math.NaN()),
		HorizontalVelocity: Float(math.NaN()),
		Tilt:               Float(math.NaN()),
		AngularRate:        Float(math.NaN()),
		ArmAcross:          Float(p.ArmAcross),
		ArmVelocity:        Float(p.ArmVelocity),
		ArmGap:             Float(p.ArmGap),
	}
	if !p.Valid {
		return out
	}
	tx, ty = t.trackedTarget(p.ArmAcross)
	out.TargetX, out.TargetY = tx, ty

	dx, dy, dz := p.Along-tx, p.Across-ty, p.Up-tz
	out.ActualX, out.ActualY, out.ActualZ = Float(p.Along), Float(p.Across), Float(p.Up)
	out.MissX, out.MissY, out.MissZ = Float(dx), Float(dy), Float(dz)
	out.MissHorizontal = Float(math.Hypot(dx, dy))
	out.Miss3D = Float(math.Sqrt(dx*dx + dy*dy + dz*dz))
	out.Downrange, out.Crossrange = Float(p.Downrange), Float(p.Crossrange)
	out.VerticalVelocity = Float(p.Vertical)
	out.HorizontalVelocity = Float(p.Horizontal)
	out.Tilt = Float(p.Tilt)
	out.AngularRate = Float(p.AngularRate)
	out.ArmAcross = Float(p.ArmAcross)
	out.ArmVelocity = Float(p.ArmVelocity)
	out.ArmGap = Float(p.ArmGap)
	out.Crossed = p.Crossed
	out.Success = p.Success
	out.Contact = p.Contact
	out.Impact = p.Impact
	return out
}
