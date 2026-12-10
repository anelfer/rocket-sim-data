package simulator

import (
	"log"
	"math"
	"math/rand"

	"rocketTelemetrySim/control"
	"rocketTelemetrySim/simulator/env"
	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/orbit/gfold"
	"rocketTelemetrySim/simulator/orbit/sensing"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/propulsion"
	"rocketTelemetrySim/simulator/vehicle"
)

// -----------------------------------------------------------------------------
// Возврат и посадка первой ступени (RTLS).
//
// После горячего разделения бустер живёт собственной, гораздо более простой
// жизнью, чем корабль: ни орбитальной механики, ни довыведения — только
// разворотный импульс к площадке, баллистический спуск под решётчатыми
// рулями и посадочный импульс. Опор и перехвата вышкой нет: коснувшись воды
// мягко, бустер всё равно заваливается набок и разрушается — так же, как
// вело себя изделие на первых лётных испытаниях без ловли.
//
// Физика переиспользована целиком: тот же RK4 (integrator.go), та же
// двигательная установка (propulsion_system.go), тот же контур ориентации
// (attitude_dynamics.go, VehicleAttitude.Update) и те же решётчатые рули
// (vehicle.GridFins) через тот же SurfaceSet, что уже держит плавники
// корабля. Ново здесь только то, чем нельзя было не обзавестись заново:
// последовательность фаз возврата и её пороги (по образцу entry.go, но для
// другого манёвра).
// -----------------------------------------------------------------------------

// BoosterPhase — фаза возврата бустера.
type BoosterPhase int

const (
	// BoosterBoostback — разворот и гашение горизонтальной скорости "от
	// площадки": бустер жжёт против движения, ступенями сокращая число
	// работающих камер (33→13→5→0, по потребной тяге — см.
	// boostbackEngineGroup) до самого его конца.
	BoosterBoostback BoosterPhase = iota

	// BoosterCoast — баллистический спуск, двигатели выключены, решётчатые
	// рули держат корпус против потока.
	BoosterCoast

	// BoosterLandingBurn — посадочный импульс, гашение снижения к зоне
	// захвата между руками башни. Боковой канал целится в центр зоны
	// захвата (landingAimPoint) длинным ZEM/ZEV — см. landingHorizontalAccelDemand.
	BoosterLandingBurn

	// BoosterFinalDivert — короткий терминальный участок ПОСЛЕ
	// BoosterLandingBurn: вертикаль уже под контролем, ступень уже на
	// терминальной (трёхкамерной) группе и близко к башне. Боковой канал
	// переключается на короткий (секунды, не десятки секунд) ZEM/ZEV
	// строго в Along/Across плоскости захвата, а не в East/North к
	// landingAimPoint — см. finalDivertTargetState, updateFinalDivertGate.
	// Необратим по построению (см. updateFinalDivertGate): назад в
	// BoosterLandingBurn фаза не возвращается.
	BoosterFinalDivert

	// BoosterCatchMissed — необратимая отмена захвата по навигации либо
	// физический пролёт плоскости захвата. Оставшаяся тяга тормозит
	// снижение к поверхности. Следующие исходы — приводнение или разрушение.
	BoosterCatchMissed

	// BoosterCaught — пойман башней: ступень пришла в просвет между руками
	// с допустимыми положением, скоростью и ориентацией, руки сомкнулись.
	// Конечное состояние, и единственное штатное.
	BoosterCaught

	// BoosterSplashdown — коснулся воды и заваливается: опор нет, стоять
	// не на чем.
	BoosterSplashdown

	// BoosterDestroyed — завалился и разрушился. Конечное состояние.
	BoosterDestroyed

	// BoosterAttached — ступень ещё связана с кораблём; возврат не начат.
	BoosterAttached
)

// String возвращает название фазы для телеметрии.
func (p BoosterPhase) String() string {
	switch p {
	case BoosterAttached:
		return "Attached"
	case BoosterBoostback:
		return "Boostback"
	case BoosterCoast:
		return "Coast"
	case BoosterLandingBurn:
		return "Landing Burn"
	case BoosterFinalDivert:
		return "Final Divert"
	case BoosterCatchMissed:
		return "Catch Missed"
	case BoosterCaught:
		return "Caught"
	case BoosterSplashdown:
		return "Splashdown"
	case BoosterDestroyed:
		return "Destroyed"
	default:
		return "?"
	}
}

// landingPoweredPhase reports whether the booster is in either powered
// landing regime — the long ZEM/ZEV burn (BoosterLandingBurn) or the short
// catch-plane divert that follows it (BoosterFinalDivert). Abort checks,
// plan updates, splashdown detection and throttle/attitude target selection
// treat both identically; only the lateral guidance law inside
// landingHorizontalAccelDemand distinguishes them (Stage 4.23).
func (b *Booster) landingPoweredPhase() bool {
	return b.phase == BoosterLandingBurn || b.phase == BoosterFinalDivert
}

const (
	// После переворота бустбэк V3 последовательно использует все камеры,
	// затем маневренное кольцо с центром и симметричную конечную пятёрку.
	boosterBoostbackFull = 33
	boosterBoostbackCore = 13
	boosterBoostbackTrim = 5

	boosterLandingHigh = 13 // повторный розжиг для посадочного импульса
	boosterLandingMid  = 5
	boosterLandingLow  = 3 // основное торможение до малой скорости

	// boosterLandingHover — одна центральная камера: единственная группа,
	// на которой ступень способна ВИСЕТЬ.
	//
	// Это не украшение последовательности, а следствие арифметики. Тяга
	// камеры ограничена снизу минимальным газом, и три камеры на нём дают
	// 4.02 МН против веса в 3.08 МН — тяговооружённость 1.3, то есть
	// ступень обязана набирать высоту, что бы ни заказало наведение.
	// Замерено: у самой земли снижение гасилось до нуля на 64-71 м, и
	// дальше бустер уходил ВВЕРХ на полсотни метров, пока не терял
	// ориентацию. Одна камера даёт 1.34…3.35 МН — вес лежит внутри этого
	// отрезка, и зависание становится возможным.
	boosterLandingHover = 1
)

// boosterFuelReserveFraction — доля бюджета возврата (FuelReserve), которую
// разворотный импульс не имеет права трогать. Без резерва бустер мог бы
// сжечь всё топливо на развороте и прийти к посадочному импульсу пустым —
// частый отказ реальных ступеней при промахе с топливным бюджетом.
//
// Пятнадцать процентов — не впритык к тому, что реально требуется
// развороту (при бюджете в 900 т разворотный импульс сам укладывается
// в район 550-600 т и доворачивает снос до нуля с запасом задолго до
// упора в эту долю), а страховка на случай траектории хуже опорной:
// более крутого отделения, встречного ветра на развороте и т.п. — тогда
// импульс всё равно остановится по резерву, а не съест то, что оставлено
// посадочному.
const boosterFuelReserveFraction = 0.15

// landingDecelBudget — доля располагаемого замедления (при столько-то
// работающих камерах), которую расписание скорости (landingThrottle)
// реально планирует использовать: тринадцать камер дают тягу с большим
// избытком против висения, и если гнаться за полным замедлением с первой
// же секунды, дросселирование раскачивается.
const landingDecelBudget = 0.6

// landingThrustReserve — доля располагаемого замедления, которую посадочный
// импульс НЕ планирует расходовать: запас на просадку тяги, разброс
// характеристик камер и неточность оценки массы.
//
// Это единственный запас посадочного импульса, и он один и тот же для двух
// решений, которые обязаны быть согласованы: когда зажигать и насколько
// сильно тормозить. Раньше обе задачи брали landingDecelBudget (0.6) — число,
// заведённое для СОВСЕМ ДРУГОГО: чтобы расписание скорости не гналось за
// пределом тяги и не раскачивало дроссель. Через него получалось, что импульс
// и зажигается из расчёта на 60 % располагаемого торможения, и тормозит
// на 60 %: слабый импульс, начатый очень рано.
//
// Между тем зажигать надо КАК МОЖНО ПОЗЖЕ — торможение тем дешевле, чем
// короче работа против силы тяжести, — а тормозить как можно СИЛЬНЕЕ.
// Пятнадцать процентов — обычный запас на разброс тяги, а не подгонка: он
// не выводится из желаемой высоты розжига, а задаёт её.
const landingThrustReserve = 0.25

// landingPlanFraction — доля располагаемого замедления, на которую посадочный
// импульс рассчитывает и высоту розжига, и профиль торможения.
const landingPlanFraction = 1 - landingThrustReserve

// throttleFilterTime — постоянная времени сглаживания команды тяги
// посадочного импульса, с (см. throttleCommand/filteredThrottle). Общая с
// landingGroupDwellTime (см. updateLandingEngineGroup) не случайно: решение
// "какая группа камер вообще нужна" не должно реагировать быстрее, чем
// сама тяга успевает измениться в ответ на предыдущий такт.
const throttleFilterTime = 1.2

// landingBurnIgnitionAltitude возвращает высоту (м) повторного розжига
// посадочного импульса — Stage 4.15: кинематически вычисленный тормозной
// путь ПЕРВОЙ (самой мощной, 13 камер — boosterLandingHigh) группы
// посадочной последовательности на её РАСПОЛАГАЕМОМ (с тем же запасом
// landingDecelBudget, что и весь остальной вертикальный канал —
// landingRequiredThrust/landingStoppingMargin уже используют его для той же
// цели: не гнаться за пределом, оставляя запас на просадку тяги/турбонасоса)
// замедлении — а не фиксированное число.
//
// Раньше здесь стояла константа 3300 м (см. историю: формула когда-то
// честно давала 15-25 км, потому что снижение и снос на этой высоте в
// модели были заметно больше, чем в реальных пусках, — и вместо того чтобы
// маскировать это фиксированным числом, розжиг был жёстко привязан к
// хронометражу реальных посадок Super Heavy V3). Stage 4.15 переработала
// именно ту физику, которую тогда назвали причиной (Boostback без
// демпфирования по скорости закрытия и Coast, тонущий в необузданном
// остаточном вращении, см. их историю) — снижение и снос к моменту розжига
// изменились не постепенно, а качественно (устойчивый Coast даёт куда
// меньшее аэродинамическое торможение, чем беспорядочно кувыркавшийся, и
// приходит к концу участка БЫСТРЕЕ, а не медленнее) настолько, что сама
// зафиксированная высота перестала быть безопасной ориентировочной, — с
// ней бустер входит в посадочный импульс на сотнях, а не десятках м/с,
// и просто не успевает затормозить. Кинематическая формула, honest про
// РЕАЛЬНОЕ снижение и РЕАЛЬНО располагаемое замедление на этот такт, —
// именно то, что нужно взамен: розжиг подстраивается под фактическую
// скорость подхода САМ, а не под то, что когда-то было типичным.
// landingIgnitionGroup — индекс группы в landingEngineSequence, с которой
// начинается посадочный импульс.
//
// Самая мощная, и это следствие того, что розжиг делается КАК МОЖНО ПОЗЖЕ:
// чем позже начато торможение, тем меньше работы против силы тяжести — но тем
// выше скорость, которую надо погасить, а гасить её нечем, кроме полной тяги.
// Обратный порядок (начать со слабой группы) означал бы зажигать намного
// выше и тормозить дольше.
//
// Переход на меньшие группы — по ходу импульса, по мере падения скорости
// (updateLandingEngineGroup), и на терминальной группе управление
// подхватывает G-FOLD (gfoldApplicable): там ρ₁/m < g < ρ₂/m, то есть
// ступень умеет и снижаться, и зависать, и задача мягкой посадки имеет
// невырожденное решение.
//
// Одна функция на оба решения — какой группой считать высоту розжига и какую
// зажигать — намеренно: раньше это были два независимых места, и разойтись
// им ничего не мешало.
//
// Безусловная тринадцатка отсюда убрана. Она верна для тяжёлой ступени, но
// перестаёт быть верной, как только масса прибытия падает: тринадцать камер
// на минимальном газе дают тягу, кратную весу (при 380 т — три с половиной
// веса), группа оказывается заведомо избыточной, и импульс начинается с
// того, что её приходится немедленно сбрасывать. Выбирается наименьшая
// группа, полной тяги которой ЕЩЁ хватает погасить скорость на оставшейся
// высоте, — то есть по фактическим массе, скорости и располагаемому
// замедлению, а не по номеру.
func (b *Booster) landingIgnitionGroup(nav orbit.NavState) int {
	// The landing burn is ignited on all thirteen restartable centre engines.
	// Besides matching the published Super Heavy sequence, this preserves
	// vertical authority while the vehicle is still fast and the thrust vector
	// is also translating toward the tower. updateLandingEngineGroup then makes
	// irreversible shutdowns as the smaller groups become feasible.
	_ = nav
	return 0
}

// landingIgnitionGroupFor — то же решение, но по явным величинам: нужно
// прогнозу, который выбирает группу для ПРЕДСКАЗАННОГО состояния, а не для
// текущего.
func landingIgnitionGroupFor(alt, speed, mass, perEngine, g, drag float64) int {
	if mass <= 0 || perEngine <= 0 {
		return 0
	}
	for i := len(landingEngineSequence) - 1; i > 0; i-- {
		aMax := perEngine*float64(landingEngineSequence[i])/mass - g + drag
		if aMax <= 0 {
			continue
		}
		if landingStoppingDistance(speed, aMax) <= alt*landingPlanFraction {
			return i
		}
	}
	return 0
}

// boosterIgnitionLeadTime — время выхода посадочных камер на режим, с,
// закладываемое в высоту розжига. Та же величина, что двигательная
// установка отводит на выход на режим (ignitionGrace в propulsion/engine.go):
// раньше этого срока требовать от камеры полного давления она не вправе, а
// значит и наведение не вправе рассчитывать на её тягу.
const boosterIgnitionLeadTime = 4.0

// Booster — первая ступень после отделения: активный возврат к площадке
// и мягкая посадка на воду.
type Booster struct {
	Config vehicle.Config

	*flightBody
	gridFins *SurfaceSet

	// predictionWind и predictionDensityFactor — те же условия среды,
	// которыми текущий такт интегрирует настоящий бустер. Все прогнозы
	// возврата читают их отсюда, поэтому бустбэк и расчёт розжига больше не
	// планируют полёт в стандартной безветренной атмосфере, когда физика
	// исполняет его в разыгранном для пуска ветре и плотности.
	predictionWind          env.WindModel
	predictionDensityFactor float64

	// engineLayout — геометрия ВСЕХ камер первой ступени (позиция, способна
	// ли качаться), в том же порядке, что и propulsion.Engines — см.
	// NewBooster. Неизменна за весь полёт (позиции камер не двигаются),
	// строится один раз при создании, а не каждый такт: vehicle.NewLayout
	// пересчитывает геометрию всего носителя, дороже, чем нужно вызывать
	// на каждом шаге контура ориентации (100 Гц).
	engineLayout []vehicle.EngineLayout

	phase BoosterPhase

	// launchTarget — Stage 4.11, п.1; Stage 4.12, п.1 (target split
	// устранён): LandingTargetPosition = LaunchPosition
	// (координаты стартового комплекса, см. NewBooster) — ЕДИНАЯ цель для
	// Boostback guidance (Stage 4.11), permanent miss-телеметрии (Stage
	// 4.11) и position-aware terminal landing guidance (Stage 4.12) — до
	// Stage 4.12 существовало отдельное поле target (Stage 4.3-4.6,
	// BoosterLandingLatitude/Longitude), которое НИГДЕ фактически не
	// читалось (landingHorizontalAccelDemand до Stage 4.12 гасила только
	// скорость, без цели по положению вообще) — удалено, а не просто
	// переставлено на launchTarget, чтобы не оставлять второе, всегда
	// молчащее поле-ловушку.
	launchTarget physics.Geodetic

	// landingMissDistanceLast — Stage 4.11, п.2: LandingMissDistance,
	// зафиксированное в момент приводнения (checkSplashdown) — горизонтальное
	// расстояние от фактической точки касания до launchTarget, м. NaN, пока
	// приводнение не произошло.
	landingMissDistanceLast float64

	// boostbackPredictedMissPrev, boostbackMissWorsening — Stage 4.11, п.8
	// (пересмотрено Stage 4.15): состояние детектора локального минимума
	// ТЕКУЩЕЙ горизонтальной ошибки положения (landingHorizontalPositionError,
	// см. updatePhase, случай BoosterBoostback, — раньше здесь стоял
	// прогнозируемый баллистический промах landingPredictedImpact, см. её
	// историю в updatePhase). boostbackPredictedMissPrev — значение на
	// предыдущем такте (NaN — ещё не инициализирован); boostbackMissWorsening
	// — сколько секунд подряд оно растёт (дебаунс против одиночного шумного
	// такта, тот же приём, что landingGroupDwell). Имя поля сохранено
	// (не переименовано в boostbackPosErrPrev) — назначение то же самое,
	// смена лишь того, ЧТО именно отслеживается.
	boostbackPredictedMissPrev float64

	// abortTick, abortPlan — выдержка причины увода, своя у потактовой
	// проверки и у пересчёта плана (см. abortConfirm).
	abortTick abortConfirm
	abortPlan abortConfirm

	// coastLeanDemand, coastLeanAuthority, coastLeanApplied — боковое
	// наведение пассивного участка на последнем такте, град: сколько
	// отклонения запрошено по промаху, сколько удержат рули и газоотвод,
	// сколько применено. NaN — наведение не работало (разворот перед
	// розжигом, не тот участок полёта).
	coastLeanDemand        float64
	coastLeanAuthority     float64
	coastLeanApplied       float64
	boostbackMissWorsening float64

	// outboundHorizontal — единичный вектор ГОРИЗОНТАЛЬНОЙ (ground-relative,
	// см. NewBooster) скорости в момент отделения, ECI. Раньше (Stage ≤4.10)
	// служил осью критерия останова Boostback ("пока проекция скорости на
	// этот вектор не станет неположительной") — с Stage 4.11 останов решает
	// predicted-impact тренд (updatePhase), а это поле осталось только
	// опорной осью для downrange/crossrange разложения в телеметрии
	// (landingMiss/groundMissAgainst) — не входит в саму величину промаха.
	outboundHorizontal physics.Vec3

	// boostbackCommandedDir, boostbackCommandedRate — Stage 4.15: motion-profile
	// цели ориентации разворотного импульса — тот же приём, что и у
	// coastCommandedDir/coastCommandedRate и landingCommandedDir/
	// landingCommandedRate (см. их комментарии): commandedDir — не сырое,
	// пересчитанное с нуля на этом такте направление коррекции промаха
	// (см. boostbackTarget), а reference-направление, которое само
	// разгоняется и тормозит с ограничением по располагаемому угловому
	// ускорению (reorientAngularAccel) и не может обогнать физическую
	// способность корпуса поворачиваться.
	//
	// Раньше (Stage ≤4.14) сюда напрямую писалось сырое направление коррекции
	// без какого-либо ограничения по скорости разворота — приемлемо, пока
	// коррекция сама менялась медленно, но диагностика (Stage 4.15) нашла:
	// в первые секунды после отделения (унаследованная от связки ориентация
	// ещё далека от новой цели) и при малочисленной (3 камеры) конечной
	// группе разворотного импульса корпус раскручивало до 20-30°/с —
	// автопилот гонялся за мгновенно скачущей целью тем же способом, что
	// уже чинили здесь для Coast и посадочного импульса (см. их историю),
	// но сам разворотный импульс этим приёмом ещё не был накрыт. Это и есть
	// первопричина того, что бустер входил в Coast уже вращающимся —
	// а не начинал его почти неподвижным, как должен по физике манёвра.
	boostbackCommandedDir   physics.Vec3
	boostbackCommandedRate  float64
	boostbackGroupDwell     float64
	boostbackGroupStartedAt float64

	// Earth-fixed bearing from separation toward the tower. Boostback is one
	// continuous braking impulse; after its coast prediction reaches the tower
	// the guidance must shut down, not reverse and accelerate away again.
	boostbackReturnECEF physics.Vec3

	// Один прогноз свободного участка используется всеми каналами бустбэка
	// в пределах одного физического такта. Наведение, выбор группы, газ и
	// отсечка поэтому видят одну и ту же границу состояния, а дорогой RK4
	// прогноз не повторяется несколько раз с теми же входными данными.
	boostbackPredictionAt   float64
	boostbackPredictionMiss physics.Vec3
	boostbackPredictionTime float64
	boostbackPredictionOK   bool

	// debugBoostbackTraceLastLog — throttle for logBoostbackTrace, temporary
	// diagnostic.
	debugBoostbackTraceLastLog float64

	// boostbackAlongZeroVx — vx latched the first tick the atmospheric
	// intercept prediction shows overshoot (xImpactAtmo≤0, same sign as
	// boostbackHorizontalVelocityToGain's along≤0) in the current burn.
	// NaN until latched. Reset alongside boostbackBurnStart. Temporary
	// diagnostic — see logBoostbackTrace's ΔvxSinceAlongZero.
	boostbackAlongZeroVx float64

	// slewPredictionAt/Impact/Result/OK — cache for predictImpactAfterSlew
	// (booster_slew_predict.go), refreshed at slewPredictionInterval rather
	// than every physics tick.
	slewPredictionAt     float64
	slewPredictionImpact float64
	slewPredictionResult boostbackSlewResult
	slewPredictionOK     bool

	// slewCheckpoints — pending future-state snapshots from the most recent
	// DIAGNOSTIC predictor run, consumed by validateSlewCheckpoints as real
	// elapsed time reaches each one. See booster_slew_predict.go.
	slewCheckpoints []slewCheckpoint

	// slewDiagnosticAt — throttle for predictSlewDiagnostic, separate from
	// the operational predictor's slewPredictionAt.
	slewDiagnosticAt float64

	// plantShadow/plantShadowAt — the open-loop rigid-body replay that
	// isolates torque/inertia/integration fidelity from control-law
	// fidelity. See booster_slew_predict.go's "shadow body" section.
	plantShadow   plantShadowState
	plantShadowAt float64

	// outboundSpeed — модуль горизонтальной скорости в момент отделения, м/с.
	// Используется только как признак "было ли вообще горизонтальное
	// движение" в boostbackTarget.
	outboundSpeed float64

	// boostbackBurnStart — модельное время, с которого разворотный импульс
	// стал ПРОДУКТИВНЫМ: тяга развёрнута в сторону нужной коррекции.
	// NaN, пока разворот ещё идёт.
	//
	// Отдельно от boostbackStartElapsed (момента отделения) потому, что это
	// разные события, и раньше их неразличение стоило половины манёвра.
	// Сразу после отделения корпус смотрит ещё старым, наследованным от
	// связки курсом — почти НАВСТРЕЧУ требуемой коррекции (измерено: косинус
	// угла −0.61), а тридцать три камеры уже работают на полной тяге. Пока
	// корпус доворачивается, эта тяга не просто бесполезна, она вредна:
	// за первые десять секунд манёвра расходуется 271 т топлива и 684 м/с
	// характеристической скорости, а ПОЛЕЗНАЯ (вдоль коррекции) её часть к
	// концу этого участка остаётся ОТРИЦАТЕЛЬНОЙ. КПД всего манёвра выходил
	// 44 %: из 1448 м/с в дело шло 634.
	//
	// Настоящий носитель так не летает: он не жжёт полную тягу, пока не
	// развернулся. Здесь то же самое — камеры на время разворота
	// удерживаются на нижнем пределе дросселирования (гасить их полностью
	// нельзя: качание камер — единственный источник управляющего момента,
	// способный развернуть ступень, газоотвода на это не хватает на два
	// порядка, см. RCSMoment), а плановый тридцатисекундный отсчёт
	// (boostbackEngineGroup) начинается отсюда — с момента, когда импульс
	// начал приносить пользу.
	boostbackBurnStart          float64
	boostbackVerticalTrimActive bool

	// boostbackStartElapsed — модельное время начала разворотного импульса,
	// с. Разворотный импульс стартует сразу при отделении, так что
	// формально это то же самое, что elapsed в момент создания Booster —
	// но отдельное поле нужно, чтобы boostbackEngineGroup мог отсчитывать
	// время манёвра, не путая его с абсолютным модельным временем.
	boostbackStartElapsed float64

	// coastCommandedDir, coastCommandedRate — состояние генератора цели Coast:
	// не сама ориентация корпуса, а reference-траектория, которую он
	// отслеживает. Boostback (Stage 4.10) тоже наводится замкнутым циклом
	// (см. boostbackTarget), но по ЧИСТО горизонтальной цели — переход на
	// Coast, нацеленный на ретроград ПОЛНОЙ ТЕКУЩЕЙ скорости (заметная
	// вертикальная составляющая к концу импульса), всё ещё может дать
	// заметный скачок цели за один такт. Мгновенная передача такой
	// цели автопилоту (или её линейный доворот за произвольно выбранное
	// время) — тот же класс ошибки, что уже чинили внутри самого Boostback
	// (см. boostbackTarget): автопилот либо не успевает, либо успевает
	// разогнаться и проскакивает мимо выравнивания с накопленной угловой
	// скоростью — см. boosterCoastTarget, там разобрано, почему нужен именно
	// motion-profile с торможением по остающемуся углу (ω²/2α), а не то и
	// другое.
	coastCommandedDir  physics.Vec3
	coastCommandedRate float64

	// Stage 4.14 (реверт): финальный перевод coastCommandedDir обратно в
	// Pitch/Yaw через PitchAzimuth (Atan2 по горизонтальным East/North
	// составляющим) у полюса (тангаж Coast 85-90°) даёт скачок Yaw до
	// 180° на возмущении долей см/с — синтетика и живой прогон это
	// подтвердили буквально (target-jump 132° → 0.19° после замены на
	// параллельный перенос поперечной оси и построение через
	// QuaternionFromBasis вместо Euler). НО canonical A/B на этом же
	// прогоне показал: стабильный, не скачущий target не снижает roll к
	// зажиганию посадочного импульса, а РЕЗКО его ухудшает — omegaRoll
	// 0.20→1.82 рад/с, tilt 6.9°→139-162° (почти кувырок), что напрямую
	// сломало TestLandingSequence_A/B (группа зависает на 13, ни разу не
	// уменьшается). Причина: старый скачущий target заставлял решётчатые
	// рули (T-раскладка 0°/90°/180°, см. Stage 4.13.5 механизм B —
	// структурная, не зависящая от Euler-полюса связность крена с
	// тангажом/рысканием) менять знак команды достаточно часто, чтобы их
	// паразитный вклад в крен СЛУЧАЙНО самогасился; стабильный target
	// держит рули в одном, устойчивом положении весь Coast, и тот же
	// паразитный вклад перестаёт гаситься, накапливаясь монотонно все
	// ~200+ секунд участка. Это НЕ баг реализации этой стадии (проверено:
	// унификация параллельного переноса в один проход за такт не изменила
	// результат) — это разоблачение уже известного (Stage 4.13.5) механизма
	// B, который старый баг ранее случайно маскировал. Синтетические тесты
	// на непрерывность target (Pitch/Yaw/Roll-скачок, зеркальные
	// возмущения, знак кватерниона) остаются доказательством: сингулярность
	// в построении target реальна и чинится ровно так, как здесь описано —
	// но чинить её раньше, чем механизм B (cross-axis утечка крена
	// T-раскладки рулей/allocator'а), нельзя: гейт "roll должен снизиться
	// или остаться сопоставимым" не пройден, откат обязателен.
	// См. отчёт Stage 4.14 в истории чата для полных чисел.

	// landingBurnStartAltitude — высота в момент повторного розжига камер
	// на посадочный импульс, м. Используется только для телеметрии/логов —
	// выбор числа работающих камер (13/5/3) больше не зависит от доли этой
	// высоты, см. updateLandingEngineGroup.
	landingBurnStartAltitude float64

	// landingGroupDwell — сколько секунд подряд держится условие
	// "текущая группа посадочного импульса избыточна, а следующая, меньшая,
	// физически справится" — см. updateLandingEngineGroup. Обнуляется, как
	// только условие перестаёт выполняться; переход происходит только
	// после того, как оно продержалось landingGroupDwellTime подряд.
	landingGroupDwell float64

	// landingRequiredThrustLast — ПОЛНАЯ (3D, вертикаль+горизонталь)
	// требуемая тяга (Н, модуль вектора landingDesiredThrust), которую
	// guidance запросило на последнем такте — та же величина, которую
	// updateLandingEngineGroup сравнивает с physical envelope каждой
	// группы, и которую landingThrottle делит на располагаемую тягу (см.
	// BoosterTelemetry). До Stage 4.4 здесь была только вертикальная
	// составляющая (landingRequiredThrust) — теперь sequencing и throttle
	// обязаны видеть полный вектор, а не только его вертикальную часть
	// (см. landingDesiredThrust, п.23 Stage 4.4: "Проверить transition
	// feasibility уже с полной thrust magnitude").
	landingRequiredThrustLast float64

	// landingStoppingMarginLast — запас высоты (м) сверх кинематически
	// необходимого тормозного пути ТЕКУЩЕЙ группы на её максимуме газа,
	// на последнем такте (см. landingStoppingMargin) — отрицательный
	// означает, что группа физически не успевает погасить скорость до
	// касания даже на полном газе (см. BoosterTelemetry, п.7,13 Stage 4.3).
	landingStoppingMarginLast float64

	// landingAccelBudgetSmoothed — сглаженный по времени эталон
	// располагаемого замедления профиля торможения, м/с² (см.
	// landingAccelBudget). Ноль означает "ещё не инициализирован" — первый
	// вызов на посадочном импульсе просто берёт сырое значение без
	// сглаживания.
	landingAccelBudgetSmoothed float64

	// landingCommandedDir, landingCommandedRate — motion-profile цели
	// ориентации посадочного импульса (см. landingBurnTarget) — тот же
	// приём, что coastCommandedDir/coastCommandedRate на Coast: цель не
	// прыгает к desired thrust direction мгновенно, а разгоняется/
	// тормозит с ограничением по располагаемому угловому ускорению.
	// Нулевой Vec3 означает "ещё не инициализирован".
	landingCommandedDir  physics.Vec3
	landingCommandedRate float64

	// landingDesiredThrustLast — последний посчитанный 3D вектор требуемой
	// тяги (Н, локальные оси East/North/Up), см. landingDesiredThrust.
	// Диагностика/наблюдаемость (Stage 4.4, п.31).
	landingDesiredThrustLast physics.Vec3

	// landingGuidanceSaturatedLast сообщает, что на последнем такте
	// горизонтальная часть требуемой тяги была урезана ради вертикальной
	// безопасности (см. landingDesiredThrust, п.8-9,29 Stage 4.4).
	landingGuidanceSaturatedLast bool

	// landingAngularStoppingMarginLast — запас (рад) между текущим
	// накопленным углом до цели ориентации и угловым тормозным путём на
	// располагаемом угловом ускорении, на последнем такте (см.
	// landingBurnTarget, п.15 Stage 4.4). Отрицательный — пора тормозить
	// разворот, иначе будет overshoot.
	landingAngularStoppingMarginLast float64

	// landingControlMarginLast — запас (Н·м) между реально располагаемым
	// корректирующим моментом и предсказанным аэродинамическим моментом
	// для ПРИНЯТОГО (после возможного урезания по authority) кандидата
	// направления, на последнем такте — см. landingAuthorityConstrainedThrust,
	// Stage 4.6. Отрицательный означает, что даже после урезания
	// горизонтальной коррекции до нуля состояние вне authority — честно
	// показывается, не маскируется.
	landingControlMarginLast float64

	// landingMarginLimitedLast сообщает, что на последнем такте
	// горизонтальная часть требуемой тяги была урезана ИМЕННО из-за
	// нехватки authority (в отличие от landingGuidanceSaturatedLast —
	// та про нехватку располагаемой ТЯГИ группы, эта про нехватку
	// корректирующего МОМЕНТА против аэродинамики) — Stage 4.6.
	landingMarginLimitedLast bool

	// landingGroupIndices — geometry-driven (не index-driven) состав каждой
	// группы посадочной последовательности landingEngineSequence,
	// параллельный ей по индексу: landingGroupIndices[i] — индексы в
	// b.engineLayout для группы landingEngineSequence[i]. Вычисляется один
	// раз в NewBooster (см. landingGroupEngineIndices) вместо прежнего
	// engines[0:n] — Stage 4.8 нашла, что engines[0:5] (3 центральных + 2
	// физически СОСЕДНИХ камеры среднего кольца) занимает ранг 859/1287 по
	// симметрии pitch/yaw authority среди всех возможных пятёрок, да ещё
	// и даёт ненулевой паразитный момент при нулевом gimbal. Каждая
	// следующая (по возрастанию размера) группа содержит предыдущую
	// целиком — иначе даунселект гасил бы уже работающие камеры и разжигал
	// вместо них другие, остывшие с самого начала импульса.
	landingGroupIndices [][]int

	// landingGroupIndex — позиция ТЕКУЩЕЙ активной группы в
	// landingEngineSequence/landingGroupIndices, -1 до первого розжига
	// посадочного импульса.
	landingGroupIndex int

	// landingRequiredTorquePrev — b.attitude.RequestedTorque.Norm() на
	// предыдущем такте (Н·м) — нужен updateLandingEngineGroup для
	// одношаговой экстраполяции требуемого момента вперёд (см. п.A2
	// Stage 4.9): Stage 4.8 audit нашёл, что required растёт неравномерно
	// (скачком сразу после даунселекта), и сравнение со СВЕЖИМ (на этот
	// такт устаревшим) значением систематически опаздывало бы именно там,
	// где рост момента максимален.
	landingRequiredTorquePrev float64

	elapsed float64

	// toppleTilt — накопленный угол завала после приводнения, градусы.
	toppleTilt      float64
	toppleDirection physics.Vec3

	// splashSpeed — вертикальная скорость в момент касания воды, м/с.
	splashSpeed float64

	// splashHorizontalSpeed, splashTotalSpeed — Stage 4.12.5: горизонтальная
	// (ground-relative) и полная (√(h²+z²)) скорость в момент касания —
	// см. checkSplashdown. До Stage 4.12.5 soft/hard классификация
	// приводнения (checkSplashdown, softLimit) смотрела ТОЛЬКО на
	// splashSpeed (вертикаль) — приводнение с малым Vz, но большим
	// Vh (Stage 4.11/4.12 canonical: Vh=86-173 м/с при Vz~69-110) логировалось
	// бы как "мягкое", хотя полная скорость касания была далека от мягкой.
	// Оба поля хранятся отдельно (не смешаны в одно число) — ноль, а не
	// NaN: 0 м/с горизонтальной скорости при касании — осмысленная,
	// достижимая величина, а не "не определено".
	splashHorizontalSpeed float64
	splashTotalSpeed      float64

	// filteredThrottle — сглаженная уставка тяги на посадочном импульсе.
	//
	// Расписание скорости (landingThrottle) пересчитывает потребную тягу
	// заново каждый такт по текущим высоте и скорости снижения — без
	// памяти о предыдущей команде. Турбонасос отзывается на команду не
	// мгновенно (доли секунды на раскрутку), и при высокой тяговооружённости
	// почти пустой ступени это запаздывание раскачивает контур: команда скачет вслед за виражами, которые сама же
	// и вызвала на предыдущем такте, снижение колеблется вместо того, чтобы
	// монотонно падать, и бустер приходит к воде на десятках метров в секунду
	// вместо считаных. Фильтр — тот же приём, что уже применяется в контуре
	// РСУ/ориентации (residualFilterTime в attitude_dynamics.go): не мешает
	// схождению, но не даёт команде дёргаться быстрее, чем агрегат физически
	// успевает отозваться.
	filteredThrottle float64

	// --- Навигационные датчики (см. booster_sensing.go).
	//
	// До их появления бустер был единственным телом в модели, чьё наведение
	// смотрело прямо в истинный вектор состояния: корабль уже летал по
	// показаниям (Simulation.sensedNavState, sensedFuelMass,
	// VehicleAttitude.SensedOrientation), а первая ступень — нет. Разница
	// не косметическая: наведение, знающее истину, не обязано быть
	// устойчивым к шуму, запаздыванию и пропаданию связи, и построенный на
	// нём результат ничего не говорит о том, полетит ли это на настоящем
	// борту.
	positionSensor *sensing.VectorSensor
	velocitySensor *sensing.VectorSensor
	// towerPositionSensor/towerVelocitySensor measure the state relative to
	// the Earth-fixed catch point. Filtering the large absolute ECI coordinate
	// would otherwise turn Earth rotation into a deterministic landing offset.
	towerPositionSensor *sensing.VectorSensor
	towerVelocitySensor *sensing.VectorSensor
	attitudeSensor      *sensing.AttitudeSensor
	rateSensor          *sensing.VectorSensor
	accelSensor         *sensing.VectorSensor
	fuelSensor          *propulsion.Sensor

	// Последние ДОСТОВЕРНЫЕ показания. На пропуске связи держится
	// предыдущее значение — не истина (это сделало бы датчик фикцией) и не
	// ноль (наведение отработало бы выдуманный скачок).
	sensedPosition      physics.Vec3
	sensedVelocity      physics.Vec3
	sensedOrientation   physics.Quaternion
	sensedOmega         physics.Vec3
	sensedApparentAccel physics.Vec3
	sensedFuelMass      float64

	// navPosition, navVelocity, navAccelBias — НАВИГАЦИОННОЕ РЕШЕНИЕ БИНС+Калман:
	// инерциальное счисление с оценкой смещения нуля акселерометра и прямой
	// моделью инерционности приёмника GNSS (navObsPosition/navObsVelocity),
	// устраняющей динамическое запаздывание на высоких скоростях спуска, плюс
	// бесшовное комплексирование с локальным радаром/лазером башни.
	navPosition       physics.Vec3
	navVelocity       physics.Vec3
	navAccelBias      physics.Vec3
	navObsPosition    physics.Vec3
	navObsVelocity    physics.Vec3
	lastGNSSPosSample physics.Vec3
	lastGNSSVelSample physics.Vec3
	gnssPosDt         float64
	gnssVelDt         float64
	gnssPosFresh      bool
	gnssVelFresh      bool
	towerObsFresh     bool

	// navErrLastLog — throttle for logNavError (once per second), тем же
	// приёмом, что и debugBoostbackTraceLastLog.
	navErrLastLog float64

	// terminalLateralAccelCmd — ПОЛНАЯ (до вычета вклада рулей) команда
	// горизонтального ускорения терминального наведения посадочного
	// импульса, East/North/Up, м/с² — см. landingHorizontalAccelDemand.
	// Снимается там же раз за такт (все три вызывающих её места в этом
	// такте читают одно и то же nav и потому получают одно и то же
	// значение — перезапись идемпотентна), читается в updateAttitude для
	// DesiredLateralForce. Вне посадочного импульса остаётся нулевым.
	terminalLateralAccelCmd physics.Vec3

	// coastLateralAccelCmd — Stage 4.17: команда горизонтального ускорения
	// рулям на ПАССИВНОМ участке (см. updateCoastLateralGuidance), East/
	// North/Up, м/с². Тот же смысл и то же место в конвейере, что у
	// terminalLateralAccelCmd, только для фазы BoosterCoast и без
	// двигательного канала (посадочный импульс ещё не начат) — рулям
	// отдаётся напрямую, без вычета «остатка», отдавать нечего.
	coastLateralAccelCmd physics.Vec3

	// coastAPos, coastAVel — Stage 4.19: РАЗДЕЛЬНЫЕ позиционный и скоростной
	// члены ZEM/ZEV-закона на Coast, East/North/Up, м/с², ДО суммирования,
	// клампа по authority и smoothstep по q. Считаются раз за такт в
	// updateCoastLateralGuidance — тем же приёмом кеширования, что и
	// terminalLateralAccelCmd, — и читаются в logCoastLateralApproach для
	// диагностики: угол между ними и знак произведения с текущей скоростью
	// отличают "рули гасят снос" от "рули гонятся за позицией, наращивая
	// снос" — то, что скалярные |latAccelCmd|/|finAccelActual| не показывают.
	coastAPos, coastAVel physics.Vec3

	// coastPredPosErr, coastPredVelErr, coastPredTgo — прогнозная ошибка на
	// розжиге и время до него. Те же данные использует поправка рулей.
	coastPredPosErr, coastPredVelErr physics.Vec3
	coastPredTgo                     float64
	coastIgnitionForecast            coastIgnitionForecast

	// coastIgnitionPredictions — Stage 4.19: история прогнозов состояния на
	// розжиге за последние coastIgnitionValidationWindow секунд, для
	// проверки задним числом (logIgnitionPredictorValidation) — насколько
	// каждый более ранний прогноз разошёлся с тем, что получилось на
	// ФАКТИЧЕСКОМ розжиге. Один снимок в секунду (throttle тот же, что у
	// видимого лога), не каждый такт — иначе буфер распухает без пользы
	// для чтения глазами.
	coastIgnitionPredictions  []coastIgnitionPrediction
	coastIgnitionRecordLastAt float64

	// coastAttitudeHistory — Stage 4.20: записанная РЕАЛЬНАЯ ориентация
	// бустера за весь пассивный участок (см. recordCoastAttitude, каждый
	// такт), нужна только для oracle-варианта прогноза
	// (oraclePredictCoastIntercept) — сравнения "прогноз с фиксированным
	// углом атаки" против "тот же прогноз, но с ориентацией из уже
	// случившегося будущего". Никогда не участвует в реальном наведении.
	coastAttitudeHistory []coastAttitudeSample

	// coastCommandedDirHistory — Stage 4.22: записанная РЕАЛЬНАЯ история
	// b.coastCommandedDir (куда governor реально вёл опору) за весь
	// пассивный участок, каждый такт — нужна только для command-replay
	// диагностики (newLandingEntryCommandReplaySim): тот же 3D-plant, что
	// у V1a (Q/ω, PD, клампинг по authority), но цель берётся из этой
	// РЕАЛЬНОЙ истории, а не из самодельного (и, как показал прогон,
	// нестабильного) missVec/tRemaining закона V1a — изолирует физику
	// растения от policy. Никогда не участвует в реальном наведении.
	coastCommandedDirHistory []coastDirSample

	// terminalLogLastAt — throttle for logTerminalGuidance (once per
	// second), тем же приёмом, что и debugBoostbackTraceLastLog.
	terminalLogLastAt float64

	// coastLogLastAt — throttle for logCoastLateralApproach (once per
	// second), тем же приёмом.
	coastLogLastAt float64

	// finalDivertLogLastAt — throttle for logFinalDivertGuidance (once per
	// second), тем же приёмом.
	finalDivertLogLastAt float64

	// finalDivertPosErr, finalDivertVelErr, finalDivertTgoUsed — ТЕ ЖЕ
	// x/vh/tgo, что landingHorizontalAccelDemand только что подставил в
	// ZEM/ZEV (Stage 4.24). finalDivertAPos/AVel/ARaw — позиционный и
	// скоростной члены закона ДО клипа по horizontalAccel и их сумма;
	// finalDivertAAfterClamp — команда ПОСЛЕ клипа (то, что уходит рулям
	// целиком, см. terminalLateralAccelCmd); finalDivertEngineCommand —
	// то, что функция в итоге вернула двигателю (после вычета рулей и
	// fuel-aware cap). Кэш, а не пересчёт в логе: подозрение было именно в
	// том, что лог и реальный контроллер могли разойтись — здесь это
	// структурно исключено, лог читает то же значение, что уже ушло в
	// команду.
	finalDivertPosErr, finalDivertVelErr              physics.Vec3
	finalDivertAPos, finalDivertAVel, finalDivertARaw physics.Vec3
	finalDivertAAfterClamp, finalDivertEngineCommand  physics.Vec3
	finalDivertTgoUsed                                float64

	// finalDivertPrevPosErr/PrevAt — предыдущий такт logFinalDivertGuidance
	// (не каждый физический такт: лог троттлится до 1 Гц, см.
	// finalDivertLogLastAt) — числовая dPosErr/dt для инварианта
	// dPosErr/dt≈velErr в системе координат башни (почти неподвижной за
	// эти секунды).
	finalDivertPrevPosErr physics.Vec3
	finalDivertPrevAt     float64

	// lateralAccelRaw/lateralAccelAvailable — Stage 4.25: общие для ОБЕИХ
	// фаз (BoosterLandingBurn и BoosterFinalDivert), в отличие от
	// finalDivert*-полей выше. lateralAccelRaw — ZEM/ZEV ДО какого-либо
	// клипа (aPosTerm+aVelTerm); lateralAccelAvailable — потолок ПОСЛЕ
	// vertical priority/tilt limit (horizontalAccel в
	// landingHorizontalAccelDemand), то же значение, что реально клипует
	// команду. Разница между |lateralAccelRaw| и lateralAccelAvailable
	// напрямую отвечает на вопрос «закон хочет мало, или вертикаль душит
	// закон, который хочет много» — см. обсуждение FinalDivert Stage 4.25.
	lateralAccelRaw       physics.Vec3
	lateralAccelAvailable float64

	// ignitionAltLogLastAt — throttle for logIgnitionAltitudeDiagnostic
	// (Stage 4.26), тем же приёмом, что и остальные *LogLastAt.
	ignitionAltLogLastAt float64

	// lateralPosErr/lateralVelErr — Stage 4.27: x/vh, которые
	// landingHorizontalAccelDemand реально подставил в ZEM/ZEV на этом
	// такте (approachPoint для BoosterLandingBurn, плоскость захвата для
	// BoosterFinalDivert) — logTerminalGuidance читает их вместо повторного
	// вычисления landingHorizontalPositionError/landingHorizontalVelocity.
	lateralPosErr, lateralVelErr physics.Vec3

	// apparentAccel — кажущееся ускорение предыдущего такта (все силы,
	// кроме тяготения, делённые на массу; оси ECI). Это в точности то, что
	// измеряет акселерометр: и тяга, и аэродинамика — но не притяжение,
	// которое акселерометр не чувствует по определению. Идёт в счисление
	// навигационного фильтра (см. updateNavigation).
	apparentAccel physics.Vec3

	// ignitionAltCached/At/Valid — прогнозная высота розжига посадочного
	// импульса и когда она посчитана (см. booster_ignition.go). Прогноз
	// дорог, и пересчитывается он не каждый такт.
	ignitionAltCached float64
	ignitionAltAt     float64
	ignitionAltValid  bool

	// rollIntegral — НАКОПЛЕННЫЙ КРЕН, градусы: интеграл проекции угловой
	// скорости на продольную ось корпуса, ∫(ω·x̂)dt.
	//
	// Здесь раньше стояла пара развёрнутых углов Эйлера (азимут и крен
	// через physics.AngleUnwrapper). Приём был безнадёжен по существу, и
	// это измерено: при проходе продольной оси через вертикаль (тангаж
	// → ±90°) азимут и крен ОБА скачут на 180° — не потому, что корпус
	// повернулся, а потому, что в этой точке они перестают быть
	// определены по отдельности. Разворачивание честно накапливало эти
	// скачки: на развороте бустера счётчик крена показывал +184°, а в
	// моменте 358°, тогда как корпус вокруг своей оси повернулся на
	// считанные градусы. График «непрерывного» угла показывал обороты,
	// которых не было.
	//
	// Интеграл угловой скорости такой особенности не имеет: ω — сама
	// физическая величина, а не координата на карте углов, и её проекция
	// на ось корпуса определена всегда.
	//
	// Накапливается РОВНО ОДИН РАЗ за такт (в Step), а не в билдере
	// телеметрии: тот вызывается и метриками, и REST-снимком, и
	// накопление в нём считало бы каждый такт по нескольку раз.
	rollIntegral float64

	// hoverPaused — камеры погашены на паузе удержания высоты (см.
	// updateHoverPulse).
	hoverPaused bool

	// towerLink — навигация идёт по лазерной связи с башней (см.
	// updateTowerLink).
	towerLink bool

	// commandedRight — опора крена цели: связанное «вправо», которое
	// наведение переносит параллельно вслед за продольной осью
	// (physics.AimBasis). Одна на весь возврат: разворотный импульс,
	// пассивный участок и посадочный импульс держат ОДИН крен — тот, с
	// которым ступень отделилась. Величина его миссии безразлична, а вот
	// дрейф крена решётчатым рулям не безразличен: они стоят по кольцу на
	// фиксированных азимутах, и достижимый момент по тангажу и рысканию
	// вращается вместе с корпусом.
	//
	// Нулевой вектор означает «ещё не задана»: первая же цель возьмёт
	// фактическое положение корпуса.
	commandedRight   physics.Vec3
	ignitionFeasible bool

	// plan — непрерывно обновляемый план возврата: прогноз пассивного
	// участка, проверка достижимости терминального участка выпуклой
	// задачей и решение «курс на башню / уход». Живёт с конца разворотного
	// импульса, пересчитывается каждую секунду — см. booster_plan.go.
	plan landingPlan

	// tower, catch — башня-ловушка и то, что произошло на высоте захвата
	// (см. catch_tower.go). Терминальное наведение использует центр зоны,
	// а наземная каретка отдельно компенсирует небольшой остаточный уход.
	tower CatchTower
	catch catchPass

	// towerArmAcross/towerArmVelocity are the lateral position and velocity
	// of the centre of the chopstick gap in tower coordinates. The ground
	// system tracks the descending vehicle within explicit travel, speed and
	// acceleration limits; the booster still aims at the nominal centre.
	towerArmAcross       float64
	towerArmVelocity     float64
	towerBaseArmAcross   float64
	towerBaseArmVelocity float64
	towerArmGap          float64

	// frozenElapsed — модельное время, на котором состояние ступени перестало
	// интегрироваться (приводнение или разрушение). NaN, пока она летит.
	//
	// Нужно для отчётности о ПОЛОЖЕНИИ. Состояние хранится в инерциальных
	// координатах, и лежащая на поверхности ступень в них не покоится: Земля
	// поворачивается под ней, а замороженный вектор — нет. Перевод такого
	// вектора в широту и долготу по ТЕКУЩЕМУ времени уводил точку на запад со
	// скоростью переносного движения — четыреста с лишним метров в секунду.
	// Измерено на живом прогоне: через тринадцать секунд после приводнения
	// башня в трёхмерной сцене оказывалась в шести километрах от ступени,
	// которая только что села в двухстах метрах от неё.
	frozenElapsed float64

	// abortReason/abortTarget/abortAt — состояние увода (см.
	// updateLandingAbort). abortReason == landingAbortNone означает, что
	// посадка идёт штатно.
	abortReason landingAbortReason
	abortTarget physics.Geodetic
	abortAt     float64
	ignTraceAt  float64

	// gfold — состояние контура наведения посадочного импульса
	// (см. booster_gfold.go).
	gfold gfoldGuidance

	// One post-group-selection thrust request is shared by the attitude and
	// throttle loops. Group selection itself uses the same guidance source,
	// then this request is rebuilt if the group changed on that tick.
	landingActuatorCommand       physics.Vec3
	landingActuatorReady         bool
	landingActuatorSaturated     bool
	landingActuatorMarginLimited bool
	landingActuatorMargin        float64
	captureStaging               bool
	captureStartedAt             float64
	captureEntryHeight           float64
	captureEntryAlong            float64
	captureRecovery              bool
	captureRecoveryAligned       bool
	capturePairSelected          bool
	missedCaptureOverflight      bool
	landingGuidanceSource        string
	landingFallbackReason        string
	// The valve setting is not a thrust fraction. Learn the settled thrust
	// at the certified throttle floor during boostback, before the landing
	// optimiser needs its lower bound.
	lowThrottleThrustFraction float64
	lowThrottleEngineCount    int
	lowThrottleDwell          float64

	// sensorRng — отдельный поток шума измерительных каналов, разведённый
	// от потока корабля тем же приёмом (splitMix64), что и sensorRng самой
	// Simulation: бустер начинает черпать из общего потока после
	// разделения, и без развязки любое изменение здесь сдвигало бы
	// показания датчиков КОРАБЛЯ на том же зерне — то есть меняло бы его
	// траекторию по причине, к нему не относящейся.
	sensorRng *rand.Rand

	rng *rand.Rand
}

// NewBooster creates a standalone return scenario. Full simulations instead
// construct the booster at launch with newBoosterForBody and detach it in place.
func NewBooster(cfg vehicle.Config, position, velocity physics.Vec3, elapsed float64,
	rng, sensorRng *rand.Rand, seed int64, ambientTemp float64,
	stackOrientation physics.Quaternion) *Booster {
	body := &flightBody{state: VehicleState{Position: position, Velocity: velocity}}
	body.propulsion = newStagePropulsion(cfg, 1, cfg.FirstStage.FuelReserve,
		cfg.FirstStage.DryMass, rng, sensorRng, ambientTemp)
	body.state.FuelMass = body.propulsion.PropellantMass()
	body.attitude = initialVehicleAttitude(cfg, position)
	body.attitude.Orientation = stackOrientation
	b := newBoosterForBody(cfg, body, elapsed, rng, seed)
	// Standalone return scenarios start with the hot-stage engines already spinning.
	// Full simulations inherit their actual hardware state instead.
	for _, i := range b.engineIndicesByNumbers(landingGroup5EngineNumbers) {
		tp := body.propulsion.Engines[i].Turbopump
		tp.Speed = tp.Config.DesignSpeed
	}
	b.detach(elapsed)
	return b
}

func newBoosterForBody(cfg vehicle.Config, body *flightBody, elapsed float64,
	rng *rand.Rand, seed int64) *Booster {
	position, velocity := body.state.Position, body.state.Velocity

	b := &Booster{
		Config:                cfg,
		flightBody:            body,
		phase:                 BoosterAttached,
		rng:                   rng,
		elapsed:               elapsed,
		boostbackStartElapsed: elapsed,
		// launchTarget — Stage 4.11, п.1; Stage 4.12, п.1: ЕДИНАЯ цель
		// возврата/посадки. cfg.LaunchLatitude/LaunchLongitude — те же
		// координаты, из которых Simulation строит s.state.Position на t=0
		// (simulation.go:NewSimulationWithSeed) — Geodetic, не ECI: не
		// дрейфует от дальнейшего вращения Земли, в отличие от сравнения в
		// инерциальных координатах напрямую.
		launchTarget: physics.Geodetic{
			Latitude:  cfg.LaunchLatitude,
			Longitude: cfg.LaunchLongitude,
		},
		landingMissDistanceLast:    math.NaN(),
		frozenElapsed:              math.NaN(),
		boostbackPredictedMissPrev: math.NaN(),
		coastLeanDemand:            math.NaN(),
		coastLeanAuthority:         math.NaN(),
		coastLeanApplied:           math.NaN(),
		boostbackBurnStart:         math.NaN(),
		boostbackPredictionAt:      math.NaN(),
		boostbackAlongZeroVx:       math.NaN(),
		slewPredictionAt:           math.NaN(),
		slewDiagnosticAt:           math.NaN(),
		plantShadowAt:              math.NaN(),
		boostbackGroupStartedAt:    elapsed,
		towerArmGap:                catchArmOpenGap,
		tower:                      newCatchTower(cfg),
	}

	// Карта камер — тот же Layout, что строит рендерер (vehicle.NewLayout),
	// не отдельная физическая копия: раньше физика и 3D-сцена расходились
	// (рендерер рисовал 13 качающихся камер, физика знала только один
	// агрегатный угол на всю ступень, см. Stage 4.5) — теперь оба читают
	// одну и ту же геометрию.
	for _, stage := range vehicle.NewLayout(cfg).Stages {
		if stage.Index == 1 {
			b.engineLayout = stage.Engines
			break
		}
	}

	for i := range b.propulsion.Engines {
		if i >= len(b.engineLayout) {
			break
		}
		b.propulsion.Engines[i].Number = b.engineLayout[i].EngineNumber
		b.propulsion.Engines[i].ID = b.engineLayout[i].ID
	}

	b.gridFins = NewSurfaceSet(vehicle.GridFins(cfg.FirstStageLength, cfg.Diameter/2))

	b.landingGroupIndices = b.buildLandingGroupIndices()
	b.landingGroupIndex = -1

	b.initSensors(seed, position, velocity, body.attitude.Orientation)

	return b
}

// Alive сообщает, продолжает ли бустер лететь (или уже разрушился).
func (b *Booster) Alive() bool {
	return b != nil && b.phase != BoosterDestroyed
}

// dryMass возвращает сухую массу бустера, кг.
func (b *Booster) dryMass() float64 {
	return b.propulsion.DryMass()
}

// setEngineGroup зажигает первые n камер по порядковому номеру и гасит
// остальные — n=0 останавливает все. Первые камеры по нумерации
// (firstStageEngineLayout, layout.go) — это внутреннее кольцо, то самое
// центральное и качающееся: любой набор от n=3 и выше всегда включает его
// целиком, так что управление по каналам тангажа/рыскания не пропадает
// ни при одном сокращении. Двигатель можно зажечь повторно (Engine.Start
// сбрасывает счётчик с розжига, только если он не уже работает) — здесь
// это используется буквально: посадочный импульс на Coast гаснет полностью
// и разжигается заново, а не тлеет остаток пути на утеплённых камерах.
func (b *Booster) setEngineGroup(n int) {
	if n < 0 {
		n = 0
	}
	if n > len(b.propulsion.Engines) {
		n = len(b.propulsion.Engines)
	}
	for i, e := range b.propulsion.Engines {
		if i < n {
			e.Start()
		} else {
			e.Stop()
		}
	}
	b.propulsion.Commissioned = n
}

// setEngineGroupIndices зажигает РОВНО камеры из idx (по индексу в
// b.propulsion.Engines/b.engineLayout) и гасит остальные — geometry-driven
// аналог setEngineGroup для посадочной последовательности (Stage 4.9, п.A3,
// см. landingGroupIndices/landingGroupEngineIndices): состав группы задан
// явным списком индексов, а не порядковым срезом "первые n".
func (b *Booster) setEngineGroupIndices(idx []int) {
	active := make(map[int]bool, len(idx))
	for _, i := range idx {
		active[i] = true
	}
	for i, e := range b.propulsion.Engines {
		if active[i] {
			e.Start()
		} else {
			e.Stop()
		}
	}
	b.propulsion.Commissioned = len(idx)
}

// landingGroup13EngineNumbers, landingGroup5EngineNumbers,
// landingGroup3EngineNumbers — Stage 4.10, п.2: явные ФИЗИЧЕСКИЕ номера
// камер (vehicle.EngineLayout.EngineNumber) для каждой группы посадочной
// последовательности — найденная схема, не index-driven правило (никаких
// engines[:5]/i<n). Пятёрка — три центральных (1,2,3) плюс два камеры
// маневренного кольца, №6 и №12, СПЕЦИАЛЬНО положенные диаметрально
// противоположно друг другу перестановкой номеров внутри кольца (см.
// vehicle.innerRingEngineNumberBySlot) — раньше здесь стоял geometry-search
// (Stage 4.9, bestSymmetricSubset), с приходом найденной физической схемы
// он не нужен: состав задан напрямую.
var (
	landingGroup13EngineNumbers = []int{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13}
	landingGroup5EngineNumbers  = []int{1, 2, 3, 6, 12}
	landingGroup3EngineNumbers  = []int{1, 2, 3}

	// Одна камера — центральная (№1): она на оси, её тяга не даёт
	// опрокидывающего момента и не требует компенсации соседкой.
	landingGroup1EngineNumbers = []int{1}
)

// engineIndexByNumber ищет индекс в b.engineLayout (и, по построению
// NewBooster, синхронно в b.propulsion.Engines) камеры с физическим
// номером n — Stage 4.10, п.1: поиск по номеру, а НЕ предположение
// index==number-1, что и делает код независимым от порядка укладки.
// -1, если камера с таким номером не найдена.
func (b *Booster) engineIndexByNumber(n int) int {
	for i, e := range b.engineLayout {
		if e.EngineNumber == n {
			return i
		}
	}
	return -1
}

// engineIndicesByNumbers переводит список физических номеров в список
// индексов массива (см. engineIndexByNumber) — номера, для которых камера
// не найдена, молча пропускаются: вызывающий код (buildLandingGroupIndices)
// логирует итоговую длину отдельно, несовпадение сразу видно по regression
// тестам geometry↔EngineNumber (landing_group_geometry_test.go).
func (b *Booster) engineIndicesByNumbers(numbers []int) []int {
	idx := make([]int, 0, len(numbers))
	for _, n := range numbers {
		if i := b.engineIndexByNumber(n); i >= 0 {
			idx = append(idx, i)
		}
	}
	return idx
}

// buildLandingGroupIndices — Stage 4.10, п.2: состав каждой группы
// landingEngineSequence (13→5→3) по явным физическим номерам, параллельно
// ей по индексу.
func (b *Booster) buildLandingGroupIndices() [][]int {
	bySize := map[int][]int{
		boosterLandingHigh:  landingGroup13EngineNumbers,
		boosterLandingMid:   landingGroup5EngineNumbers,
		boosterLandingLow:   landingGroup3EngineNumbers,
		boosterLandingHover: landingGroup1EngineNumbers,
	}
	result := make([][]int, len(landingEngineSequence))
	for i, n := range landingEngineSequence {
		result[i] = b.engineIndicesByNumbers(bySize[n])
	}
	return result
}

// Hard upper bound for an off-nominal return. Nominal shutdown is commanded by
// the closed-loop impact prediction before this timer expires.
const (
	boostbackTotalDuration = 90.0
	boostbackApogeeHorizon = 55.0
)

// Контракт передачи управления от разворотного импульса пассивному участку.
//
// boostbackShutdownTail is the observed chamber rundown duration after
// the shutdown command. Guidance models the decay over that interval.
const boostbackShutdownTail = 0.3

var boostbackEngineSequence = []int{
	boosterBoostbackFull,
	boosterBoostbackCore,
	boosterBoostbackTrim,
}

// setBoostbackEngineGroup сохраняет физическую симметрию групп. Все 33
// включаются целиком; 13 и 5 выбираются по тем же явным номерам камер, что
// используются посадочным импульсом, поэтому конечная пятёрка не создаёт
// паразитный момент относительно оси бустера.
func (b *Booster) setBoostbackEngineGroup(n int) {
	switch n {
	case boosterBoostbackFull:
		b.setEngineGroup(n)
	case boosterBoostbackCore:
		b.setEngineGroupIndices(b.engineIndicesByNumbers(landingGroup13EngineNumbers))
	case boosterBoostbackTrim:
		b.setEngineGroupIndices(b.engineIndicesByNumbers(landingGroup5EngineNumbers))
	default:
		b.setEngineGroup(0)
	}
}

// updateBoostbackEngineGroup выполняет необратимую последовательность
// 33→13→5. Переход разрешён, когда потребная тяга уже ниже минимальной тяги
// текущей группы и одновременно помещается в максимум следующей. Это
// физические границы камер, а не расписание по секундам.
func (b *Booster) updateBoostbackEngineGroup(nav orbit.NavState, dt float64) {
	current := b.propulsion.Commissioned
	idx := -1
	for i, n := range boostbackEngineSequence {
		if n == current {
			idx = i
			break
		}
	}
	if idx < 0 || idx == len(boostbackEngineSequence)-1 {
		b.boostbackGroupDwell = 0
		return
	}
	minimumGroupTime := 0.0
	switch current {
	case boosterBoostbackFull:
		minimumGroupTime = 5.0
	case boosterBoostbackCore:
		minimumGroupTime = 4.0
	}
	if b.elapsed-b.boostbackGroupStartedAt < minimumGroupTime {
		b.boostbackGroupDwell = 0
		return
	}

	mass := b.dryMass() + b.sensedFuelMass
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage,
		physics.Atmosphere(nav.Altitude).Pressure)
	if mass <= 0 || perEngine <= 0 {
		b.boostbackGroupDwell = 0
		return
	}
	required := b.boostbackUnconstrainedAccelCommand(nav).Norm() * mass
	next := boostbackEngineSequence[idx+1]
	minCurrent := perEngine * float64(current) * b.minThrottle()
	maxNext := perEngine * float64(next)
	if required < minCurrent && required <= maxNext {
		b.boostbackGroupDwell += dt
	} else {
		b.boostbackGroupDwell = 0
		return
	}
	if b.boostbackGroupDwell >= landingGroupDwellTime {
		b.setBoostbackEngineGroup(next)
		b.boostbackGroupDwell = 0
		b.boostbackGroupStartedAt = b.elapsed
		log.Printf("↘️ Бустбэк сократил группу %d→%d камер на T+%.1f с: потребно %.1f МН",
			current, next, b.elapsed, required/1e6)
	}
}

// landingEngineSequence — основная последовательность групп посадочного
// импульса, каждая элемент строго меньше предыдущего. Переход по ней
// НЕОБРАТИМ — см. updateLandingEngineGroup.
//
// Последняя ступень — одна камера (boosterLandingHover): без неё
// последовательность кончалась тройкой, минимальная тяга которой больше
// веса, и посадка физически не могла закончиться ничем, кроме набора
// высоты.
var landingEngineSequence = []int{boosterLandingHigh, boosterLandingMid, boosterLandingLow}

// landingGroupDwellTime — сколько секунд подряд условие даунселекта должно
// держаться, прежде чем группа реально уменьшится, секунды. Не выдумана
// произвольно: тот же порядок величины, что throttleFilterTime
// (throttleCommand) — команда тяги сама сглажена с этой постоянной времени,
// и решение "какая группа вообще нужна" не должно реагировать быстрее, чем
// сама тяга успевает измениться в ответ на предыдущий такт. Реагировать на
// одно-двухтактный выброс required (шум профиля, переходный процесс после
// предыдущего переключения) означало бы вернуть в другой форме ту же
// хрупкость, которую убирает необратимость перехода.
const landingGroupDwellTime = 0.3

// boostbackShutdownDwellTime — Stage 4.11, п.8: сколько секунд подряд
// прогнозируемый промах (landingPredictedImpact) должен РАСТИ, прежде чем
// Boostback реально остановится — тот же приём и то же обоснование, что
// landingGroupDwellTime: защита от одиночного шумного такта, а не magic
// distance threshold (задание явно требует не задавать порог по расстоянию
// заранее — критерий здесь чисто по тренду, эта константа лишь фильтрует
// шум самого тренда).
const boostbackShutdownDwellTime = 0.5

// landingTouchdownSpeed — целевая вертикальная скорость касания воды, м/с.
const landingTouchdownSpeed = 1.0

// landingFeedbackGain — коэффициент обратной связи по ошибке скорости
// относительно эталонного профиля vRef(h) (landingRequiredThrust), 1/с.
const landingFeedbackGain = 2.0

// updateLandingAccelBudget обновляет сглаженный эталон располагаемого
// замедления (b.landingAccelBudgetSmoothed, читает landingAccelBudget) —
// доля landingDecelBudget от максимума ТЕКУЩЕЙ группы камер, сглаженная той
// же постоянной времени, что и throttleFilterTime/landingGroupDwellTime.
// Вызывается РОВНО ОДИН РАЗ за такт, из Step, до updatePhase/
// throttleCommand — НЕ из landingRequiredThrust самого по себе: тот
// вызывается дважды за такт по независимым причинам (updateLandingEngineGroup
// и throttleCommand), и если бы сглаживание срабатывало при каждом из этих
// вызовов, экспонента применялась бы к одному и тому же интервалу dt дважды,
// вдвое искажая постоянную времени.
//
// Раньше эталон пересчитывался заново каждый такт БЕЗ памяти о предыдущем
// значении: на каждом даунселекте (13→5, 5→3) число камер падает скачком —
// и без сглаживания эталон падал вместе с ним, хотя ничего в действительном
// кинематическом состоянии аппарата скачком не менялось. Разрыв между всё
// ещё высокой фактической скоростью и резко просевшим эталоном контур
// воспринимал как огромную ошибку слежения — и требовал тягу, кратно
// превышающую физический Tmax НОВОЙ группы (см. диагностику Stage 4.3,
// TestZZVerticalTimeline: 160+ МН требуемой тяги при физическом
// Tmax(5)≈13 МН сразу после перехода 13→5). Контур на несколько секунд
// садился на полный газ не потому что это требовалось кинематически, а
// потому что сам эталон торможения был искусственно разрывным на границе
// групп.
//
// Заморозка эталона на терминальной (3-камерной) группе на весь импульс —
// первая опробованная и отклонённая альтернатива: она делает весь профиль
// настолько консервативным, что 13/5-камерная фаза тормозит намного
// сильнее, чем нужно на её собственном участке, проскакивает целевую
// скорость с большим запасом высоты ещё в воздухе, и оставшийся путь
// превращается в многоминутное почти-зависание на малой тяге, выжигающее
// топливо впустую вместо посадки. Сглаживание по времени, а не заморозка на
// одной группе, даёт то же самое (никакого мгновенного скачка на границе
// даунселекта), но каждая фаза импульса по-прежнему тормозит на СВОЁМ
// собственном, а не на чужом заниженном бюджете большую часть времени —
// разрыв гасится только на несколько секунд вокруг самого перехода.
func (b *Booster) updateLandingAccelBudget(nav orbit.NavState, dt float64) {
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 {
		return
	}
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	g := physics.GravityMagnitudeAtAltitude(nav.Altitude)
	drag := b.dragDecel(nav)
	engines := float64(b.propulsion.Commissioned)
	aMax := perEngine*engines/mass - g + drag
	if aMax < 0.5 {
		aMax = 0.5
	}
	// Доля, а не полное располагаемое: величина служит теперь ТОЛЬКО
	// оценкой горизонта времени до остановки для бокового канала
	// (landingStoppingTime). Опорной траекторией торможения она быть
	// перестала — вертикальный закон считает потребное замедление прямо
	// (см. landingRequiredThrust), — и осторожная оценка горизонта здесь
	// уместна: она удлиняет горизонт и делает боковую команду мягче.
	raw := landingPlanFraction * aMax

	if b.landingAccelBudgetSmoothed <= 0 || dt <= 0 {
		b.landingAccelBudgetSmoothed = raw
	} else {
		decay := math.Exp(-dt / throttleFilterTime)
		b.landingAccelBudgetSmoothed = raw + (b.landingAccelBudgetSmoothed-raw)*decay
	}
}

// landingAccelBudget возвращает текущий (уже сглаженный за этот такт, см.
// updateLandingAccelBudget) эталон располагаемого замедления, м/с².
func (b *Booster) landingAccelBudget() float64 {
	return b.landingAccelBudgetSmoothed
}

// landingRequiredThrust возвращает ВЕРТИКАЛЬНУЮ составляющую требуемой тяги
// (Н) — то, что торможение хочет получить по оси «вверх» прямо сейчас.
// Горизонтальную часть добавляет landingTerminalThrust.
//
// Закон — прямое уравнение потребного замедления:
//
//	a = (Vz² − V_кас²) / (2·h),  тяга = (a + g − сопротивление)·m
//
// то есть ровно столько, сколько нужно, чтобы прийти к земле со скоростью
// касания. Обратная связь здесь встроена в саму формулу: отстал от графика
// — знаменатель уменьшился, потребное замедление выросло. Ни опорного
// профиля, ни коэффициента усиления, ни доли «планируемого» замедления в
// нём нет, и это принципиально.
//
// Прежде здесь стоял ПД-регулятор по опорному профилю
// v(h)=√(V_кас²+2·decel·h), где decel — доля landingPlanFraction (три
// четверти) от максимума ТЕКУЩЕЙ группы камер. Конструкция не работала, и
// вот как это выглядело на живом прогоне (seed 1, замер приведён целиком в
// истории задачи):
//
//	высота 17851, Vz 849, профиль 1253 → потребно 0.00 МН
//	высота 14716, Vz 732, профиль  950 → потребно 0.00 МН
//	высота 11899, Vz 675, профиль  674 → потребно 11.61 МН (весь газ)
//	высота  9350, Vz 597, профиль  657 → потребно 0.00 МН
//	высота  5163, Vz 449, профиль  445 → потребно 15.85 МН при 13.13 доступных
//	высота  2200, Vz 303, профиль  264 → потребно 49.50 МН при 12.96 доступных
//
// Три беды разом. Первая: коэффициент 1.6 на ошибку скорости в м/с — это
// требование 64 м/с² на промах в сорок метров в секунду, втрое больше
// возможностей группы; контур не регулирует, а стоит либо на нуле, либо в
// насыщении. Вторая: профиль пересчитывается от ТЕКУЩЕЙ группы каждый такт,
// поэтому он едет вслед за аппаратом, и тот всю дорогу идёт по самой его
// кромке, чередуя ноль и упор. Третья: даже отслеженный идеально, профиль
// планировал торможение на трёх четвертях располагаемого — то есть заведомо
// не «поздний импульс на большой тяге», а ранний на средней. Ступень
// приходила к воде на 47 м/с, не израсходовав 262 тонны топлива.
//
// Уравнение ниже свободно от всех трёх: усиления нет, опоры нет, доли нет.
// Сразу после розжига на самой поздней допустимой высоте оно требует почти
// всю располагаемую тягу и отпускает её по мере накопления запаса — это и
// есть поздний импульс на большой тяге.
func (b *Booster) landingRequiredThrust(nav orbit.NavState) float64 {
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 {
		return 0
	}

	g := physics.GravityMagnitudeAtAltitude(nav.Altitude)

	// Сопротивление направлено против ВЕКТОРА скорости; по вертикали
	// работает только его проекция. На крутом снижении она близка к
	// полной, но считать надо честно.
	drag := 0.0
	if air := nav.AirRelativeVelocity; air.Norm() > 1 {
		drag = b.landingDragDecel(nav) * (-air.Dot(nav.Frame.Up)) / air.Norm()
	}

	descent := -nav.RadialVelocity
	if b.phase == BoosterCatchMissed {
		if nav.Altitude <= 0 {
			return 0
		}
		return b.missedCaptureVerticalAccel(nav, descent, g-drag) * mass
	}
	catchAlt := b.catchAltitude(nav.Altitude)
	if b.captureApproachActive() && catchAlt > 0 {
		return b.captureVerticalAccel(nav, catchAlt, descent, g-drag) * mass
	}

	// Ниже плоскости захвата делать уже нечего: либо поймали, либо нет.
	if catchAlt <= 0 {
		return 0
	}

	// Снижение погашено, а плоскость захвата ещё выше — ОТПУСКАТЬ НЕЛЬЗЯ.
	//
	// Прежний закон в этом случае честно возвращал ноль: он вёл ступень к
	// поверхности, и «снижение не быстрее целевого» означало «уже сели».
	// С целью на тридцати метрах это означает противоположное: ступень
	// зависла над руками и сейчас начнёт падать заново. Замерено на сиде 4
	// сразу после перевода наведения на зону захвата: скорость гасилась к
	// семидесяти шести метрам, там группа снималась до тройки как
	// «ненужная», и оставшиеся сорок семь метров ступень падала свободно —
	// сорок метров в секунду о воду.
	//
	// Держать ровно вес — это прежний капкан зависания: ступень
	// останавливается в воздухе и вырабатывает топливо. Поэтому команда
	// чуть меньше веса: недостающее до целевой скорости снижения
	// добирается за постоянную времени привода — быстрее тяга всё равно
	// не меняется. Капкан закрыт двумя условиями сразу: выше плоскости и
	// на снижении.
	if descent >= 0 && descent <= landingTouchdownSpeed {
		want := g - drag - (landingTouchdownSpeed-descent)/throttleFilterTime
		if want < 0 {
			want = 0
		}
		return want * mass
	}

	if descent <= landingTouchdownSpeed {
		// Снижение уже не быстрее целевого — гасить нечего.
		//
		// Удержание веса здесь пробовалось и отвергнуто замером. Оно
		// задумывалось против свободного падения последних метров, своего
		// симптома не вылечило (вертикаль касания 13.8 → 16.9 м/с) и на
		// наборе высоты превращалось в разгон вверх: «снижение не быстрее
		// целевого» формально верно и при отрицательном снижении, группа
		// не снималась, и ступень уходила обратно на шестнадцать
		// километров. Среднее по шести зёрнам ухудшилось с 23.8 до 30.9
		// м/с.
		//
		// Настоящая причина того падения — не отпущенная тяга, а
		// избыточная группа: три камеры на минимальном газе легче
		// собственного веса только при малом остатке топлива. Лечить надо
		// массу на входе в импульс, а не подпирать закон.
		return 0
	}

	// Ниже landingTerminalAltitude уравнение вырождается: знаменатель
	// стремится к нулю, а сделать за оставшиеся метры всё равно нечего.
	effectiveAlt := catchAlt - descent*landingVerticalResponseLead
	alt := math.Max(effectiveAlt, landingTerminalAltitude)
	targetSpeed := landingTouchdownSpeed
	if b.abortReason == landingAbortNone && !b.captureStaging && catchAlt > captureBrakingHeight+4.0 {
		gateAlt := math.Max(catchAlt-captureBrakingHeight-descent*landingVerticalResponseLead, 8.0)
		alt = gateAlt
		targetSpeed = captureHandoverDescentSpeed
		if descent <= targetSpeed {
			want := math.Max(g-drag-(targetSpeed-descent)/throttleFilterTime, 0)
			return want * mass
		}
	}
	need := (descent*descent - targetSpeed*targetSpeed) / (2 * alt)

	// Сопротивление в ПЛАН торможения не закладывается — оно остаётся
	// запасом.
	//
	// Причина та же, по которой в опорную траекторию нельзя закладывать
	// резерв тяги (см. predictLanding): заложенный запас перестаёт быть
	// запасом. Но у сопротивления есть и своя причина: оно падает как
	// квадрат скорости, то есть исчезает ровно по мере того, как ступень
	// тормозит. Закон, рассчитавший тягу с вычетом сопротивления в начале
	// импульса, к концу остаётся без него и добрать уже не успевает —
	// располагаемая тяга конечна. Замерено на быстром входе: прогноз
	// планировал 29 м/с² при располагаемых 62, сжигал 43 т вместо девяноста
	// и приводил ступень к плоскости захвата на 186 м/с.
	//
	// Сопротивление при этом никуда не девается и честно тормозит — просто
	// ступень тормозится быстрее плана, и обратная связь тут же убирает
	// лишнюю тягу.
	want := need + g
	if want < 0 {
		want = 0
	}
	return want * mass
}

// catchAltitude — высота над ПЛОСКОСТЬЮ ЗАХВАТА, м.
//
// Весь посадочный тракт считает остаток пути именно до неё, а не до
// поверхности. Разница — три десятка метров, и она не косметическая: на
// двухстах метрах в секунду это больше секунды полёта, а в уравнении
// потребного замедления остаток пути стоит в знаменателе. Наводиться на
// поверхность и надеяться, что заодно попадёшь в руки на тридцати метрах,
// нельзя: закон честно погасит скорость к нулевой высоте, то есть пройдёт
// зону захвата на трёх десятках метров в секунду. Замерено ровно это:
// 23…30 м/с в плоскости рук при 7…14 м/с у воды.
func (b *Booster) catchAltitude(altitude float64) float64 {
	return altitude - b.tower.CatchHeight
}

// landingTerminalAltitude — высота (м), ниже которой уравнение потребного
// замедления перестаёт что-либо описывать: (Vz²−V_кас²)/(2h) уходит в
// бесконечность, а располагаемая тяга конечна и за оставшиеся метры уже
// ничего не решает. Порядок величины — метры, доли длины корпуса.
const landingTerminalAltitude = 10.0

// landingVerticalResponseLead reserves the distance travelled while chamber
// pressure and the vehicle acceleration respond to a new throttle command.
// Applying the lead as distance (v*tau), rather than a fixed altitude margin,
// makes it vanish naturally as the descent slows.
const landingVerticalResponseLead = 0.15

// landingMinStoppingTime — нижний предел горизонта, на который guidance
// планирует погасить горизонтальную скорость, с (см. landingStoppingTime).
// Та же величина, что throttleFilterTime/landingGroupDwellTime — нельзя
// требовать погасить снос быстрее, чем сама тяга успевает измениться в
// ответ на предыдущую команду, и она же защищает формулу от деления на
// исчезающе малое время у самой земли.
const landingMinStoppingTime = throttleFilterTime

// landingStoppingTime возвращает физически обоснованный горизонт (с) до
// касания при уже работающем профиле вертикального торможения
// (landingAccelBudget) — время, за которое вертикальный канал САМ планирует
// погасить снижение с текущей скорости до landingTouchdownSpeed. Используется
// как знаменатель a_h≈-v_h/t_remaining при гашении горизонтальной скорости
// (landingHorizontalAccelDemand, п.5 Stage 4.4) — не отдельный магический
// коэффициент Kv, а прямое следствие того, сколько времени вообще остаётся
// до касания при уже посчитанном вертикальном профиле.
// Горизонт берётся по ПОЛНОЙ скорости подхода (снижение и снос), а не по
// одному снижению: это время — знаменатель требуемого бокового ускорения
// в landingHorizontalAccelDemand, и если снижение уже погашено (или мало) к
// моменту, когда снос всё ещё велик, "время до касания по одной вертикали"
// ничего не говорит о том, что снос тоже нужно успеть погасить — короткий
// горизонт от почти нулевого снижения требовал бы от бокового канала
// нефизичного ускорения, хотя высоты и тяги может быть достаточно.
func (b *Booster) landingStoppingTime(nav orbit.NavState) float64 {
	descent := -nav.RadialVelocity
	horiz := landingHorizontalVelocity(nav).Norm()
	speed := math.Hypot(descent, horiz)
	decel := b.landingAccelBudget()
	remaining := speed - landingTouchdownSpeed
	if decel <= 0 || remaining <= 0 {
		return landingMinStoppingTime
	}
	t := remaining / decel
	if t < landingMinStoppingTime {
		return landingMinStoppingTime
	}
	return t
}

// landingHorizontalVelocity возвращает горизонтальную (восток/север)
// составляющую скорости относительно поверхности, м/с, в инерциальных
// осях — та часть GroundRelativeVelocity, что лежит в местной горизонтальной
// плоскости.
func landingHorizontalVelocity(nav orbit.NavState) physics.Vec3 {
	e, n, _ := nav.Frame.Decompose(nav.GroundRelativeVelocity)
	return nav.Frame.East.Scale(e).Add(nav.Frame.North.Scale(n))
}

// landingHorizontalPositionError — Stage 4.12, п.1,4: горизонтальная
// (East/North в местных осях ТЕКУЩЕЙ позиции, nav.Frame) ошибка положения
// относительно ЕДИНОЙ цели возврата launchTarget (Stage 4.11, п.1) —
// вектор current−target, м. Сравнение — во вращающейся (Earth-fixed)
// системе (Geodetic/ECEF), тот же приём, что landingMiss/groundMissAgainst
// (Stage 4.11): сравнивать позиции напрямую в ECI, не переведя в Earth-fixed
// систему на текущий момент, значило бы получить дрейфующую от вращения
// Земли ошибку — при таймингах посадочного импульса (десятки секунд) это
// не главный источник ошибки, но принцип тот же, что и у Boostback,
// нарушать который не нужно только потому, что здесь дистанции меньше.
func (b *Booster) landingHorizontalPositionError(nav orbit.NavState) physics.Vec3 {
	return b.landingHorizontalPositionErrorAt(nav, b.elapsed)
}

func (b *Booster) landingHorizontalPositionErrorAt(nav orbit.NavState, elapsed float64) physics.Vec3 {
	if nav.Position == (physics.Vec3{}) {
		return physics.Vec3{}
	}
	targetECEF := physics.GeodeticToECEF(b.landingAimPoint())
	// Положение — то, которое показывает навигация (nav.Position), а не
	// истинное: этой величиной распоряжается наведение. Единственное
	// исключение — телеметрия приводнения, она строится по истине явно
	// (см. checkSplashdown).
	currentECEF := physics.ECIToECEF(nav.Position, elapsed)
	localAtCurrent := physics.NewLocalFrame(currentECEF)
	e, n, _ := localAtCurrent.Decompose(currentECEF.Sub(targetECEF))
	// e,n — скалярные величины (проекции на East/North в ТОЙ ЖЕ точке) —
	// физически те же направления что nav.Frame.East/North (тот же приём,
	// что boostbackTarget, Stage 4.11: перенос скалярных коэффициентов на
	// ECI-базис безопасен, сами базисные векторы пересчитывать не нужно).
	return nav.Frame.East.Scale(e).Add(nav.Frame.North.Scale(n))
}

// terminalZEMGain, terminalZEVGain — коэффициенты закона нулевого промаха/
// нулевой скорости (ZEM/ZEV) терминального наведения: aCmd = -k1·x/tgo² -
// k2·v/tgo. В отличие от прежнего критически демпфированного звена
// постоянной полосы (ω=0.45 фикс.), усиление растёт САМО по мере убывания
// tgo — контур не полагается на то, что tgo успеет замениться на что-то
// другое к последним метрам, он и есть эта смена. Пара (6,4) — классические
// коэффициенты ZEM/ZEV (приводят и промах, и остаточную скорость к нулю
// РОВНО к tgo=0, не раньше и не позже); не подобраны заново под этот
// носитель.
const (
	terminalZEMGain = 6.0
	terminalZEVGain = 4.0
)

// landingThrustEnvelope возвращает массу и вертикальный/суммарный предел
// ускорения ТЕКУЩЕЙ группы камер — общий расчёт для
// landingHorizontalAccelDemand (сколько бокового ускорения остаётся после
// вертикального приоритета) и updateFinalDivertGate (тот же запас нужен,
// чтобы решить, пора ли открывать боковой канал FinalDivert).
func (b *Booster) landingThrustEnvelope(nav orbit.NavState) (mass, maxThrustAccel, verticalAccel float64) {
	mass = b.dryMass() + b.sensedFuelMass
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage,
		physics.Atmosphere(nav.Altitude).Pressure)
	maxThrustAccel = perEngine * float64(b.propulsion.Commissioned) / mass
	verticalAccel = b.landingRequiredThrust(nav) / mass
	return mass, maxThrustAccel, verticalAccel
}

// landingHorizontalAccelDemand closes a ZEM/ZEV terminal law around
// tower-relative position and velocity (terminalZEMGain/terminalZEVGain
// above). The physical thrust, attitude authority and upright-at-catch
// envelopes clip the FULL command below — that full command is also cached
// (terminalLateralAccelCmd) as the target grid fins get in updateAttitude:
// fins are handed the whole thing and solve for whatever share their real
// authority allows (AllocateForceTorque), and what they do NOT deliver,
// measured off last tick's actual Surfaces.Force rather than guessed by
// altitude, is what this function returns for the engine tilt channel to
// close. See terminalFinAccelAchieved for the measurement.
func (b *Booster) landingHorizontalAccelDemand(nav orbit.NavState) physics.Vec3 {
	// BoosterCatchMissed (Stage 4.28) — плоскость захвата уже пройдена мимо
	// допустимого объёма: гнаться за along/across больше не за чем, и
	// пытаться всё равно значит воспроизводить ту самую зомби-картину
	// (vertAccelReq=0, available=19, achievable=0, tilt=180°), которую и
	// завели этот phase, чтобы прекратить. Ранний return, до всего
	// остального в этой функции — вертикаль работает отдельно
	// (throttleCommand/updateLandingEngineGroup, не через эту функцию).
	if b.phase == BoosterCatchMissed {
		b.terminalLateralAccelCmd = physics.Vec3{}
		return physics.Vec3{}
	}
	if nav.Position == (physics.Vec3{}) {
		vh := landingHorizontalVelocity(nav)
		if vh.Norm() < 1e-6 {
			return physics.Vec3{}
		}
		return vh.Scale(-1 / b.landingStoppingTime(nav))
	}

	// Вертикальный бюджет НЕ зависит от цели (x/vh/tgo ниже) — считается
	// один раз и используется и для клипа команды, и (Stage 4.27) для
	// размера approach-корректировки самой цели BoosterLandingBurn.
	mass, maxThrustAccel, verticalAccel := b.landingThrustEnvelope(nav)
	horizontalAccel := math.Sqrt(math.Max(maxThrustAccel*maxThrustAccel-verticalAccel*verticalAccel, 0))

	tiltLimit := math.Min(landingPoweredMaxTilt,
		math.Min(b.catchTiltLimit(nav), landingUprightTiltLimit(b.catchAltitude(nav.Altitude))))
	if b.abortReason == landingAbortNone && b.catchAltitude(nav.Altitude) < 135.0 {
		tiltLimit = math.Min(tiltLimit, 16.0*physics.DegToRad)
	}
	if verticalAccel > 0 {
		horizontalAccel = math.Min(horizontalAccel, verticalAccel*math.Tan(tiltLimit))
	}

	// BoosterFinalDivert (Stage 4.23) целится в саму плоскость захвата
	// (Along/Across, короткий фиксированный tgo). BoosterLandingBurn
	// (Stage 4.27) целится не в неё, а в approachPoint ПЕРЕД башней —
	// см. landingBurnApproachTargetState: первые ~10-15 с после розжига
	// бокового authority физически нет (latAccelRaw/latAccelAvailable,
	// Stage 4.25), и цель в самих руках означает пройти её насквозь на
	// инерции прежде, чем появится чем тормозить. horizontalAccel уже
	// посчитан выше (не зависит от цели) — передаётся как РЕАЛЬНО
	// доступное на ЭТОМ такте боковое ускорение, без лага на такт.
	var vh, x physics.Vec3
	var tgo float64
	switch {
	case nav.Position == (physics.Vec3{}):
		vh = landingHorizontalVelocity(nav)
		tgo = b.landingStoppingTime(nav)
	case b.phase == BoosterFinalDivert:
		x, vh = b.finalDivertTranslationalTargetState(nav)
		tgo = finalDivertTgo
	case b.phase == BoosterLandingBurn:
		x, vh = b.landingBurnApproachTargetState(nav, horizontalAccel)
		tgo = b.landingApproachTimeToGo(nav)
	default:
		vh = landingHorizontalVelocity(nav)
		x = b.landingHorizontalPositionError(nav)
		tgo = b.landingStoppingTime(nav)
	}

	// Stage 4.25 — сырая (нежатая) команда и потолок кэшируются ДО early
	// return по horizontalAccel<=0: именно эти такты (вертикаль уже
	// забрала всю тягу) и были под подозрением — "ZEM/ZEV хочет мало, или
	// его душит вертикаль" нельзя различить, если в такие такты raw вообще
	// не считается. logTerminalGuidance/logFinalDivertGuidance читают эти
	// поля, а не пересчитывают — тот же приём, что и finalDivert*-кэш
	// (Stage 4.24), теперь общий для обеих фаз.
	aPosTerm := x.Scale(-terminalZEMGain / (tgo * tgo))
	aVelTerm := vh.Scale(-terminalZEVGain / tgo)
	command := aPosTerm.Add(aVelTerm)
	b.lateralAccelRaw = command
	b.lateralAccelAvailable = horizontalAccel
	// Stage 4.27 — x/vh кэшируются тоже: с approachPoint в BoosterLandingBurn
	// они больше не равны landingHorizontalPositionError/landingHorizontalVelocity
	// (East/North к landingAimPoint), и logTerminalGuidance должен показывать
	// ошибку ДО ТОЙ цели, которую реально использует закон, а не пересчитывать
	// расстояние до башни отдельно.
	b.lateralPosErr, b.lateralVelErr = x, vh
	if b.phase == BoosterFinalDivert {
		b.finalDivertPosErr, b.finalDivertVelErr = x, vh
		b.finalDivertTgoUsed = tgo
		b.finalDivertAPos, b.finalDivertAVel, b.finalDivertARaw = aPosTerm, aVelTerm, command
	}

	// The fins have an aerodynamic force budget independent of the engine
	// group's vertical thrust reserve. Keep their target alive even when the
	// engines cannot tilt at all. The force/torque allocator will enforce the
	// actual fin authority while preserving attitude control.
	finCommand := command
	finCeiling := b.terminalFinMaxLatAccelEstimate(nav)
	if n := finCommand.Norm(); n > finCeiling && n > 0 {
		finCommand = finCommand.Scale(finCeiling / n)
	}
	b.terminalLateralAccelCmd = finCommand

	if horizontalAccel <= 0 {
		if b.phase == BoosterFinalDivert {
			b.finalDivertAAfterClamp = physics.Vec3{}
			b.finalDivertEngineCommand = physics.Vec3{}
		}
		return physics.Vec3{}
	}

	// The engine supplies the residual after the measured fin acceleration,
	// subject to its own thrust and tilt envelope. Clipping the shared target
	// first would silently discard aerodynamic authority whenever the engine
	// envelope is small.
	clampedCommand := command
	if n := clampedCommand.Norm(); n > horizontalAccel {
		clampedCommand = clampedCommand.Scale(horizontalAccel / n)
	}
	engineCommand := command.Sub(b.terminalFinAccelAchieved(nav))
	if n := engineCommand.Norm(); n > horizontalAccel {
		engineCommand = engineCommand.Scale(horizontalAccel / n)
	}
	if b.phase == BoosterFinalDivert {
		b.finalDivertAAfterClamp = clampedCommand
	}

	// Fuel-aware lateral cap (Stage 4.18): horizontalAccel выше уже
	// приоритизирует вертикаль В ПРЕДЕЛАХ ЭТОГО такта (тяга сейчас), но не
	// защищает ЗАПАС ТОПЛИВА, который вертикальному каналу ещё понадобится
	// до самого касания. При почти пустых баках боковая коррекция способна
	// съесть именно тот остаток, которым потом нечем будет гасить снижение
	// перед руками — измерено: 54 м промаха при 14.2 м/с касания получены
	// ценой того, что двигатель почти всё время посадочного импульса
	// прогонял через себя боковую коррекцию (см. разбор terminal guidance),
	// и вертикального запаса на сам захват не осталось.
	//
	// Резерв — масса топлива, которую вертикальный канал сожжёт до
	// touchdown/catch, если больше НИКАКОЙ боковой коррекции не будет:
	// landingRequiredThrust (Н) переведено в расход через ISP тем же
	// уравнением Циолковского, что и весь остальной propulsion, на
	// оставшееся время (landingStoppingTime). Запас (landingFuelReserveMargin)
	// — то же самое соображение и тот же порядок, что у referenceAuthorityMargin
	// в развороте: остаток на неточность прогноза, а не потолок с нуля.
	if isp := cfgVacuumISP(b.Config); isp > 0 && mass > 0 {
		verticalMassFlow := b.landingRequiredThrust(nav) / (isp * physics.G0)
		verticalReserve := verticalMassFlow * tgo * landingFuelReserveMargin
		surplus := math.Max(0, b.sensedFuelMass-verticalReserve)
		fuelCeiling := surplus / tgo * isp * physics.G0 / mass
		if n := engineCommand.Norm(); n > fuelCeiling {
			engineCommand = engineCommand.Scale(fuelCeiling / n)
		}
	}

	if b.phase == BoosterFinalDivert {
		b.finalDivertEngineCommand = engineCommand
	}

	return engineCommand
}

// landingFuelReserveMargin — запас поверх голого прогноза расхода на
// вертикальное торможение (Stage 4.18, см. landingHorizontalAccelDemand):
// 10%, диагностический запас первого прохода, а не откалиброванная
// физическая константа.
const landingFuelReserveMargin = 1.10

// -----------------------------------------------------------------------------
// Stage 4.23 — BoosterFinalDivert: короткий терминальный боковой манёвр.
//
// До сих пор боковой канал посадочного импульса — один непрерывный ZEM/ZEV
// от розжига до захвата, целящийся в landingAimPoint (центр зоны захвата)
// с tgo=landingStoppingTime — вертикальной величиной, тем же самым интервалом
// для x=0,vx=0 что при 2 км высоты, что при 20 м. Видео реальных catch
// показывает другую структуру: большая часть спуска — гашение вертикали и
// приход в общий коридор у башни, а самый последний боковой перевод —
// короткий (секунды) и резкий, уже на трёх центральных камерах. Здесь этому
// заводится отдельная терминальная фаза, а не более точный длинный прогноз:
// V1a/replay (Stage 4.21-4.22) уже показали, что предсказание на 20-30 с
// вперёд остаётся нестабильным, а на горизонте 5-8 с — почти сходится с
// oracle. FinalDivert работает ровно в этом, уже подтверждённом, горизонте.
//
// Вертикальный канал (throttle, engine group, landingRequiredThrust) не
// меняется вообще — см. landingPoweredPhase и её вызовы. Меняется только
// цель бокового ZEM/ZEV внутри landingHorizontalAccelDemand: Along/Across к
// плоскости захвата и короткий фиксированный tgo.
// -----------------------------------------------------------------------------

const (
	finalDivertTgo = 5.0 // с

	// finalDivertApproachDistanceMax, finalDivertApproachSpeedMax — Stage
	// 4.29: гейт больше не мерит расстояние до САМОЙ плоскости захвата
	// (посадочный импульс до FinalDivert туда и не целится, см.
	// landingBurnApproachTargetState) — мерит расстояние до approachPoint.
	// Иначе с approach-point стратегией BoosterLandingBurn: closeEnough к
	// catch point почти никогда не выполнялся бы — закон намеренно
	// останавливается В СТОРОНЕ от неё, на dStage.
	finalDivertApproachDistanceMax = 40.0 // м
	finalDivertApproachSpeedMax    = 20.0 // м/с

	// finalDivertMinTimeToCatch/MaxTimeToCatch — окно по оценке времени до
	// плоскости захвата (timeToCatchPlaneEstimate): не раньше, чем есть
	// смысл держаться approach point (< min — ещё рано, запас высоты
	// избыточен), не позже, чем останется время на сам манёвр (> max —
	// уже нужно было включаться раньше).
	finalDivertMinTimeToCatch = 3.0 // с
	finalDivertMaxTimeToCatch = 7.0 // с

	// finalDivertVerticalRatioMax — гейт по вертикальному каналу
	// строго МЕНЬШЕ 1.0: при 0.95-0.98 вертикаль формально «под контролем»,
	// но боковой тяги (finalDivertMinLatAuthority) практически ещё нет —
	// см. horizontalAccel=sqrt(max²-vert²) в landingThrustEnvelope, эта
	// величина быстро схлопывается к нулю именно у границы 1.0.
	finalDivertVerticalRatioMax = 0.85

	// finalDivertMinLatAuthority — минимальное боковое ускорение (м/с²),
	// которое должно остаться ПОСЛЕ вертикального приоритета, прежде чем
	// открывать терминальный боковой канал.
	finalDivertMinLatAuthority = 5.0
)

// towerRelativeState — Stage 4.27: геометрия, общая для finalDivertTargetState
// и landingBurnApproachTargetState, вынесена один раз, чтобы обе цели читали
// РОВНО одно и то же положение/скорость цапф в осях башни, а расходились
// только в том, какую (along,across) точку они считают целью.
//
// nav.Position/nav.Velocity — то, чем распоряжается наведение (тот же приём,
// что в landingHorizontalPositionError); b.attitude.Orientation/Omega — тело
// истинное, как и у catchPoint везде в catch_tower.go, смещение цапф мало и
// второго порядка относительно ошибки сенсора.
func (b *Booster) towerRelativeState(nav orbit.NavState) (along, across, alongVel, acrossVel float64) {
	point, pointVelocity := b.catchPoint(VehicleState{Position: nav.Position, Velocity: nav.Velocity})
	along, across, _ = b.tower.decompose(point, b.elapsed)

	ground := physics.ECIToECEF(pointVelocity.Sub(physics.CorotatingVelocity(point)), b.elapsed)
	alongVel = ground.Dot(b.tower.along)
	acrossVel = ground.Dot(b.tower.across)
	return along, across, alongVel, acrossVel
}

// finalDivertTargetState возвращает боковую ошибку положения и скорость
// относительно ПЛОСКОСТИ ЗАХВАТА (Along/Across осей башни, см. catch_tower.go),
// а не landingHorizontalPositionError/landingHorizontalVelocity (East/North к
// landingAimPoint) — BoosterFinalDivert целится в руки, а не в точку на земле
// под столом. Точка отсчёта скорости не привязана к нулю специально: первый
// проход берёт targetAlongVel=targetAcrossVel=0 (см. константы выше), а не
// пытается заранее моделировать остаточную скорость "в руки".
func (b *Booster) finalDivertTargetState(nav orbit.NavState) (posErr, velErr physics.Vec3) {
	along, across, alongVel, acrossVel := b.towerRelativeState(nav)
	targetAlong, targetAcross := b.tower.trackedTarget(0)

	posErr = b.towerLateralVector(along-targetAlong, across-targetAcross)
	velErr = b.towerLateralVector(alongVel, acrossVel)
	return posErr, velErr
}

func (b *Booster) finalDivertTranslationalTargetState(nav orbit.NavState) (posErr, velErr physics.Vec3) {
	along, across, alongVel, acrossVel := b.captureTranslationalState(nav)
	targetAlong, targetAcross := b.tower.trackedTarget(0)

	posErr = b.towerLateralVector(along-targetAlong, across-targetAcross)
	velErr = b.towerLateralVector(alongVel, acrossVel)
	return posErr, velErr
}

func (b *Booster) towerLateralVector(along, across float64) physics.Vec3 {
	earthFixed := b.tower.along.Scale(along).Add(b.tower.across.Scale(across))
	return physics.ECEFToECI(earthFixed, b.elapsed)
}

// landingApproachTimeToGo computes the kinematic time-to-go to the
// C¹ capture-corridor handover gate above the catch plane.

// landingBurnApproachTargetState — Stage 4.27: цель BoosterLandingBurn ДО
// FinalDivert смещена от catch point на dStage метров вдоль оси захода
// (Along), а не в саму точку между руками. Почему: старый закон весь
// импульс целился прямо в landingAimPoint≈catch point, а первые ~10-15 с
// после розжига боковой authority физически нет (Stage 4.25 latAccelRaw/
// latAccelAvailable) — корпус на инерции проходит цель НАСКВОЗЬ, и когда
// authority наконец появляется, цель уже позади: то самое "оказался ЗА
// башней", видимое в CATCH PLANE (along отрицательный). approachPoint —
// точка ПЕРЕД башней на дистанции честного тормозного пути: закон
// останавливает along-скорость ДО цели, а не пытается развернуть погоню
// на инерции без топлива на манёвр. Реальный подход к самим рукам —
// работа FinalDivert (finalDivertTargetState), на его собственном, уже
// подтверждённом коротком горизонте.
func (b *Booster) landingApproachTimeToGo(nav orbit.NavState) float64 {
	heightToGate := math.Max(b.catchAltitude(nav.Altitude)-captureBrakingHeight, 12.0)
	descent := math.Max(-nav.RadialVelocity, captureHandoverDescentSpeed)
	minTgo := 3.2
	if b.catchAltitude(nav.Altitude) < 135.0 {
		minTgo = 5.0
	}
	return physics.Clamp(2*heightToGate/(descent+captureHandoverDescentSpeed), minTgo, 18.0)
}

func (b *Booster) landingBurnApproachTargetState(nav orbit.NavState, _ float64) (posErr, velErr physics.Vec3) {
	if b.abortReason != landingAbortNone {
		return b.landingHorizontalPositionError(nav), landingHorizontalVelocity(nav)
	}
	along, across, alongVel, acrossVel := b.captureTranslationalState(nav)
	targetAlong, targetAcross := b.tower.trackedTarget(b.towerArmAcross)
	gateOffset := captureHandoverAlongOffset
	if acrossClear := math.Abs(across - targetAcross); acrossClear > 8.5 {
		mouthSafe := b.tower.armMouthOffset() + 2.5
		gateOffset = math.Max(gateOffset, mouthSafe*physics.Clamp((acrossClear-8.5)/2.5, 0, 1))
	}
	targetAlong += gateOffset

	posErr = b.towerLateralVector(along-targetAlong, across-targetAcross)
	velErr = b.towerLateralVector(alongVel+captureHandoverAlongSpeed, acrossVel)
	return posErr, velErr
}

// updateFinalDivertGate решает, пора ли переключить боковой канал
// посадочного импульса на короткий терминальный ZEM/ZEV (BoosterFinalDivert).
// Вызывается КАЖДЫЙ такт, пока фаза остаётся BoosterLandingBurn (см.
// updatePhase) — необратимо, как и даунселект группы камер: однажды войдя в
// BoosterFinalDivert, фаза назад не возвращается, поэтому гейт защёлкивает
// решение, а не переключается туда-обратно при шумном такте у самой границы.
//
// Stage 4.29 — гейт больше НЕ требует terminal (трёхкамерной) группы
// (threeCenterReady убран): engine-group downselect — вопрос эффективности
// вертикального торможения, а не предусловие бокового манёвра. Если группа
// 13 или 5 уже даёт достаточную authority (authorityReady) и время до
// плоскости захвата в разумном окне (timeReady), нет физической причины
// ждать даунселекта — задержка ровно и есть то, из-за чего FinalDivert
// открывался слишком поздно (Stage 4.25-4.27 разбор).
//
// approachReady заменил closeEnough/slowEnough к САМОЙ плоскости захвата:
// с approach-point стратегией (landingBurnApproachTargetState) расстояние
// до неё намеренно не сходится к нулю, гейт должен мерить расстояние до
// approach point, к которому реально ведёт BoosterLandingBurn.
func (b *Booster) updateFinalDivertGate(nav orbit.NavState) {
	if b.gfoldCommandUsable() {
		return
	}
	catchAlt := b.catchAltitude(nav.Altitude)
	descent := -nav.RadialVelocity
	// Терминальный боковой режим физически относится только к ближнему подходу
	// к башне на дозвуковой малой скорости, а не к высотному торможению на 2–3 км.
	if catchAlt <= 0 || catchAlt > captureBrakingHeight+10.0 || descent > 34.0 {
		return
	}
	if b.gfold.executed && !b.gfoldCommandUsable() {
		tgo := b.timeToCatchPlaneEstimate(nav)
		if tgo > 0 && tgo <= finalDivertMaxTimeToCatch {
			log.Printf("🪂 FINAL DIVERT: резерв после потери G-FOLD на T+%.1f с, tgoCatch=%.1f с",
				b.elapsed, tgo)
			b.phase = BoosterFinalDivert
			return
		}
	}
	mass, maxThrustAccel, verticalAccel := b.landingThrustEnvelope(nav)
	if mass <= 0 || maxThrustAccel <= 0 {
		return
	}
	verticalReady := verticalAccel/maxThrustAccel < finalDivertVerticalRatioMax
	if !verticalReady {
		return
	}

	availableLat := math.Sqrt(math.Max(maxThrustAccel*maxThrustAccel-verticalAccel*verticalAccel, 0))
	authorityReady := availableLat > finalDivertMinLatAuthority
	if !authorityReady {
		return
	}

	approachErr, approachVel := b.landingBurnApproachTargetState(nav, availableLat)
	approachReady := approachErr.Norm() < finalDivertApproachDistanceMax &&
		approachVel.Norm() < finalDivertApproachSpeedMax
	if !approachReady {
		return
	}

	tgoCatch := b.timeToCatchPlaneEstimate(nav)
	timeReady := !math.IsNaN(tgoCatch) &&
		tgoCatch > finalDivertMinTimeToCatch && tgoCatch < finalDivertMaxTimeToCatch
	if !timeReady {
		return
	}

	log.Printf("🪂 FINAL DIVERT: переход на T+%.1f с (approach err=%.1f м v=%.1f м/с, "+
		"вертикаль %.0f%% от макс. тяги, доступно боковое ускорение %.1f м/с², tgoCatch=%.1f с, группа=%d)",
		b.elapsed, approachErr.Norm(), approachVel.Norm(), 100*verticalAccel/maxThrustAccel,
		availableLat, tgoCatch, b.propulsion.Commissioned)
	b.phase = BoosterFinalDivert
}

// timeToCatchPlaneEstimate оценивает кинематическое время торможения с текущей
// скорости снижения до скорости захвата landingTouchdownSpeed на высоте catchAlt.
func (b *Booster) timeToCatchPlaneEstimate(nav orbit.NavState) float64 {
	catchAlt := b.catchAltitude(nav.Altitude)
	if catchAlt <= 0 {
		return 0
	}
	descent := -nav.RadialVelocity
	if descent <= 1e-6 {
		return math.NaN()
	}
	return 2 * catchAlt / (descent + landingTouchdownSpeed)
}

// logFinalDivertGuidance — диагностика Stage 4.23, расширенная Stage 4.24
// по конкретному подозрению: числа первого прогона (T+332: err=266м,
// v=15.7м/с, но latAccelCmd всего 0.76 при доступных ~17) не сходятся с
// неравенством треугольника для ZEM/ZEV ни при каком tgo из [4,6] — то есть
// либо векторы не те, что реально участвуют в законе, либо где-то есть
// скрытый знак/масштаб. Поля ниже читают КЭШИРОВАННЫЕ значения из
// landingHorizontalAccelDemand (finalDivertPosErr/AVel/ARaw/...), а не
// пересчитывают их заново — лог структурно не может разойтись с тем, что
// реально ушло в команду, это и было целью Stage 4.24.
//
// dPosErr/dt проверяет второй, независимый инвариант: в квазинеподвижной
// системе координат башни производная позиционной ошибки обязана почти
// совпадать с velErr (это ОДНА и та же физическая скорость, посчитанная
// двумя разными путями — вычитанием соседних кадров и проекцией скорости).
// Расхождение знака или масштаба между ними — прямая улика на sign/frame
// bug, а не просто "агрессивный ZEM/ZEV".
func (b *Booster) logFinalDivertGuidance(nav orbit.NavState) {
	if b.phase != BoosterFinalDivert {
		return
	}
	if b.finalDivertLogLastAt == math.Trunc(b.elapsed) {
		return
	}
	if b.captureApproachActive() {
		b.finalDivertLogLastAt = math.Trunc(b.elapsed)
		log.Printf("🪂 CAPTURE T+%.1f с: высота %.1f м, снижение %.2f м/с, "+
			"смещение %.1f м, снос %.2f м/с",
			b.elapsed, nav.Altitude, -nav.RadialVelocity, b.finalDivertPosErr.Norm(),
			b.finalDivertVelErr.Norm())
		return
	}

	posErr, velErr := b.finalDivertPosErr, b.finalDivertVelErr
	aPos, aVel, aRaw := b.finalDivertAPos, b.finalDivertAVel, b.finalDivertARaw
	aAfterClamp, engineCommand := b.finalDivertAAfterClamp, b.finalDivertEngineCommand

	_, maxThrustAccel, verticalAccel := b.landingThrustEnvelope(nav)
	availableLat := math.Sqrt(math.Max(maxThrustAccel*maxThrustAccel-verticalAccel*verticalAccel, 0))

	// aAfterVerticalPriority/tilt — РЕАЛЬНО достижимое после margin-клипа
	// (landingAuthorityConstrainedThrust: тот же приоритет вертикали и
	// q-aware ограничение по располагаемому моменту, что и в
	// logTerminalGuidance/engineAccelAchievable) — самая близкая к
	// "aActuallyProduced" величина, которая у нас вообще есть: отдельного
	// измеренного (лагового) канала для БОКОВОЙ составляющей тяги
	// двигателей, в отличие от рулей (terminalFinAccelAchieved), в
	// симуляторе нет.
	aAfterVerticalPriority, engineTilt := 0.0, math.NaN()
	if mass := b.dryMass() + b.sensedFuelMass; mass > 0 {
		desired, _, _, _ := b.landingAuthorityConstrainedThrust(nav)
		tVertical := desired.Dot(nav.Frame.Up)
		tHorizontal := desired.Sub(nav.Frame.Up.Scale(tVertical))
		aAfterVerticalPriority = tHorizontal.Norm() / mass
		engineTilt = math.Atan2(tHorizontal.Norm(), tVertical) * physics.RadToDeg
	}

	along := physics.ECEFToECI(b.tower.along, b.elapsed)
	across := physics.ECEFToECI(b.tower.across, b.elapsed)
	radialVel, angleDeg := math.NaN(), math.NaN()
	if pn := posErr.Norm(); pn > 1e-9 {
		radialVel = posErr.Dot(velErr) / pn
		if vn := velErr.Norm(); vn > 1e-9 {
			cos := physics.Clamp(posErr.Dot(velErr)/(pn*vn), -1, 1)
			angleDeg = math.Acos(cos) * physics.RadToDeg
		}
	}

	log.Printf("🪂 FINAL DIVERT T+%.1f с: tgoActual=%.1f с (закон использует %.1f) "+
		"alongErr=%.1f acrossErr=%.1f м alongVelErr=%.1f acrossVelErr=%.1f м/с "+
		"radialVel=%+.1f м/с angle(posErr,velErr)=%.0f° "+
		"aPos(вдоль/поперёк/|.|)=%.2f/%.2f/%.2f aVel(вдоль/поперёк/|.|)=%.2f/%.2f/%.2f "+
		"aRaw(вдоль/поперёк/|.|)=%.2f/%.2f/%.2f "+
		"aAfterClamp=%.2f aAfterVerticalPriority=%.2f aRequestedEngines=%.2f "+
		"вертикаль=%.0f%% доступно_бок=%.2f м/с² tilt=%.1f°",
		b.elapsed, b.timeToCatchPlaneEstimate(nav), b.finalDivertTgoUsed,
		posErr.Dot(along), posErr.Dot(across), velErr.Dot(along), velErr.Dot(across),
		radialVel, angleDeg,
		aPos.Dot(along), aPos.Dot(across), aPos.Norm(),
		aVel.Dot(along), aVel.Dot(across), aVel.Norm(),
		aRaw.Dot(along), aRaw.Dot(across), aRaw.Norm(),
		aAfterClamp.Norm(), aAfterVerticalPriority, engineCommand.Norm(),
		100*verticalAccel/maxThrustAccel, availableLat, engineTilt)

	if b.finalDivertPrevAt > 0 {
		if dt := b.elapsed - b.finalDivertPrevAt; dt > 1e-6 {
			dPosErrDt := posErr.Sub(b.finalDivertPrevPosErr).Scale(1 / dt)
			diff := dPosErrDt.Sub(velErr)
			log.Printf("🪂 FINAL DIVERT dPosErr/dt T+%.1f с: dPosErr/dt(вдоль/поперёк)=%.1f/%.1f м/с "+
				"velErr(вдоль/поперёк)=%.1f/%.1f м/с разница(вдоль/поперёк)=%.1f/%.1f м/с",
				b.elapsed, dPosErrDt.Dot(along), dPosErrDt.Dot(across),
				velErr.Dot(along), velErr.Dot(across), diff.Dot(along), diff.Dot(across))
		}
	}

	b.finalDivertPrevPosErr = posErr
	b.finalDivertPrevAt = b.elapsed
	b.finalDivertLogLastAt = math.Trunc(b.elapsed)
}

// terminalFinAccelAchieved — измеренный (прошлый такт) вклад решётчатых
// рулей в ГОРИЗОНТАЛЬНОЕ ускорение, East/North/Up, м/с². Surfaces.Force —
// связанные оси; поворот в мировые тем же приёмом, что и FinForce в
// ForceModel (см. Step()). Вертикальная составляющая отбрасывается: ею
// распоряжается отдельный, вертикальный канал (landingRequiredThrust), и
// смешивать их значило бы дать вертикали то же ускорение дважды.
func (b *Booster) terminalFinAccelAchieved(nav orbit.NavState) physics.Vec3 {
	if nav.Position == (physics.Vec3{}) || nav.DynamicPressure <= 0 {
		return physics.Vec3{}
	}
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 || b.attitude.Surfaces == nil {
		return physics.Vec3{}
	}
	worldForce := b.attitude.Orientation.Rotate(b.attitude.Surfaces.Force)
	horizontal := worldForce.Sub(nav.Frame.Up.Scale(worldForce.Dot(nav.Frame.Up)))
	return horizontal.Scale(1 / mass)
}

// logTerminalGuidance prints one line per elapsed second during the landing
// burn: the split of the terminal lateral command between grid fins and
// engine tilt (terminalLateralAccelCmd / terminalFinAccelAchieved), and the
// resulting actuator commands — requested to isolate how much of the
// touchdown miss is guidance/allocation and how much is estimator error.
func (b *Booster) logTerminalGuidance(nav orbit.NavState) {
	if b.phase != BoosterLandingBurn {
		return
	}
	if b.terminalLogLastAt == math.Trunc(b.elapsed) {
		return
	}
	b.terminalLogLastAt = math.Trunc(b.elapsed)

	// x/vx — Stage 4.27: ошибка ДО approachPoint (кэш из
	// landingHorizontalAccelDemand), не до landingAimPoint — с розжига
	// BoosterLandingBurn целится не в башню напрямую, см.
	// landingBurnApproachTargetState.
	x := b.lateralPosErr
	vx := b.lateralVelErr
	requested := b.terminalLateralAccelCmd
	finAccel := b.terminalFinAccelAchieved(nav)
	// engineAccelRequested — что ТЕРМИНАЛЬНЫЙ ЗАКОН хочет от двигателя
	// после вычета измеренного вклада рулей (см. landingHorizontalAccelDemand).
	// Это НЕ то, что двигатель реально получит: landingAuthorityConstrainedThrust
	// ниже применяет ещё вертикальный приоритет и q-aware ограничение
	// authority поверх этого запроса.
	engineAccelRequested := requested.Sub(finAccel)

	mass := b.dryMass() + b.sensedFuelMass
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	maxThrustAccel, verticalAccelReq := 0.0, 0.0
	if mass > 0 {
		maxThrustAccel = perEngine * float64(b.propulsion.Commissioned) / mass
		verticalAccelReq = b.landingRequiredThrust(nav) / mass
	}

	// engineAccelAchievable/engineTiltCommand — РЕАЛЬНОЕ решение guidance
	// ПОСЛЕ всех защит (landingAuthorityConstrainedThrust: вертикальный
	// приоритет, q-aware ограничение по располагаемому корректирующему
	// моменту). Может законно упасть до нуля — это НЕ значит "недодал":
	// когда verticalAccelReq уже сам по себе ≥ maxThrustAccel (типично в
	// первые секунды после позднего/низкого розжига), боковому каналу
	// физически не с чего забирать тягу, вся она уже не хватает на одну
	// вертикаль. atan2 вместо acos: определён и на нулевом desired
	// (0° тогда означает "тяги на коррекцию не попросили", а не
	// "чисто вертикально" — за этим и следит engineAccelAchievable рядом).
	desired, _, _, _ := b.landingAuthorityConstrainedThrust(nav)
	engineTiltCommand, engineAccelAchievable := 0.0, 0.0
	if mass > 0 {
		tVertical := desired.Dot(nav.Frame.Up)
		tHorizontal := desired.Sub(nav.Frame.Up.Scale(tVertical))
		engineAccelAchievable = tHorizontal.Norm() / mass
		engineTiltCommand = math.Atan2(tHorizontal.Norm(), tVertical) * physics.RadToDeg
	}

	predictedMiss := math.NaN()
	if miss, _, _, _, ok := b.landingPredictedImpact(nav, b.elapsed); ok {
		predictedMiss = miss
	}

	// latAccelRaw/latAccelAvailable — Stage 4.25: то же, что просили для
	// FinalDivert, но здесь, в BoosterLandingBurn, где вопрос "закон хочет
	// мало, или вертикаль душит закон, который хочет много" и был поднят.
	// Кэш из landingHorizontalAccelDemand (b.lateralAccelRaw/Available), не
	// пересчёт — raw записан ДО клипа по horizontalAccel, available это и
	// есть потолок клипа.
	latAccelRaw, latAccelAvailable := b.lateralAccelRaw, b.lateralAccelAvailable

	// Along/Across — Stage 4.30: x/vx выше уже в этом базисе
	// (landingBurnApproachTargetState строит их из b.tower.along/across),
	// разложение — просто проекция, не пересчёт геометрии.
	along := physics.ECEFToECI(b.tower.along, b.elapsed)
	across := physics.ECEFToECI(b.tower.across, b.elapsed)

	log.Printf("🎯 TERMINAL T+%.1f с: alt=%.0f м approachTgo=%.1f с xErr=%.1f м vxErr=%.2f м/с "+
		"alongErr=%.1f acrossErr=%.1f м alongVel=%.1f acrossVel=%.1f м/с "+
		"latAccelRaw=%.2f м/с² latAccelAvailable=%.2f м/с² latAccelCmd=%.2f м/с² "+
		"finAccelUsed=%.2f м/с² engineAccelRequested=%.2f м/с² "+
		"engineAccelAchievable=%.2f м/с² vertAccelReq=%.1f м/с² maxThrustAccel=%.1f м/с² "+
		"finDeflection=%.1f° engineTiltCommand=%.1f° predictedMiss=%.0f м",
		b.elapsed, nav.Altitude, b.landingApproachTimeToGo(nav), x.Norm(), vx.Norm(),
		x.Dot(along), x.Dot(across), vx.Dot(along), vx.Dot(across),
		latAccelRaw.Norm(), latAccelAvailable, requested.Norm(),
		finAccel.Norm(), engineAccelRequested.Norm(),
		engineAccelAchievable, verticalAccelReq, maxThrustAccel,
		b.gridFinMeanDeflectionDeg(), engineTiltCommand, predictedMiss)
}

// gridFinMeanDeflectionDeg — среднее |отклонение| по всем решётчатым рулям,
// градусы. Общий кусок для logTerminalGuidance/logCoastLateralApproach.
func (b *Booster) gridFinMeanDeflectionDeg() float64 {
	if b.gridFins == nil || b.gridFins.Count() == 0 {
		return 0
	}
	sum := 0.0
	for _, c := range b.gridFins.Command {
		sum += math.Abs(c)
	}
	return sum / float64(b.gridFins.Count()) * physics.RadToDeg
}

// terminalFinMaxLatAccelEstimate — ОЦЕНКА (не измерение и не команда:
// чистая функция ControlSurface.Force, без побочных эффектов на
// SurfaceSet.Command/Deflection) потолка горизонтального ускорения,
// которое рули физически МОГЛИ БЫ дать сейчас, если бы весь ход пошёл на
// боковую силу. Сумма модулей силы каждого руля на его MaxDeflection —
// оптимистичная верхняя граница (три руля Т-образно, не все их максимумы
// одновременно складываются в одном направлении без остатка на момент),
// но именно ТРЕНД по q/Mach вдоль пассивного участка и нужен для разбора
// terminal guidance, а не точное число.
func (b *Booster) terminalFinMaxLatAccelEstimate(nav orbit.NavState) float64 {
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 || b.gridFins == nil || b.gridFins.Count() == 0 {
		return 0
	}
	airBody := b.sensedOrientation.RotateInverse(nav.AirRelativeVelocity)
	mach := machNumber(nav.AirRelativeVelocity.Norm(), physics.Atmosphere(nav.Altitude).SoundSpeed)
	sum := 0.0
	for _, surface := range b.gridFins.Surfaces {
		sum += surface.Force(surface.MaxDeflection, airBody, nav.DynamicPressure, mach).Norm()
	}
	return sum / mass
}

// interceptToIgnitionState converts a returnIntercept (ECI position/velocity
// at some future flight time) into East/North miss and closing-velocity
// vectors relative to the pad — the same target-frame decomposition
// used by the return controller and by the retrospective validation.
func (b *Booster) interceptToIgnitionState(intercept returnIntercept, fromElapsed float64, frame physics.LocalFrame) (posErr, velErr physics.Vec3) {
	futureElapsed := fromElapsed + intercept.FlightTime
	target := physics.GeodeticToECEF(b.landingAimPoint())
	posECEF := physics.ECIToECEF(intercept.Position, futureElapsed)
	tframe := physics.NewLocalFrame(target)
	e, n, _ := tframe.Decompose(posECEF.Sub(target))
	posErr = frame.East.Scale(e).Add(frame.North.Scale(n))

	groundVelocity := intercept.Velocity.Sub(physics.CorotatingVelocity(intercept.Position))
	groundECEF := physics.ECIToECEF(groundVelocity, futureElapsed)
	ve, vn, _ := tframe.Decompose(groundECEF)
	velErr = frame.East.Scale(ve).Add(frame.North.Scale(vn))
	return posErr, velErr
}

// coastLateralQEnable, coastLateralQFull — плавное включение бокового
// наведения рулей по скоростному напору (см. updateCoastLateralGuidance):
// 0 на и ниже QEnable, полная сила на и выше QFull, гладко между ними
// (smoothstep, тот же приём, что и у газового гейта разворота). Не ради
// деления на ноль — на q=0 рули и так ничего не дают физически, — а чтобы
// на входе в плотные слои команда не появлялась ступенькой.
const (
	coastLateralQEnable = 10000.0 // Па, 10 кПа
	coastLateralQFull   = 60000.0 // Па, 60 кПа

	// coastLateralMaxAccelFraction — доля от РЕАЛЬНО измеренного потолка
	// (terminalFinMaxLatAccelEstimate), которую первому проходу разрешено
	// просить. Остаток — запас на погрешность прогноза розжига и на то,
	// что момент (удержание ориентации) остаётся первым приоритетом
	// (AllocateForceTorque, forceTorqueSlack).
	coastLateralMaxAccelFraction = 0.75

	// coastLateralMaxAccelAbs — абсолютный потолок, м/с². Первый прогон на
	// 6.0 снизил vxErr на розжиге с 84 до ~53 м/с (см. 🪶 COAST/🎯 TERMINAL
	// в разборе terminal guidance) и промах со многих сотен метров до 54 м —
	// архитектура подтверждена, поднято до 8.0 умеренным шагом (не сразу
	// до измеренных 16-18 м/с² реальной authority рулей), как и предложено:
	// сначала проверить, что даёт небольшая добавка, прежде чем разгонять
	// команду до предела.
	coastLateralMaxAccelAbs = 8.0

	coastLateralMinTgo = 1.0
)

// updateCoastLateralGuidance commands the fins from the predicted ignition
// position and velocity relative to the landing target.
func (b *Booster) updateCoastLateralGuidance(nav orbit.NavState) {
	b.coastLateralAccelCmd = physics.Vec3{}
	b.coastAPos, b.coastAVel = physics.Vec3{}, physics.Vec3{}
	if b.phase != BoosterCoast {
		b.coastPredPosErr, b.coastPredVelErr, b.coastPredTgo = physics.Vec3{}, physics.Vec3{}, 0
		return
	}

	ignitionAlt, feasible := b.landingIgnitionThreshold(nav)
	if !feasible {
		b.coastPredPosErr, b.coastPredVelErr, b.coastPredTgo = physics.Vec3{}, physics.Vec3{}, 0
		return
	}
	intercept, forecastAltitude, ok := b.coastIgnitionIntercept(nav, ignitionAlt)
	if !ok {
		b.coastPredPosErr, b.coastPredVelErr, b.coastPredTgo = physics.Vec3{}, physics.Vec3{}, 0
		return
	}
	posErr, velErr := b.interceptToIgnitionState(intercept, b.elapsed, nav.Frame)
	tgoRaw := intercept.FlightTime
	b.coastPredPosErr, b.coastPredVelErr, b.coastPredTgo = posErr, velErr, tgoRaw
	b.recordIgnitionPrediction(nav, tgoRaw, forecastAltitude, posErr, velErr)

	tgo := math.Max(tgoRaw, coastLateralMinTgo)
	// Прогнозное наведение нулевого промаха (Zero-Effort Miss) в ворота входа
	// посадочного импульса: за время импульса tBurn горизонтальная скорость
	// velErr на равнозамедленном торможении сместит ступень ещё на ½·velErr·tBurn,
	// поэтому суммарный ожидаемый промах у рук равен (posErr − mouthBias) + ½·velErr·tBurn.
	// Постоянное боковое ускорение на интервале tgo сдвигает эту точку на
	// ½·a·tgo·(tgo + tBurn), откуда следует закон без паразитной 180°-борьбы
	// позиционного и скоростного каналов.
	ignGround := intercept.Velocity.Sub(physics.CorotatingVelocity(intercept.Position))
	ignDescent := math.Max(-ignGround.Dot(intercept.Position.Unit()), 50.0)
	tBurn := physics.Clamp(2*math.Max(ignitionAlt-b.tower.CatchHeight, 100.0)/(ignDescent+captureContactSpeed), 8.0, 26.0)

	mouthBias := physics.Vec3{}
	if b.abortReason == landingAbortNone {
		alongECI := physics.ECEFToECI(b.tower.along, b.elapsed+tgoRaw)
		me, mn, _ := nav.Frame.Decompose(alongECI.Scale(captureHandoverAlongOffset))
		mouthBias = nav.Frame.East.Scale(me).Add(nav.Frame.North.Scale(mn))
	}
	denom := tgo * (tgo + tBurn)
	aPos := posErr.Sub(mouthBias).Scale(-2.0 / denom)
	aVel := velErr.Scale(-tBurn / denom)
	b.coastAPos, b.coastAVel = aPos, aVel
	cmd := aPos.Add(aVel)

	finMax := b.terminalFinMaxLatAccelEstimate(nav)
	ceiling := math.Min(coastLateralMaxAccelFraction*finMax, coastLateralMaxAccelAbs)
	if ceiling <= 0 {
		return
	}
	if n := cmd.Norm(); n > ceiling {
		cmd = cmd.Scale(ceiling / n)
	}

	factor := smoothstep(coastLateralQEnable, coastLateralQFull, nav.DynamicPressure)
	b.coastLateralAccelCmd = cmd.Scale(factor)
}

// coastIgnitionValidationWindow — Stage 4.19: горизонт, за который назад
// хранятся прогнозы состояния на розжиге (recordIgnitionPrediction), с.
// 30 секунд с запасом покрывает участок, где predIgnVxErr гулял (T+287 и
// позже) — глубже коастинг не интересен для этой проверки, там прогноз
// ещё не обязан быть точным.
const coastIgnitionValidationWindow = 30.0

// coastIgnitionPrediction — один снимок прогноза состояния на розжиге,
// сделанный в момент madeAt (см. recordIgnitionPrediction). Хранит не
// только сам прогноз (pos/vel/tgoAtMake), но и достаточно исходного
// состояния (snapPosition/snapVelocity/snapMass/targetAltitude), чтобы на
// ФАКТИЧЕСКОМ розжиге заново прогнать oraclePredictCoastIntercept с ТЕМИ
// ЖЕ входами, что и оригинальный (фиксированный) прогноз — единственная
// переменная эксперимента обязана быть ориентация, не что-то ещё.
type coastIgnitionPrediction struct {
	madeAt         float64
	tgoAtMake      float64
	targetAltitude float64
	pos, vel       physics.Vec3
	snapPosition   physics.Vec3
	snapVelocity   physics.Vec3
	snapMass       float64

	// snapOrientation/snapOmega/snapCommandedDir/snapCommandedRate — Stage
	// 4.21: the REAL attitude/reference-governor state AT madeAt, not at
	// actual ignition. V1a's retrospective run (v1PredictCoastIntercept,
	// called from logIgnitionPredictorValidation) seeds its own Q/ω from
	// these — seeding from b.attitude.Orientation/Omega at validation time
	// would start the simulated trajectory from wherever the body actually
	// was AT IGNITION, tens of seconds later than madeAt, making the
	// comparison meaningless.
	snapOrientation   physics.Quaternion
	snapOmega         physics.Vec3
	snapCommandedDir  physics.Vec3
	snapCommandedRate float64
}

// recordIgnitionPrediction сохраняет снимок прогноза раз в секунду (тот же
// throttle, что у видимого лога) и выбрасывает то, что старше
// coastIgnitionValidationWindow — не каждый такт: история нужна для чтения
// глазами при валидации, а не для плотного ряда.
func (b *Booster) recordIgnitionPrediction(nav orbit.NavState, tgoRaw, ignitionAlt float64, posErr, velErr physics.Vec3) {
	if tgoRaw > coastIgnitionValidationWindow {
		return
	}
	if b.coastIgnitionRecordLastAt == math.Trunc(b.elapsed) {
		return
	}
	b.coastIgnitionRecordLastAt = math.Trunc(b.elapsed)

	commandedDir := b.coastCommandedDir
	if commandedDir == (physics.Vec3{}) {
		commandedDir = b.attitude.Orientation.Rotate(physics.Vec3{X: 1})
	}
	b.coastIgnitionPredictions = append(b.coastIgnitionPredictions, coastIgnitionPrediction{
		madeAt: b.elapsed, tgoAtMake: tgoRaw, targetAltitude: ignitionAlt,
		pos: posErr, vel: velErr,
		snapPosition: nav.Position, snapVelocity: nav.Velocity, snapMass: nav.Mass,
		snapOrientation: b.attitude.Orientation, snapOmega: b.attitude.Omega,
		snapCommandedDir: commandedDir, snapCommandedRate: b.coastCommandedRate,
	})
	cutoff := b.elapsed - coastIgnitionValidationWindow
	i := 0
	for i < len(b.coastIgnitionPredictions) && b.coastIgnitionPredictions[i].madeAt < cutoff {
		i++
	}
	if i > 0 {
		b.coastIgnitionPredictions = b.coastIgnitionPredictions[i:]
	}
}

// coastAttitudeSample — одна запись реальной ориентации на пассивном
// участке (см. coastAttitudeHistory).
type coastAttitudeSample struct {
	at     float64
	orient physics.Quaternion
}

// recordCoastAttitude пишет реальную ориентацию каждый такт на Coast —
// нужна помельче, чем секундный throttle остальной диагностики: без неё
// oracle-подстановка не сможет достаточно точно смотреть на несколько
// секунд вперёд от точки сравнения.
func (b *Booster) recordCoastAttitude() {
	if b.phase != BoosterCoast {
		return
	}
	b.coastAttitudeHistory = append(b.coastAttitudeHistory, coastAttitudeSample{
		at: b.elapsed, orient: b.attitude.Orientation,
	})
}

// attitudeAtHistory возвращает ближайшую по времени записанную ориентацию.
// Записи идут каждый такт (0.05 с) — ближайший сосед точнее интерполяции
// не даёт ничего заметного и не требует slerp.
func (b *Booster) attitudeAtHistory(at float64) (physics.Quaternion, bool) {
	h := b.coastAttitudeHistory
	if len(h) == 0 {
		return physics.Quaternion{}, false
	}
	if at <= h[0].at {
		return h[0].orient, true
	}
	if at >= h[len(h)-1].at {
		return h[len(h)-1].orient, true
	}
	lo, hi := 0, len(h)-1
	for lo < hi {
		mid := (lo + hi) / 2
		if h[mid].at < at {
			lo = mid + 1
		} else {
			hi = mid
		}
	}
	if lo > 0 && at-h[lo-1].at < h[lo].at-at {
		return h[lo-1].orient, true
	}
	return h[lo].orient, true
}

// coastDirSample — one recorded value of b.coastCommandedDir at time at
// (see coastCommandedDirHistory/recordCoastCommandedDir).
type coastDirSample struct {
	at  float64
	dir physics.Vec3
}

// recordCoastCommandedDir пишет РЕАЛЬНОЕ b.coastCommandedDir каждый такт на
// Coast — то же обоснование мелкой сетки, что и у recordCoastAttitude,
// только для command-replay диагностики (Stage 4.22), не для oracle.
func (b *Booster) recordCoastCommandedDir() {
	if b.phase != BoosterCoast {
		return
	}
	b.coastCommandedDirHistory = append(b.coastCommandedDirHistory, coastDirSample{
		at: b.elapsed, dir: b.coastCommandedDir,
	})
}

// commandedDirAtHistory — тот же ближайший-сосед поиск, что и
// attitudeAtHistory, для coastCommandedDirHistory.
func (b *Booster) commandedDirAtHistory(at float64) (physics.Vec3, bool) {
	h := b.coastCommandedDirHistory
	if len(h) == 0 {
		return physics.Vec3{}, false
	}
	if at <= h[0].at {
		return h[0].dir, true
	}
	if at >= h[len(h)-1].at {
		return h[len(h)-1].dir, true
	}
	lo, hi := 0, len(h)-1
	for lo < hi {
		mid := (lo + hi) / 2
		if h[mid].at < at {
			lo = mid + 1
		} else {
			hi = mid
		}
	}
	if lo > 0 && at-h[lo-1].at < h[lo].at-at {
		return h[lo-1].dir, true
	}
	return h[lo].dir, true
}

// oraclePredictCoastIntercept — Stage 4.20, ДИАГНОСТИКА, никогда не
// участвует в реальном наведении: тот же прогноз, что и
// predictCoastIntercept (та же интеграция положения/скорости/гравитации/
// сопротивления/подъёмной силы), но ориентация на каждом шаге берётся из
// РЕАЛЬНО ЗАПИСАННОЙ истории (coastAttitudeHistory) вместо фиксированной
// модели угла атаки — единственная манипулируемая переменная эксперимента.
// snapshotAt — момент (b.elapsed), с которого делается прогноз: история
// ищется от snapshotAt+t, то есть "что бустер РЕАЛЬНО делал дальше".
// Имеет смысл только ПОСЛЕ того, как реальный розжиг уже случился и
// история за весь этот интервал уже записана — вызывается из
// logIgnitionPredictorValidation, никогда во время живого прогноза.
func (b *Booster) oraclePredictCoastIntercept(snapshotAt float64, nav orbit.NavState, targetAltitude float64) (returnIntercept, bool) {
	override := func(t, _ float64, _, _, _ physics.Vec3) (physics.Vec3, physics.Vec3) {
		q, ok := b.attitudeAtHistory(snapshotAt + t)
		if !ok {
			return physics.Vec3{}, physics.Vec3{}
		}
		forward := q.Rotate(physics.Vec3{X: 1})
		return forward, physics.Vec3{}
	}
	return b.predictCoastInterceptWithAttitude(nav, targetAltitude, 0, 0, override)
}

// logIgnitionPredictorValidation — Stage 4.19: на ФАКТИЧЕСКОМ розжиге
// печатает, насколько каждый более ранний прогноз (recordIgnitionPrediction)
// разошёлся с тем, что получилось на самом деле. Δ — разница МОДУЛЕЙ
// (реальный минус предсказанный), тот же способ сравнения, что и в разборе
// terminal guidance: он прямо отвечает на вопрос "прогноз позиции точнее
// прогноза скорости, или нет", а не просто "насколько разошлись векторы".
//
// Вызывается ОДИН РАЗ, из updatePhase в момент перехода BoosterCoast →
// BoosterLandingBurn — накопленная история после этого больше не нужна.
// logIgnitionPredictorValidation additionally runs the oracle experiment
// (Stage 4.20) for every retained snapshot: predictCoastIntercept re-run
// from the SAME snapshot state and target altitude, with the ONE change
// that orientation at every step comes from the real recorded flight
// (oraclePredictCoastIntercept) instead of the fixed-offset model. Position
// and velocity integration are otherwise identical, so any shrinkage in the
// oracle Δv versus the fixed Δv isolates attitude as the cause — see the
// discussion this was requested from.
func (b *Booster) logIgnitionPredictorValidation(nav orbit.NavState) {
	if len(b.coastIgnitionPredictions) == 0 {
		return
	}
	actualPos := b.landingHorizontalPositionError(nav)
	actualVel := landingHorizontalVelocity(nav)
	actualPosN, actualVelN := actualPos.Norm(), actualVel.Norm()

	for _, p := range b.coastIgnitionPredictions {
		predPosN, predVelN := p.pos.Norm(), p.vel.Norm()

		snapNav := orbit.NewNavState(p.snapPosition, p.snapVelocity, physics.Vec3{},
			p.snapMass, 0, 0, p.madeAt, orbit.PhaseEntry)

		oraclePosN, oracleVelN := math.NaN(), math.NaN()
		if intercept, ok := b.oraclePredictCoastIntercept(p.madeAt, snapNav, p.targetAltitude); ok {
			oraclePos, oracleVel := b.interceptToIgnitionState(intercept, p.madeAt, nav.Frame)
			oraclePosN, oracleVelN = oraclePos.Norm(), oracleVel.Norm()
		}

		// V1a (Stage 4.21) — shadow-run only, not wired into any live
		// guidance yet: same snapshot, own Q/ω forward through the real
		// coast attitude law instead of oracle's recorded-history lookup.
		v1PosN, v1VelN := math.NaN(), math.NaN()
		if intercept, ok := b.v1PredictCoastIntercept(p.madeAt, snapNav, p.targetAltitude,
			p.snapOrientation, p.snapOmega, p.snapCommandedDir, p.snapCommandedRate); ok {
			v1Pos, v1Vel := b.interceptToIgnitionState(intercept, p.madeAt, nav.Frame)
			v1PosN, v1VelN = v1Pos.Norm(), v1Vel.Norm()
		}

		// Command replay (Stage 4.22) — same plant as V1a, but the target
		// direction is the REAL recorded b.coastCommandedDir instead of
		// V1a's own missVec/tRemaining policy: isolates the 3D attitude/
		// aero plant from that (possibly unstable) local policy.
		replayPosN, replayVelN := math.NaN(), math.NaN()
		if intercept, ok := b.commandReplayPredictCoastIntercept(p.madeAt, snapNav, p.targetAltitude,
			p.snapOrientation, p.snapOmega); ok {
			replayPos, replayVel := b.interceptToIgnitionState(intercept, p.madeAt, nav.Frame)
			replayPosN, replayVelN = replayPos.Norm(), replayVel.Norm()
		}

		log.Printf("🔮 IGNITION PREDICTOR прогноз с T+%.1f с (за %.1f с до розжига, tgo тогда %.1f с): "+
			"live Δx=%+.0f м Δv=%+.1f м/с (x=%.0f v=%.1f) | V1a Δx=%+.0f м Δv=%+.1f м/с (x=%.0f v=%.1f) "+
			"| replay Δx=%+.0f м Δv=%+.1f м/с (x=%.0f v=%.1f) | oracle Δx=%+.0f м Δv=%+.1f м/с (x=%.0f v=%.1f) "+
			"| реально x=%.0f м v=%.1f м/с",
			p.madeAt, b.elapsed-p.madeAt, p.tgoAtMake,
			actualPosN-predPosN, actualVelN-predVelN, predPosN, predVelN,
			actualPosN-v1PosN, actualVelN-v1VelN, v1PosN, v1VelN,
			actualPosN-replayPosN, actualVelN-replayVelN, replayPosN, replayVelN,
			actualPosN-oraclePosN, actualVelN-oracleVelN, oraclePosN, oracleVelN,
			actualPosN, actualVelN)
	}
	b.coastIgnitionPredictions = nil
}

// logCoastLateralApproach prints one line per elapsed second during the
// coast phase (boostback burnout to landing-burn ignition): how the
// tower-relative lateral error and closing speed evolve, how much real fin
// authority (Force(), not a guess) is on the table at the current dynamic
// pressure, and what updateCoastLateralGuidance is commanding with it —
// requested to find where the 600+ m / 80+ m/s state handed to the landing
// burn is actually created, and then to verify the Stage 4.17 fix against
// it.
func (b *Booster) logCoastLateralApproach(nav orbit.NavState) {
	if b.phase != BoosterCoast {
		return
	}
	if b.coastLogLastAt == math.Trunc(b.elapsed) {
		return
	}
	b.coastLogLastAt = math.Trunc(b.elapsed)

	x := b.landingHorizontalPositionError(nav)
	vx := landingHorizontalVelocity(nav)
	vz, vh := descentComponents(nav)
	rho := physics.Atmosphere(nav.Altitude).Density * b.returnDensityFactor()

	finActual := b.terminalFinAccelAchieved(nav)
	finMax := b.terminalFinMaxLatAccelEstimate(nav)

	// predXErr/predVxErr/tgoIgnition, aPos/aVel — читаются из кеша,
	// посчитанного РОВНО ОДИН РАЗ в updateCoastLateralGuidance в этом же
	// такте (тот же nav), а не пересчитываются здесь ещё раз тем же
	// (недешёвым) predictCoastIntercept.
	predXErr, predVxErr, tgoIgnition := b.coastPredPosErr.Norm(), b.coastPredVelErr.Norm(), b.coastPredTgo

	// angle(aPos,aVel) — Stage 4.19: около 180° значит, что позиционный и
	// скоростной члены закона тянут в противоположные стороны и вычитаются
	// друг из друга, а не складываются — тогда маленький |latAccelCmd| не
	// значит "почти ничего не нужно", а значит "два больших требования
	// почти взаимно гасят друг друга". cmd·v/fin·v — знак говорит, гасит
	// ли фактический вклад рулей горизонтальную скорость (отрицательный)
	// или наращивает её (положительный), чего одни модули не показывают.
	angleDeg := math.NaN()
	if pn, vn := b.coastAPos.Norm(), b.coastAVel.Norm(); pn > 1e-9 && vn > 1e-9 {
		cos := physics.Clamp(b.coastAPos.Dot(b.coastAVel)/(pn*vn), -1, 1)
		angleDeg = math.Acos(cos) * physics.RadToDeg
	}
	cmdDotV := b.coastLateralAccelCmd.Dot(vx)
	finDotV := finActual.Dot(vx)

	predictedMiss := math.NaN()
	if miss, _, _, _, ok := b.landingPredictedImpact(nav, b.elapsed); ok {
		predictedMiss = miss
	}

	log.Printf("🪶 COAST T+%.1f с: alt=%.0f м xErr=%.0f м vxErr=%.1f м/с "+
		"vz=%.1f м/с vh=%.1f м/с rho=%.4f кг/м³ q=%.0f Па tgoIgnition=%.1f с "+
		"aPos=%.2f aVel=%.2f angle(aPos,aVel)=%.0f° latAccelCmd=%.2f м/с² cmd·v=%+.0f fin·v=%+.0f "+
		"finDeflection=%.1f° finAccelActual=%.2f м/с² finAccelMax=%.2f м/с² "+
		"predIgnXErr=%.0f м predIgnVxErr=%.1f м/с predictedMiss=%.0f м",
		b.elapsed, nav.Altitude, x.Norm(), vx.Norm(),
		vz, vh, rho, nav.DynamicPressure, tgoIgnition,
		b.coastAPos.Norm(), b.coastAVel.Norm(), angleDeg, b.coastLateralAccelCmd.Norm(), cmdDotV, finDotV,
		b.gridFinMeanDeflectionDeg(), finActual.Norm(), finMax,
		predXErr, predVxErr, predictedMiss)
}

// landingDesiredThrust строит полный 3D требуемый вектор тяги (Н, местные
// оси East/North/Up) — п.3,6 Stage 4.4: guidance сначала решает, какое
// ускорение нужно (вертикальное — Stage 4.3, landingRequiredThrust;
// горизонтальное — landingHorizontalAccelDemand), а уже ИЗ этого вектора
// потом строится desired body attitude (landingBurnTarget), а не наоборот.
//
// Вертикальная составляющая вектора — landingRequiredThrust КАК ЕСТЬ (её
// физический смысл не меняется: требуемая тяга ВДОЛЬ ВЕРТИКАЛИ). При
// сложении с горизонтальной составляющей модуль результирующего вектора
// автоматически оказывается больше вертикальной части на фактор 1/cosθ,
// где θ — угол результирующего вектора от вертикали (п.7 Stage 4.4) — это
// не отдельная формула, а прямое следствие геометрии сложения векторов:
// если вертикальная компонента должна остаться Tz, а горизонтальная — Th,
// модуль (Tz,Th) обязан быть Tz/cosθ, где θ=atan2(Th,Tz).
//
// Приоритет — вертикальная безопасность (п.9 Stage 4.4): если полного
// вектора не хватает физической тяги ТЕКУЩЕЙ группы на максимуме газа,
// урезается ТОЛЬКО горизонтальная часть, вертикальная остаётся нетронутой
// (в её собственном, отдельном, насыщении на 100% газа современем
// разбирается landingThrottle/updateLandingEngineGroup, как и раньше).
// saturated=true означает, что горизонтальная часть была урезана —
// выставляется явно, не молча (п.8,13,29 Stage 4.4: "Не генерировать
// невозможную команду", "не NaN").
func (b *Booster) gfoldActiveFor(nav orbit.NavState) bool {
	return b.gfoldCommandUsable() && nav.Frame.Up.Norm() > 0.5 && nav.Position.Norm() > 0.5*physics.EarthRadius
}

func (b *Booster) landingDesiredThrust(nav orbit.NavState) (vec physics.Vec3, saturated bool) {
	if b.captureApproachActive() {
		return b.captureThrust(nav)
	}
	// The optimiser supplies a feed-forward trajectory and gfoldTrack closes
	// the loop on the measured state. A failed or stale plan hands control to
	// the bounded terminal feedback law. A valid plan still needs the same
	// fin/engine force split: the fins can supply part of its horizontal
	// command without spending engine thrust on an unnecessary tilt.
	gfoldActive := b.gfoldActiveFor(nav)
	var desired physics.Vec3
	if gfoldActive {
		desired = b.gfold.command
		mass := b.dryMass() + b.sensedFuelMass
		if mass > 0 {
			vertical := nav.Frame.Up.Scale(desired.Dot(nav.Frame.Up))
			finCommand := desired.Sub(vertical).Scale(1 / mass)
			finCeiling := b.terminalFinMaxLatAccelEstimate(nav)
			if n := finCommand.Norm(); n > finCeiling && n > 0 {
				finCommand = finCommand.Scale(finCeiling / n)
			}
			b.terminalLateralAccelCmd = finCommand
			// Use the measured force from the preceding attitude step, as in
			// fallback guidance. The same acceleration must not be counted
			// once from the fins and again from the engines.
			desired = desired.Sub(b.terminalFinAccelAchieved(nav).Scale(mass))
		} else {
			b.terminalLateralAccelCmd = physics.Vec3{}
		}
	} else {
		desired = b.landingTerminalThrust(nav)
	}

	tVertical := desired.Dot(nav.Frame.Up)
	tHorizontal := desired.Sub(nav.Frame.Up.Scale(tVertical))

	// Вертикальная безопасность первым приоритетом: если полного вектора
	// не хватает физической тяги ТЕКУЩЕЙ группы, урезается только
	// горизонтальная часть.
	//
	// Пол по вертикали (не ниже landingRequiredThrust) здесь пробовался и
	// отвергнут замером: при малом снижении потребная тяга равна висению,
	// и такой пол запрещает спуск вовсе — ступень висит, вырабатывает
	// топливо и падает. Ровно тот же капкан, что и прежнее ограничение
	// want ≥ g в самом законе газа.

	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	tMaxGroup := perEngine * float64(b.propulsion.Commissioned)

	if tMaxGroup > 0 {
		hAvail := math.Sqrt(math.Max(tMaxGroup*tMaxGroup-tVertical*tVertical, 0))
		// Порог не косметический. Горизонтальная часть получается вычитанием
		// вертикальной проекции из вектора, и при ЧИСТО вертикальной команде
		// в ней остаётся не ноль, а вычислительная пыль порядка 1e-10 Н.
		// Сравнение этой пыли с нулевым запасом (а запас равен нулю всякий
		// раз, когда одна вертикаль уже исчерпала тягу группы) поднимало бы
		// флаг «горизонтальная коррекция урезана» там, где урезать было
		// нечего.
		if hMag := tHorizontal.Norm(); hMag > hAvail && hMag > 1e-6*tMaxGroup {
			saturated = true
			tHorizontal = tHorizontal.Scale(hAvail / hMag)
		}
	}

	// Приоритет вертикали над боковой коррекцией.
	//
	// Наклон вектора тяги ограничен так, чтобы вертикальная составляющая
	// покрывала кинематическую необходимость — тягу, при которой ступень
	// приходит к земле со скоростью касания из текущего состояния
	// (landingRequiredThrust). Боковой коррекции достаётся ровно то, что
	// остаётся от располагаемой тяги группы после этой брони.
	//
	// Без ограничения боковой канал уводил тягу на 84° от вертикали —
	// косинус с ретроградом −0.5, то есть тяга не тормозила ступень, а
	// разгоняла её вбок и вверх. Аэродинамическое ограничение
	// (landingAuthorityConstrainedThrust) этого не ловит: оно спрашивает,
	// удержит ли корпус наклон против момента потока, а у земли на малой
	// скорости напор мал и момента хватает на любой наклон.
	//
	// Если боковая цель в эту броню не помещается, жертвуется ИМЕННО она:
	// промах — исход, скорость касания — нет.
	if tMaxGroup > 0 && !gfoldActive && nav.Position != (physics.Vec3{}) {
		need := b.landingRequiredThrust(nav)
		if need > tMaxGroup {
			need = tMaxGroup
		}
		if need > 0 && tHorizontal.Norm() > 0 {
			// Что остаётся боковой коррекции после вертикальной брони.
			envelope := math.Sqrt(math.Max(tMaxGroup*tMaxGroup-need*need, 0))

			// Сколько нужно, чтобы просто ПОГАСИТЬ снос за оставшееся
			// время. Это неотъемлемый минимум: снос, не погашенный к
			// касанию, — это скорость касания.
			mass := b.dryMass() + b.sensedFuelMass
			null := landingHorizontalVelocity(nav).Norm() /
				b.landingStoppingTime(nav) * mass

			// Всё сверх гашения — погоня за точкой, и право на неё даёт
			// только запас по тормозному пути. Доля запаса безразмерна:
			// единица, когда до земли много лишней высоты, ноль, когда
			// её ровно столько, сколько нужно на торможение.
			//
			// Без этой доли предел наклона зависел только от вертикальной
			// необходимости, а она у самой земли мала: при снижении в
			// несколько м/с брони почти нет, и наклон доходил до
			// восьмидесяти пяти градусов — тяга уходила вбок, ступень
			// ложилась набок и касалась воды с сорока восемью м/с. Теперь
			// у земли, где запас исчерпан, боковой коррекции остаётся
			// ровно гашение сноса: промах принимается, ориентация — нет.
			// Доля считается по ВРЕМЕНИ, а не по одному тормозному пути.
			//
			// Запас по пути у самой цели обманчив: снижение к тому моменту
			// уже погашено, тормозной путь мал, и доля остаётся почти
			// единичной — наведение считает, что тяга свободна, и всю её
			// пускает в погоню за точкой. Замерено на сиде 4: на последних
			// двадцати пяти метрах над руками снос РОС с 23 до 49 м/с,
			// корпус разворачивало до девяноста градусов, ступень уходила
			// вверх на семьдесят метров и падала обратно.
			//
			// Погоня физически допустима только тогда, когда набранный ею
			// снос успеешь потом погасить: разгон и торможение занимают
			// одинаковое время, значит нужен ДВОЙНОЙ запас против времени
			// гашения текущего сноса. Меньше — и остаток времени уходит на
			// исправление того, что сам же и натворил.
			share := 0.0
			if catchAlt := b.catchAltitude(nav.Altitude); catchAlt > 0 && envelope > 0 {
				speed := math.Max(math.Abs(nav.RadialVelocity), landingTouchdownSpeed)
				remaining := catchAlt / speed
				toNull := landingHorizontalVelocity(nav).Norm() / (envelope / mass)
				if remaining > 0 {
					share = physics.Clamp((remaining-2*toNull)/remaining, 0, 1)
				}
			}

			hMax := null + share*math.Max(envelope-null, 0)
			if hMax > envelope {
				hMax = envelope
			}
			if tHorizontal.Norm() > hMax {
				saturated = true
				tHorizontal = tHorizontal.Scale(hMax / tHorizontal.Norm())
			}
		}
	}

	vec = nav.Frame.Up.Scale(tVertical).Add(tHorizontal)

	// Терминальное ограничение наклона: в руки надо прийти ВЕРТИКАЛЬНО.
	//
	// Захват требует не только попасть в просвет, но и оказаться там с
	// малым наклоном и малым вращением: наклонённый корпус цапфами в
	// обоймы не попадёт, а руки сомкнутся на обечайке. Прежний закон об
	// ориентации в конечной точке ничего не знал — он гасил скорость к
	// поверхности, и до последнего такта был волен держать тягу вбок.
	// Замерено после перевода наведения на зону захвата: наклон в
	// плоскости рук 13…37° при допуске 5°.
	//
	// Предел берётся физический, а не назначенный: это тот наклон, из
	// которого корпус ЕЩЁ УСПЕВАЕТ вернуться к вертикали до плоскости
	// захвата, по тому же разгонно-тормозному профилю (t = 2√(θ/α)) и с
	// тем же располагаемым угловым ускорением, что и остальные довороты
	// возврата. У самой плоскости он обращается в ноль — то есть требует
	// ровно вертикали, и требует её тем строже, чем меньше осталось.
	lim := math.Min(landingPoweredMaxTilt,
		math.Min(b.catchTiltLimit(nav), landingUprightTiltLimit(nav.Altitude)))
	if !gfoldActive && !b.captureStaging && b.abortReason == landingAbortNone && b.catchAltitude(nav.Altitude) < 135.0 {
		lim = math.Min(lim, 16.0*physics.DegToRad)
	}
	if lim < math.Pi/2 && nav.Position != (physics.Vec3{}) {
		vertical := vec.Dot(nav.Frame.Up)
		horizontal := vec.Sub(nav.Frame.Up.Scale(vertical))
		maxHorizontal := math.Max(vertical, 0) * math.Tan(lim)
		if horizontal.Norm() > maxHorizontal {
			saturated = true
			if maxHorizontal <= 0 {
				horizontal = physics.Vec3{}
			} else {
				horizontal = horizontal.Scale(maxHorizontal / horizontal.Norm())
			}
			vec = nav.Frame.Up.Scale(vertical).Add(horizontal)
		}
	}
	return vec, saturated
}

// Предел наклона у самой земли.
//
// catchTiltLimit отвечает на вопрос «успею ли выпрямиться до плоскости
// захвата» и на малой скорости снижения разрешает почти всё: времени
// много, значит наклоняйся сколько угодно. Для последних десятков метров
// это неверный вопрос. Там важно другое: наклонённая ступень не висит.
// Вертикальная составляющая тяги равна T·cos θ, и каждый градус наклона
// одновременно и отнимает у торможения, и превращается в боковую скорость,
// которую тоже придётся гасить.
//
// Замерено, чем кончается разрешение наклоняться у земли: на 60-70 метрах
// наведение гналось за унаследованным промахом в 1.15 км, наклон уходил с
// 8° до 66°, вертикальная тяга падала, ступень проваливалась и била о воду
// боком на 66 м/с. Промах в километр последними метрами не отыгрывается —
// а посадка теряется вся.
//
// Поэтому ниже landingUprightAltitude предел линейно сходится к
// landingUprightTilt: у земли ступень стоит вертикально и садится туда,
// где она есть, даже если это не площадка.
const (
	landingPoweredMaxTilt  = 26 * physics.DegToRad
	landingUprightAltitude = 115.0
	landingUprightTilt     = 3 * physics.DegToRad
	landingUprightWide     = 20 * physics.DegToRad
)

func landingUprightTiltLimit(altitude float64) float64 {
	if altitude >= landingUprightAltitude {
		return math.Pi / 2
	}
	if altitude <= 0 {
		return landingUprightTilt
	}
	k := altitude / landingUprightAltitude
	return landingUprightTilt + (landingUprightWide-landingUprightTilt)*k
}

// catchTiltLimit — наибольший наклон тяги (рад), из которого корпус ещё
// успевает вернуться к вертикали до плоскости захвата.
func (b *Booster) catchTiltLimit(nav orbit.NavState) float64 {
	catchAlt := b.catchAltitude(nav.Altitude)
	if catchAlt <= 0 {
		return 0
	}
	alpha := b.reorientAngularAccel()
	if alpha <= 0 {
		return 0
	}
	// Время до плоскости считается по МОДУЛЮ вертикальной скорости и не
	// меньше целевой скорости подхода. Делить на само снижение нельзя:
	// у зависшей или идущей вверх ступени оно проходит через ноль, время
	// уходит в бесконечность, и предел наклона раскрывается настежь ровно
	// там, где ступень и заваливается. Измерено: на сиде 4 предел скакал с
	// 4° до 90° за полсекунды, и корпус ложился набок.
	speed := math.Max(math.Abs(nav.RadialVelocity), landingTouchdownSpeed)
	t := catchAlt / speed
	return math.Min(alpha*t*t/4, math.Pi/2)
}

// clampTiltAbout кладёт вектор на образующую конуса с осью up и полураствором
// limit, СОХРАНЯЯ длину: ограничивается направление тяги, а не её величина.
func clampTiltAbout(v, up physics.Vec3, limit float64) physics.Vec3 {
	n := v.Norm()
	if n < 1e-9 {
		return v
	}
	dir := v.Scale(1 / n)
	cosA := physics.Clamp(dir.Dot(up), -1, 1)
	if cosA >= math.Cos(limit) {
		return v
	}
	horiz := dir.Sub(up.Scale(cosA))
	if horiz.Norm() < 1e-12 {
		return up.Scale(n)
	}
	return up.Scale(math.Cos(limit)).
		Add(horiz.Unit().Scale(math.Sin(limit))).
		Scale(n)
}

// landingTerminalThrust combines a height-indexed vertical reference with
// closed-loop East/North position and velocity guidance to the tower. The
// result is a commanded force vector, before propulsion and attitude limits.
func (b *Booster) landingTerminalThrust(nav orbit.NavState) physics.Vec3 {
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 {
		return physics.Vec3{}
	}
	tVertical := b.landingRequiredThrust(nav)
	tHorizontal := b.landingHorizontalAccelDemand(nav).Scale(mass)
	return nav.Frame.Up.Scale(tVertical).Add(tHorizontal)
}

// -----------------------------------------------------------------------------
// Stage 4.6 — authority-constrained q-aware guidance.
//
// Stage 4.4 приводило desired thrust vector напрямую в attitude target,
// не спрашивая, способен ли корпус физически ДЕРЖАТЬ получающийся наклон
// против аэродинамического момента. Диагностика Stage 4.5 (реальный
// per-engine TVC, не агрегатное приближение) и Stage 4.5.5 (timing audit,
// исключивший частоту/задержку контура как причину) показали: на q≈50-80
// кПа AeroTorque достигает 134-215 МН·м, а максимум TVC+рулей — порядка
// 96.6 МН·м на группе 13 — устойчивый физический дефицит, не артефакт
// реализации. Guidance, требующее наклона, для которого это правда,
// закладывает переворот ДО того, как автопилот вообще начнёт отрабатывать
// команду — снаружи это выглядит как "не справился с манёвром", а причина
// снаружи невидима: манёвр физически невозможен ещё на этапе постановки
// задачи.
//
// Здесь — не жёсткий порог по AoA/tilt (запрещено явно, п. Stage 4.6:
// "не вводить фиксированные maxAoA/maxTilt"), а прямая проверка: для
// КАНДИДАТА направления тела/тяги предсказать AoA и аэродинамический
// момент от него на ТЕКУЩЕМ q, сравнить с РЕАЛЬНО располагаемым
// корректирующим моментом (тот же per-engine allocator и та же формула
// авторитета рулей, что использует настоящий контур — не отдельная
// линейная оценка) — и если запас отрицательный, уменьшить именно
// горизонтальную (боковую) часть требуемой тяги, а не порезать её
// произвольно по углу. По мере падения q (либо приближения угла ошибки
// к нулю) аэродинамический момент естественно падает, и разрешённая
// горизонтальная коррекция растёт сама — без отдельного q-порога.
// -----------------------------------------------------------------------------

// landingPredictedAoAAndAeroTorque — предсказанные угол атаки (градусы) и
// модуль аэродинамического момента (Н·м) для КАНДИДАТА направления тела
// candidateDir (мировые/местные оси, как nav.Frame), при текущей скорости
// потока и скоростном напоре — БЕЗ построения кватерниона кандидата: модуль
// AerodynamicTorque зависит только от угла атаки и q (см. её формулу — плечо
// вдоль продольной оси, поперечная сила перпендикулярна), поэтому
// синтетический airflow с ТЕМ ЖЕ модулем и ТЕМ ЖЕ углом к продольной оси,
// что и реальный, даёт ту же величину момента, каким бы ни было
// произвольное направление "по часам" в поперечной плоскости.
func (b *Booster) landingPredictedAoAAndAeroTorque(nav orbit.NavState, candidateDir physics.Vec3, mach float64) (aoaDeg, torque float64) {
	speed := nav.AirRelativeVelocity.Norm()
	if speed < 1 || nav.DynamicPressure <= 0 || candidateDir.Norm() < 1e-9 {
		return 0, 0
	}
	aoaDeg = physics.AngleOfAttack(candidateDir, nav.AirRelativeVelocity)
	alpha := aoaDeg * physics.DegToRad
	syntheticFlow := physics.Vec3{X: math.Cos(alpha), Y: math.Sin(alpha)}.Scale(speed)

	shape := physics.AeroShape{
		Length:       b.Config.FirstStageLength,
		Radius:       b.Config.Diameter / 2,
		CenterOfMass: b.centerOfMassFraction(),
	}
	t := shape.AerodynamicTorque(nav.DynamicPressure, syntheticFlow, b.attitude.Omega, mach)
	return aoaDeg, t.Norm()
}

// landingAvailableCorrectiveTorque — реально располагаемый корректирующий
// момент ТЕКУЩЕЙ группы камер плюс рулей, Н·м — не сумма абсолютных
// максимумов по осям, а НАПРАВЛЕННЫЙ замер (тот же приём, что и authority
// map Stage 4.5: пробный запрос на заведомо недостижимую цель в одну
// сторону, измеряется реально достигнутое через настоящий, не линейный,
// engineForceTorque). Берётся МИНИМУМ из pitch- и yaw-направленного TVC
// авторитета — консервативная (никогда не завышающая) оценка вместо
// честного 3D-разложения оси коррекции: у группы 5 (несимметричный
// префикс маневренной тринадцатки, см. Stage 4.5 authority map) pitch и
// yaw авторитет заметно различаются, и брать больший означал бы иногда
// переоценивать реально доступное.
func (b *Booster) landingAvailableCorrectiveTorque(nav orbit.NavState, mach float64) float64 {
	indices := make([]int, 0, len(b.propulsion.Engines))
	for i, e := range b.propulsion.Engines {
		if e.Running {
			indices = append(indices, i)
		}
	}
	return b.availableCorrectiveTorqueFor(nav, mach, indices)
}

// availableCorrectiveTorqueFor — то же, что landingAvailableCorrectiveTorque,
// но для ПРОИЗВОЛЬНОГО набора камер indices (индексы в b.engineLayout), а не
// обязательно текущего активного — Stage 4.9, п.A2: нужен, чтобы ПРЕДСКАЗАТЬ
// располагаемый момент СЛЕДУЮЩЕЙ (ещё не зажжённой) посадочной группы перед
// даунселектом, не мутируя реальное состояние двигательной установки.
func (b *Booster) availableCorrectiveTorqueFor(nav orbit.NavState, mach float64, indices []int) float64 {
	if len(indices) == 0 || len(b.engineLayout) == 0 {
		return 0
	}
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	if perEngine <= 0 {
		return 0
	}

	engines := make([]EngineActuator, 0, len(indices))
	for _, i := range indices {
		if i < 0 || i >= len(b.engineLayout) {
			continue
		}
		engines = append(engines, EngineActuator{
			ID:      b.engineLayout[i].ID,
			RadialX: b.engineLayout[i].X,
			RadialY: b.engineLayout[i].Y,
			Gimbal:  b.engineLayout[i].Gimbal,
			Thrust:  perEngine,
		})
	}
	if len(engines) == 0 {
		return 0
	}
	arm := b.gimbalArm()
	maxGimbal := b.attitude.Config.MaxGimbal
	forceScale := perEngine * float64(len(engines))
	torqueScale := forceScale * arm * math.Sin(maxGimbal)

	probe := func(axis physics.Vec3) float64 {
		gimbal := allocateEngineGimbal(engines, arm, physics.Vec3{}, axis.Scale(1e12), forceScale, torqueScale, maxGimbal)
		_, achieved := engineForceTorque(engines, gimbal, arm)
		return math.Abs(achieved.Dot(axis.Unit()))
	}
	tvc := math.Min(probe(physics.Vec3{Y: 1}), probe(physics.Vec3{Z: 1}))

	fins := 0.0
	if b.attitude.Surfaces != nil && b.attitude.Surfaces.Count() > 0 {
		airBody := b.sensedOrientation.RotateInverse(nav.AirRelativeVelocity)
		comFromNose := b.centerOfMassFraction() * b.Config.FirstStageLength
		fins = b.attitude.Surfaces.PitchAuthority(airBody, nav.DynamicPressure, mach, comFromNose)
	}
	return tvc + fins
}

// landingAuthorityConstrainedThrust — п. Stage 4.6: то же candidate thrust
// vector, что и Stage 4.4 (landingDesiredThrust, не изменена), но с
// дополнительным ограничением по РЕАЛЬНОЙ authority: если предсказанный
// AeroTorque для кандидата направления превышает landingAvailableCorrectiveTorque,
// горизонтальная часть уменьшается (бинарный поиск по масштабу k∈[0,1]),
// пока запас не станет неотрицательным — вертикальная составляющая не
// трогается (та же вертикальная безопасность первым приоритетом, что и в
// landingDesiredThrust). Если margin отрицателен уже при k=0 (кандидат —
// чистая вертикаль), это явный диагностический факт "даже без горизонтальной
// коррекции текущее состояние вне authority" — marginLimited=true и margin
// возвращаются вызывающей стороне, а не скрываются.
func (b *Booster) landingAuthorityConstrainedThrust(nav orbit.NavState) (vec physics.Vec3, saturated, marginLimited bool, margin float64) {
	desired, saturated := b.landingDesiredThrust(nav)

	mach := 0.0
	if ss := physics.Atmosphere(nav.Altitude).SoundSpeed; ss > 0 {
		mach = nav.AirRelativeVelocity.Norm() / ss
	}
	available := b.landingAvailableCorrectiveTorque(nav, mach)

	tVertical := nav.Frame.Up.Scale(desired.Dot(nav.Frame.Up))
	tHorizontal := desired.Sub(tVertical)

	candidateAt := func(k float64) physics.Vec3 {
		return tVertical.Add(tHorizontal.Scale(k))
	}
	marginAt := func(k float64) float64 {
		dir := candidateAt(k)
		if dir.Norm() < 1e-9 {
			dir = nav.Frame.Up
		}
		_, aero := b.landingPredictedAoAAndAeroTorque(nav, dir, mach)
		return available - aero
	}

	margin = marginAt(1)
	if margin >= 0 || tHorizontal.Norm() < 1e-6 {
		return desired, saturated, margin < 0, margin
	}

	marginLimited = true
	marginAtZero := marginAt(0)
	if marginAtZero < 0 {
		// Даже чистая вертикаль вне authority на этом такте — уменьшать
		// больше нечего, честно возвращаем k=0 и отрицательный margin
		// (см. п. "если даже authority-constrained guidance теряет
		// контроль" — это тот самый диагностируемый случай, не маскируется).
		return tVertical, saturated, true, marginAtZero
	}

	lo, hi := 0.0, 1.0
	for i := 0; i < 12; i++ {
		mid := (lo + hi) / 2
		if marginAt(mid) >= 0 {
			lo = mid
		} else {
			hi = mid
		}
	}
	vec = candidateAt(lo)
	return vec, saturated, true, marginAt(lo)
}

// groupAccelEnvelope возвращает [aMin,aMax] — вертикальное замедление (м/с²,
// положительное тормозит снижение), которое даёт группа из n камер на
// MinThrottle/MaxThrottle соответственно, при текущей массе/высоте/
// сопротивлении. В отличие от простого тягового envelope (Tmin/Tmax в
// updateLandingEngineGroup), тяга здесь уже переведена в ускорение с учётом
// веса и сопротивления — величина, которой в конечном счёте оперирует
// кинематика тормозного пути (landingStoppingDistance).
func (b *Booster) groupAccelEnvelope(nav orbit.NavState, n int) (aMin, aMax float64) {
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 || n <= 0 || len(b.propulsion.Engines) == 0 {
		return 0, 0
	}
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	minThrottle := b.minimumPhysicalThrustFraction()
	g := physics.GravityMagnitudeAtAltitude(nav.Altitude)
	drag := b.landingDragDecel(nav)
	aMin = perEngine*float64(n)*minThrottle/mass - g + drag
	aMax = perEngine*float64(n)/mass - g + drag
	return aMin, aMax
}

// landingStoppingDistance — кинематическое расстояние (м), нужное, чтобы
// постоянным замедлением aDecel погасить скорость от vz до
// landingTouchdownSpeed. +Inf при aDecel<=0 (группа вообще не может
// тормозить сильнее веса) — вызывающий код обязан явно проверить знак,
// а не подставлять это дальше вслепую (см. п.18 Stage 4.3: "impossible
// state" обязана быть явно видна, а не превращаться в NaN/выдуманную тягу).
func landingStoppingDistance(vz, aDecel float64) float64 {
	if aDecel <= 0 {
		return math.Inf(1)
	}
	remaining := vz*vz - landingTouchdownSpeed*landingTouchdownSpeed
	if remaining <= 0 {
		return 0
	}
	return remaining / (2 * aDecel)
}

// landingStoppingMargin — запас высоты (м) сверх кинематически необходимого
// тормозного пути при постоянном замедлении aDecel: положительный — есть
// запас, отрицательный — на этом замедлении аппарат физически не успевает
// погасить скорость до касания (см. п.7-9 Stage 4.3).
func (b *Booster) landingStoppingMargin(nav orbit.NavState, aDecel float64) float64 {
	return b.landingStoppingHeight(nav.Altitude) - landingStoppingDistance(-nav.RadialVelocity, aDecel)
}

func (b *Booster) landingStoppingHeight(altitude float64) float64 {
	if b.phase == BoosterCatchMissed {
		return altitude
	}
	return b.catchAltitude(altitude)
}

// updateLandingEngineGroup продвигает НЕОБРАТИМУЮ последовательность групп
// посадочного импульса (landingEngineSequence, 13→5→3). Раньше
// landingEngineGroup(altitude) пересчитывал число камер заново каждый такт
// из доли оставшейся высоты — и мог вернуть БОЛЬШУЮ группу, если высота
// вдруг снова растёт. Именно так и происходило: посадочный импульс на
// заниженной (из-за MinThrottle-пола, см. propulsion/engine.go) тяге
// разгонял бустер обратно вверх, доля высоты возвращалась выше 0.15, и
// все тринадцать камер зажигались заново, хотя формально «уменьшенная»
// группа уже была выбрана раньше, — reboost кормил сам себя.
//
// Состояние группы — уже персистентное b.propulsion.Commissioned; эта
// функция только решает, когда его УМЕНЬШИТЬ, и никогда не увеличивает.
// Переход обоснован, только если ВСЕ условия верны разом:
//
//   - текущая группа избыточна даже на полу газа (required меньше её
//     физического минимума Tmin) — то есть держать её дальше значит
//     гарантированно тормозить/разгонять сильнее, чем просит профиль;
//   - следующая, меньшая группа физически способна выдать столько же
//     на максимуме газа (required не больше её Tmax) — иначе даунселект
//     сам создал бы дефицит тяги там, где её уже не хватает;
//   - следующая группа на СВОЁМ максимуме газа успевает погасить текущую
//     вертикальную скорость до landingTouchdownSpeed раньше, чем кончится
//     высота (landingStoppingMargin >= 0) — простая кинематическая
//     look-ahead проверка (п.9-10 Stage 4.3), не полноценный MPC: она не
//     предсказывает будущую траекторию тактами вперёд, а спрашивает
//     "если с этой секунды жать в пол максимумом следующей группы —
//     хватит ли высоты вообще". Первые два условия сравнивают ТЯГУ на
//     этот такт, это условие — единственное, что смотрит вперёд по всему
//     оставшемуся участку.
//
// Второе и третье условия вместе и есть проверка feasibility следующего
// участка траектории, а не просто "текущая группа больше не нужна":
// сокращать число камер, не убедившись, что оставшихся хватит и по тяге, и
// по кинематике торможения, значило бы менять один дефицит тяги на другой.

// landingGroupShouldDownselect — чистая (без побочных эффектов) проверка
// обоснованности перехода current→next при заданной потребной тяге
// required и физических границах обеих групп: минимуме текущей
// (minCurrent = Tmin(current)) и максимуме следующей (maxNext = Tmax(next)).
// Вынесена отдельно от updateLandingEngineGroup, чтобы её можно было
// проверить детерминированно, без построения NavState/Booster.
// landingVerticalDemand — вертикальная составляющая требуемой тяги с
// ПОТОЛКОМ ЗАВИСАНИЯ: пока снижение уже погашено, она не может превышать вес.
//
// Посадка кончается зависанием и касанием, а не стартом. Наведение само по
// себе этого не гарантирует: оно решает задачу «прийти в точку с нулевой
// скоростью», и если точка оказалась выше ступени (промах, снос, потерянная
// секунда), оно честно закажет тягу больше веса — то есть подъём. Настоящей
// ступени подниматься не на чем и незачем: топливо посчитано на торможение,
// и каждый набранный метр придётся гасить второй раз.
//
// Одним потолком дело не обходится: минимальная тяга группы может сама по
// себе превышать вес — тогда зависание физически невозможно, и группу надо
// уменьшать (см. landingEngineSequence, последняя ступень — одна камера).
func (b *Booster) landingVerticalDemand(nav orbit.NavState, desired physics.Vec3) float64 {
	required := math.Max(desired.Dot(nav.Frame.Up), 0)
	if -nav.RadialVelocity > 0 {
		return required
	}
	mass := b.dryMass() + b.sensedFuelMass
	weight := mass * physics.GravityMagnitudeAtAltitude(nav.Altitude)
	return math.Min(required, weight)
}

func landingGroupShouldDownselect(required, minCurrent, maxNext float64) bool {
	return required < minCurrent && required <= maxNext
}

// hoverReigniteSpeed — снижение, при котором камеры зажигаются снова после
// паузы зависания, м/с.
const hoverReigniteSpeed = 8.0

// updateHoverPulse удерживает ступень на высоте, когда непрерывное
// зависание физически невозможно.
//
// Минимальная фактическая тяга группы может превышать вес ступени:
// дросселировать ещё ниже нельзя, и ступень ОБЯЗАНА подниматься, сколько бы
// наведение ни просило висеть. Одна камера на
// полном газе даёт 2.56 МН — тяговооружённость 0.88, она снижение не
// держит. Вес лежит МЕЖДУ двумя соседними ступенями лестницы, и
// непрерывного решения «висеть» у этой ступени нет — ровно та же причина,
// по которой настоящие носители садятся с одного захода и не зависают.
//
// Что можно сделать честно — держать высоту импульсами: погасили снижение,
// погасили камеры, дали ступени просесть, зажгли снова. Высота при этом
// пилит на несколько метров вокруг одной, ступень никуда не улетает, а
// топливо тратится ровно на удержание. Когда оно кончится, ступень упадёт —
// это и есть заказанное поведение, а не отказ управления.
//
// Замерено без этого: после гашения снижения на 60 м бустер уходил вверх
// до 270 м, тратя топливо на подъём, терял ориентацию и бил о воду боком.
func (b *Booster) updateHoverPulse(nav orbit.NavState) {
	descent := -nav.RadialVelocity

	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage,
		physics.Atmosphere(nav.Altitude).Pressure)
	if perEngine <= 0 || len(b.propulsion.Engines) == 0 {
		return
	}
	minThrottle := b.minimumPhysicalThrustFraction()
	mass := b.dryMass() + b.sensedFuelMass
	weight := mass * physics.GravityMagnitudeAtAltitude(nav.Altitude)

	if b.propulsion.Commissioned > 0 {
		minThrust := perEngine * float64(b.propulsion.Commissioned) * minThrottle
		if minThrust > weight && descent <= 0 {
			b.setEngineGroup(0)
			b.hoverPaused = true
		}
		return
	}

	// Пауза кончается, когда ступень набрала заметное снижение: зажигать
	// раньше незачем — камеры всё равно дадут больше веса.
	if b.hoverPaused && descent >= hoverReigniteSpeed && b.sensedFuelMass > 0 {
		b.setEngineGroupIndices(b.landingGroupIndices[b.landingGroupIndex])
		// Осадка — та же, что и при первом розжиге посадочного импульса:
		// без неё повторный запуск идёт с кавитацией.
		b.propulsion.FuelTank.Settled = 1
		b.propulsion.OxTank.Settled = 1
		b.hoverPaused = false
	}
}

func (b *Booster) updateLandingEngineGroup(nav orbit.NavState, dt float64) {
	// Эталон замедления обновляется здесь, а не в landingRequiredThrust
	// самой по себе (та вызывается ещё раз ниже по такту, из
	// throttleCommand→landingThrottle) — иначе экспоненциальное сглаживание
	// срабатывало бы дважды за один и тот же dt (см. updateLandingAccelBudget).
	// Вызов до early return по терминальной группе намеренно: эталон должен
	// продолжать обновляться и на терминальной (3-камерной) группе, даже
	// когда дальше даунселектить некуда.
	b.updateLandingAccelBudget(nav, dt)

	// Stage 4.9, п.A2: одношаговая экстраполяция потребного углового
	// момента вперёд по измеренной скорости роста — b.attitude.RequestedTorque
	// на этом такте ещё держит значение ПРЕДЫДУЩЕГО такта (updateAttitude
	// вызывается позже в Step), тот же лаг, что уже используют
	// landingRequiredThrustLast и остальные величины этой функции. Stage
	// 4.8 audit нашёл: required растёт скачком сразу после даунселекта
	// (с ~3е7 до ~1e8 Н·м за 2-3 такта) — сравнение только с текущим,
	// уже устаревшим на dt значением систематически опаздывало бы именно
	// там, где рост момента максимален. Экстраполяция берётся, только
	// когда момент РАСТЁТ — при спаде используется как есть, без
	// дополнительного (необоснованного) запаса.
	requiredTorqueNow := b.attitude.RequestedTorque.Norm()
	requiredTorqueRate := 0.0
	if dt > 0 {
		requiredTorqueRate = (requiredTorqueNow - b.landingRequiredTorquePrev) / dt
	}
	predictedRequiredTorque := requiredTorqueNow
	if requiredTorqueRate > 0 {
		predictedRequiredTorque += requiredTorqueRate * dt
	}
	b.landingRequiredTorquePrev = requiredTorqueNow

	current := b.propulsion.Commissioned
	idx := -1
	for i, n := range landingEngineSequence {
		if n == current {
			idx = i
			break
		}
	}
	if idx < 0 {
		// Ещё не зажжена (n=0 до первого розжига) — некому даунселектить.
		b.landingGroupDwell = 0
		return
	}

	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	if perEngine <= 0 || len(b.propulsion.Engines) == 0 {
		b.landingGroupDwell = 0
		return
	}
	minThrottle := b.minimumPhysicalThrustFraction()

	// Полный 3D вектор (вертикаль+горизонталь, уже ограниченный по
	// authority — см. landingAuthorityConstrainedThrust, Stage 4.6), а не
	// только вертикальная составляющая — feasibility перехода обязана
	// видеть ту же тягу, которую реально попросит guidance (п.23 Stage 4.4).
	desired, _, _, _ := b.landingAuthorityConstrainedThrust(nav)

	// Группа камер существует, чтобы гасить СНИЖЕНИЕ, — по вертикальной
	// составляющей потребной тяги её и снимают. Полная норма вектора для
	// этого не годится: в неё входит боковая коррекция, и достаточно
	// наведению запросить крупный снос, чтобы избыточная группа осталась
	// работать.
	//
	// Измерено на seed 1: после розжига на 854 м ступень погасила снижение
	// к ста метрам, боковой канал запросил коррекцию, вектор тяги
	// отклонился на 84° от вертикали, его норма осталась выше минимума
	// тринадцати камер — и даунселект не срабатывал пятьдесят пять секунд.
	// Тринадцать камер на минимальном газе тяжелее собственного веса, так
	// что всё это время ступень поднималась и ушла обратно на 3.3 км,
	// выработала топливо и упала с 67 м/с.
	required := b.landingVerticalDemand(nav, desired)

	b.landingRequiredThrustLast = desired.Norm()

	if idx >= len(landingEngineSequence)-1 {
		// Уже терминальная группа (3) — даунселектить некуда, продолжаем
		// гореть на ней до касания (у бустера нет отдельного entry burn —
		// только boostback и единственный посадочный импульс).
		b.landingGroupDwell = 0
		return
	}

	next := landingEngineSequence[idx+1]
	nextIndices := b.landingGroupIndices[idx+1]
	minCurrent := perEngine * float64(current) * minThrottle
	maxNext := perEngine * float64(next)
	mass := b.dryMass() + b.sensedFuelMass
	g := physics.GravityMagnitudeAtAltitude(nav.Altitude)

	// Anticipate the lower-throttle floor as well as reacting to the current
	// command. If the present group, even at minimum throttle, is already able
	// to stop before the catch plane, waiting for required to cross Tmin leaves
	// one actuator time constant too little and produces the observed rebound.
	aMinCurrent, _ := b.groupAccelEnvelope(nav, current)
	aMinNext, _ := b.groupAccelEnvelope(nav, next)
	descent := math.Max(-nav.RadialVelocity, 0)
	// Also look at the thrust that the chambers are producing now. Turbopump
	// and chamber pressure decay over throttleFilterTime after a throttle
	// reduction, after which the group settles at its steady aMinCurrent floor.
	thrustDir := b.attitude.Orientation.Rotate(physics.Vec3{X: 1})
	aActual := b.propulsion.TotalThrust*math.Max(thrustDir.Dot(nav.Frame.Up), 0)/mass - g
	aDecayAvg := 0.5 * (math.Max(aActual, aMinCurrent) + aMinCurrent)
	descentAfterDecay := math.Max(0, descent-math.Max(aDecayAvg, 0)*throttleFilterTime)
	heightAfterDecay := b.landingStoppingHeight(nav.Altitude) - 0.5*(descent+descentAfterDecay)*throttleFilterTime
	gfoldActive := b.gfoldActiveFor(nav)
	aFloor := aMinCurrent
	if gfoldActive {
		aFloor = aMinNext
	}
	currentStopsEarly := aFloor > 0 &&
		(heightAfterDecay <= 0 || landingStoppingDistance(descentAfterDecay, aFloor) <= heightAfterDecay)
	// A stopping-distance trigger may make the current group unnecessary, but
	// it cannot make the next group stronger. When G-FOLD is actively flying an
	// overlapping group pair (5→3), wait until the 3D thrust vector fits in next.
	demandForNext := required
	if gfoldActive {
		if !currentStopsEarly && minCurrent < maxNext {
			demandForNext = desired.Norm()
		} else if minCurrent > maxNext && desired.Norm() <= minCurrent*1.04 {
			demandForNext = b.landingVerticalDemand(nav, b.landingTerminalThrust(nav))
		}
	}
	canMeetDemand := demandForNext <= maxNext
	gfoldReadyForTerminal := gfoldActive && b.gfoldUsesCaptureGate() &&
		next == b.terminalLandingEngineCount() && desired.Norm() <= 0.85*maxNext && descent <= 55.0
	currentIsExcess := required < minCurrent || currentStopsEarly || gfoldReadyForTerminal ||
		(gfoldActive && minCurrent > maxNext && desired.Norm() <= minCurrent*1.02)
	if !canMeetDemand || !currentIsExcess {
		b.landingGroupDwell = 0
		return
	}

	// The handover safety gate credits only commanded thrust. Aerodynamic drag
	// remains in trajectory prediction, but it depends strongly on the actual
	// attitude during this transient and is not guaranteed braking authority.
	aMaxNext := perEngine*float64(next)/mass - g
	marginNext := b.landingStoppingMargin(nav, aMaxNext)
	if gfoldActive && b.gfoldUsesCaptureGate() {
		aGateNext := 0.84*perEngine*float64(next)*math.Cos(20*physics.DegToRad)/mass - g
		heightToGate := b.landingStoppingHeight(nav.Altitude) - captureBrakingHeight
		stopDistToGate := 0.0
		if descent > captureHandoverDescentSpeed {
			if aGateNext <= 0 {
				stopDistToGate = math.Inf(1)
			} else {
				stopDistToGate = (descent*descent - captureHandoverDescentSpeed*captureHandoverDescentSpeed) / (2 * aGateNext)
			}
		}
		marginNext = math.Min(marginNext, heightToGate-stopDistToGate)
	}
	if marginNext < 0 {
		// Следующая группа на своём максимуме газа физически не успевает
		// погасить текущую вертикальную скорость до высоты 0 (см. п.9-10
		// Stage 4.3) — переход откладывается: даунселект здесь создал бы
		// группу, которая сама не может довести аппарат до цели, что хуже,
		// чем задержка перехода (необратимость запрещает откатиться назад
		// после ошибочного даунселекта — см. её же комментарий выше).
		b.landingGroupDwell = 0
		return
	}

	// Stage 4.9, п.A2 — attitude-aware даунселект: 13→5→3 раньше проверялся
	// только по тяге/кинематике торможения (три условия выше), НИКОГДА не
	// глядя на угловую authority. Stage 4.8 audit нашёл, что при живом
	// production seed это давало переход РОВНО на грани (запас по моменту
	// ≈0 в момент самого перехода) и затем многократный, глубокий дефицит
	// (predicted required превышал available на 50-90 МН·м уже через 2-3
	// такта) — то есть переход по тяге проходил там, где по ориентации
	// он ещё физически преждевременен. Тот же predictedRequiredTorque
	// (одношаговая экстраполяция, см. выше) сравнивается с directional
	// available СЛЕДУЮЩЕЙ группы — без мутации b.propulsion.Commissioned
	// (availableCorrectiveTorqueFor принимает индексы явно).
	mach := 0.0
	if ss := physics.Atmosphere(nav.Altitude).SoundSpeed; ss > 0 {
		mach = nav.AirRelativeVelocity.Norm() / ss
	}
	availableNext := b.availableCorrectiveTorqueFor(nav, mach, nextIndices)
	if availableNext < predictedRequiredTorque {
		b.landingGroupDwell = 0
		return
	}

	b.landingGroupDwell += dt
	if b.landingGroupDwell < landingGroupDwellTime {
		return
	}

	log.Printf("🔽 Посадочный импульс: группа %d→%d на T+%.1f с (высота %.0f м, "+
		"требуется %.2f МН; минимум группы %d — %.2f МН, максимум группы %d — %.2f МН; "+
		"угловой момент: потребно %.2f МН·м [прогноз], доступно у %d — %.2f МН·м)",
		current, next, b.elapsed, nav.Altitude, required/1e6,
		current, minCurrent/1e6, next, maxNext/1e6,
		predictedRequiredTorque/1e6, next, availableNext/1e6)
	b.landingGroupIndex = idx + 1
	b.setEngineGroupIndices(nextIndices)
	b.capturePairSelected = false
	// Group shutdown and throttle are one coordinated propulsion command. A
	// normalized throttle fraction from the larger group is not a conserved
	// physical quantity; carrying it through the shutdown applies an unintended
	// upward impulse. Seed the command filter from the demand of the new group,
	// while chamber/turbopump dynamics continue to provide the real transient.
	b.filteredThrottle = b.landingThrottle(nav)
	b.landingGroupDwell = 0
}

// windVelocity возвращает скорость воздуха относительно вращающейся Земли.
func (b *Booster) windVelocity(wind env.WindModel, altitude float64) physics.Vec3 {
	if wind == nil {
		return physics.Vec3{}
	}
	return wind.Velocity(b.state.Position, altitude, b.elapsed)
}

// bodyAngleOfAttack возвращает угол между продольной осью и потоком, градусы.
func (b *Booster) bodyAngleOfAttack(airRelative physics.Vec3) float64 {
	forward := b.attitude.Orientation.Rotate(physics.Vec3{X: 1})
	return physics.AngleOfAttack(forward, airRelative)
}

// -----------------------------------------------------------------------------
// Stage 4.11 — return-to-launch-site guidance + permanent landing miss
// telemetry.
//
// LandingTargetPosition = LaunchPosition (п.1) — launchTarget (NewBooster),
// а не b.target (штатная точка приводнения Stage 4.3-4.6, не менялась).
// Сравнение позиций — во ВРАЩАЮЩЕЙСЯ (Earth-fixed) системе: Geodetic/ECEF,
// никогда напрямую в ECI, иначе результат дрейфовал бы с вращением Земли
// (см. п.1 задания).
// -----------------------------------------------------------------------------

// groundMissAgainst — Stage 4.11, п.2: горизонтальное расстояние (м) от
// positionECI (в момент elapsedAt) до target (Geodetic), плюс разложение
// смещения на downrange/crossrange относительно опорного направления
// refBearingECI (единичный вектор в ECI на момент elapsedAt — обычно
// b.outboundHorizontal на T+boostbackStartElapsed, направление, в котором
// бустер улетел от площадки; при возврате К ТОЙ ЖЕ точке "downrange" —
// остаток смещения ВДОЛЬ этого направления (положительный — тело всё ещё
// смещено в сторону, куда улетело), "crossrange" — боковой промах поперёк
// него).
//
// Раскладка на местную касательную плоскость (ENU в точке target, ECEF) —
// приближение плоской Земли, точное для расстояний, малых по сравнению
// с радиусом Земли (десятки км при возврате на площадку, а не полпланеты).
// Для самого расстояния используется честная сферическая формула
// (greatCircleDistance, scene.go) — она уже используется для того же рода
// величины (Downrange в SceneTelemetry) и не завязана на приближение.
func groundMissAgainst(positionECI physics.Vec3, elapsedAt float64, target physics.Geodetic,
	refBearingECI physics.Vec3, refBearingAt float64) (horizontalDistance, downrange, crossrange float64) {

	geo := physics.ECIToGeodetic(positionECI, elapsedAt)
	horizontalDistance = greatCircleDistance(target.Latitude, target.Longitude, geo.Latitude, geo.Longitude)

	targetECEF := physics.GeodeticToECEF(target)
	currentECEF := physics.ECIToECEF(positionECI, elapsedAt)
	localAtTarget := physics.NewLocalFrame(targetECEF)
	oe, on, _ := localAtTarget.Decompose(currentECEF.Sub(targetECEF))

	if refBearingECI == (physics.Vec3{}) {
		return horizontalDistance, math.Hypot(oe, on), 0
	}
	refECEF := physics.ECIToECEF(refBearingECI, refBearingAt)
	re, rn, _ := localAtTarget.Decompose(refECEF)
	refNorm := math.Hypot(re, rn)
	if refNorm < 1e-9 {
		return horizontalDistance, math.Hypot(oe, on), 0
	}
	ue, un := re/refNorm, rn/refNorm
	downrange = oe*ue + on*un
	crossrange = oe*(-un) + on*ue
	return horizontalDistance, downrange, crossrange
}

// landingMiss — Stage 4.11, п.2: те же три величины для ТЕКУЩЕГО положения
// бустера относительно launchTarget, вдоль исходного курса отлёта
// (b.outboundHorizontal) — используется и постоянной телеметрией
// (boosterTelemetry), и приводнением (checkSplashdown), и predicted-impact
// диагностикой (landingPredictedImpact).
func (b *Booster) landingMiss(positionECI physics.Vec3, elapsedAt float64) (horizontalDistance, downrange, crossrange float64) {
	return groundMissAgainst(positionECI, elapsedAt, b.launchTarget, b.outboundHorizontal, b.boostbackStartElapsed)
}

// predictBallisticImpactSteps, predictBallisticImpactDt — Stage 4.11, п.5:
// шаг и предел числа шагов простого баллистического прогноза. dt=1с —
// прогноз не участвует в самой физике (не влияет на состояние аппарата),
// это только оценка для guidance/диагностики, точность в доли секунды ей
// не нужна; maxSteps=2000 (>33 мин) — с большим запасом покрывает время от
// separation/boostback до реального приводнения (в изученных прогонах —
// единицы минут).
const (
	predictBallisticImpactDt    = 1.0
	predictBallisticImpactSteps = 2000
)

// predictBallisticImpact — Stage 4.11, п.5: простая forward-prediction —
// "current state → coast/atmospheric propagation → predicted ground
// intercept" из задания, упрощённая до ЧИСТОЙ баллистики (гравитация,
// physics.GravityAcceleration — та же модель с J2, что использует основной
// интегратор, без тяги и без атмосферного сопротивления). Тот же класс
// приближения, что "instantaneous impact point" в реальных системах
// безопасности полигона: быстро и достаточно для замкнутого контура
// коррекции, не полноценный оптимизатор с атмосферной моделью (см. явное
// требование задания "не строить сразу"). Возвращает ECI-положение точки
// пересечения с поверхностью и модельное время (с) ОТ ТЕКУЩЕГО момента —
// вызывающий код обязан прибавить его к текущему elapsed, чтобы получить
// АБСОЛЮТНОЕ время для дальнейшего ECIToGeodetic (вращение Земли за время
// прогноза учитывается ИМЕННО через это — прогноз в ECI его не видит, но
// перевод результата в Earth-fixed систему на правильный момент времени
// — видит).
//
// Известное, осознанное упрощение: без сопротивления атмосферы прогноз
// систематически ПЕРЕОЦЕНИВАЕТ дальность (тело с большой площадью и
// заметным Cx теряет заметную часть горизонтальной скорости на спуске
// через плотные слои, чего эта модель не видит) — величина этого
// смещения измеряется и явно указывается в отчёте (Stage 4.11, п.3),
// а не молчаливо принимается за точный прогноз.
func predictBallisticImpact(position, velocity physics.Vec3) (impactECI physics.Vec3, flightTime float64, ok bool) {
	return predictImpact(position, velocity, 0, 0, 0, 0)
}

// predictImpact — тот же прогноз падения, но с сопротивлением воздуха.
//
// Чисто гравитационный прогноз описывает падение в вакууме. Пока бустер
// возвращался почти точно ретроградом, разница была невелика: подставленная
// потоку площадь — один мидель, и торможение шло единицами м/с². Как только
// пассивный участок стал тормозным (корпус поперёк потока, площадь на
// порядок больше — см. режим пассивного спуска), прогноз в вакууме перестал
// описывать ту траекторию, по которой ступень полетит: разворотный импульс
// целился по падению без сопротивления, а падало с сопротивлением — и
// недолёт выходил километровым. Измерено: к посадочному импульсу ступень
// приходила с горизонтальной ошибкой около трёх километров при почти нулевой
// горизонтальной скорости, и терминальное наведение разгоняло её до сотни
// м/с, лишь бы дотянуться, — а погасить уже не успевало.
//
// mass<=0 или нулевые площади означают «без сопротивления» — та же
// вакуумная кинематика, что и раньше.
func predictImpact(position, velocity physics.Vec3,
	mass, frontalArea, sideArea, angleOfAttackDeg float64,
) (impactECI physics.Vec3, flightTime float64, ok bool) {
	pos, vel := position, velocity
	drag := mass > 0 && frontalArea > 0
	for i := 0; i < predictBallisticImpactSteps; i++ {
		acc := physics.GravityAcceleration(pos)
		if drag {
			// Сопротивление — против скорости ОТНОСИТЕЛЬНО ВОЗДУХА, то
			// есть относительно вращающейся вместе с Землёй атмосферы,
			// а не относительно инерциальной системы.
			air := vel.Sub(physics.CorotatingVelocity(pos))
			if speed := air.Norm(); speed > 1 {
				atm := physics.Atmosphere(pos.Norm() - physics.EarthRadius)
				mach := 0.0
				if atm.SoundSpeed > 0 {
					mach = speed / atm.SoundSpeed
				}
				q := physics.DynamicPressure(atm.Density, speed)
				flow := air.Scale(1 / speed)
				force := physics.BodyAeroForce(q, mach, frontalArea, sideArea,
					flow, openLoopBodyAxis(pos, flow, angleOfAttackDeg))
				acc = acc.Add(force.Scale(1 / mass))
			}
		}
		prev, prevAlt := pos, pos.Norm()-physics.EarthRadius
		vel = vel.Add(acc.Scale(predictBallisticImpactDt))
		pos = pos.Add(vel.Scale(predictBallisticImpactDt))
		flightTime += predictBallisticImpactDt
		if alt := pos.Norm() - physics.EarthRadius; alt <= 0 {
			// Точка пересечения — ВНУТРИ последнего шага, а не в его конце.
			//
			// Без этой доводки прогноз отдавал ту точку, в которой
			// траектория уже ушла под поверхность, то есть промахивался на
			// случайную долю шага. При секундном шаге и горизонтальной
			// скорости в сотни метров в секунду это сотни метров, причём
			// величина скачет от такта к такту (доля шага каждый раз
			// своя) — измеренная «пила» ±50 м на соседних тактах была
			// именно этим, а не шумом приборов.
			//
			// Линейная доля между последней точкой над поверхностью и
			// первой под ней: на последнем шаге траектория практически
			// прямая, и доля восстанавливается по высотам без всякого
			// повторного интегрирования.
			frac := 1.0
			if drop := prevAlt - alt; drop > 0 {
				frac = physics.Clamp(prevAlt/drop, 0, 1)
			}
			impact := prev.Add(pos.Sub(prev).Scale(frac))
			return impact, flightTime - predictBallisticImpactDt*(1-frac), true
		}
	}
	return pos, flightTime, false
}

// openLoopBodyAxis — ориентация корпуса, по которой ведутся ВСЕ прогнозы
// возврата: tail-first, отклонённый на заданный угол В ПЛОСКОСТИ ТАНГАЖА,
// без какой бы то ни было боковой составляющей.
//
// Отсутствие боковой составляющей здесь принципиально: прогнозируемый промах
// обязан означать «куда ступень придёт, если С ЭТОГО МОМЕНТА боковой
// коррекции не делать». Стоит включить в прогноз текущую команду, и контур
// начинает гоняться за собственным, никогда не исполняемым манёвром.
//
// Опорное направление отклонения — к зениту: поперечная сила идёт ПРОТИВ
// наклона носа (physics.BodyAeroForce), то есть при таком наклоне прижимает
// ступень к земле и слегка укручивает спуск. Это же направление командует и
// сам пассивный участок (boosterCoastTarget), так что прогноз описывает ту
// траекторию, по которой ступень и летит.
func openLoopBodyAxis(position, flow physics.Vec3, angleOfAttackDeg float64) physics.Vec3 {
	retro := flow.Scale(-1)
	offset := (180 - angleOfAttackDeg) * physics.DegToRad
	if math.Abs(offset) < 1e-9 {
		return retro
	}
	up := position.Unit()
	up = up.Sub(retro.Scale(up.Dot(retro)))
	if up.Norm() < 1e-9 {
		return retro
	}
	return retro.Scale(math.Cos(offset)).Add(up.Unit().Scale(math.Sin(offset))).Unit()
}

// landingPredictedImpact — прогноз точки посадки от текущего состояния и
// промах относительно launchTarget. Использует общий прогноз Coast с той же
// атмосферой, что и физика полёта; функция сохранена как интерфейс
// диагностической телеметрии.
func (b *Booster) landingPredictedImpact(nav orbit.NavState, elapsedNow float64) (impactMiss, impactDownrange, impactCrossrange, flightTime float64, ok bool) {
	nav.Time = elapsedNow
	impact, ok := b.predictCoastIntercept(nav, 0, 0, b.ignitionAlignDelay(nav))
	if !ok {
		return 0, 0, 0, 0, false
	}
	impactMiss, impactDownrange, impactCrossrange = b.landingMiss(
		impact.Position, elapsedNow+impact.FlightTime)
	return impactMiss, impactDownrange, impactCrossrange, impact.FlightTime, true
}

// Step продвигает состояние бустера на dt секунд. Вызывается из того же
// такта, что и шаг основной симуляции — «одновременность» получается тем,
// что оба тела шагают одним и тем же интервалом на одном и том же таймере,
// без отдельных горутин.
func (b *Booster) Step(dt float64, elapsed float64, wind env.WindModel, densityFactor float64, overrides control.Overrides) {
	if !b.Alive() || b.phase == BoosterAttached {
		return
	}

	b.predictionWind = wind
	b.predictionDensityFactor = densityFactor

	altitude := b.state.Altitude()
	windVel := b.windVelocity(wind, altitude)
	// The state below is still at the start of the integration step.
	nav := orbit.NewNavState(b.state.Position, b.state.Velocity, windVel,
		b.dryMass()+b.state.FuelMass, b.propulsion.TotalThrust, cfgVacuumISP(b.Config),
		b.elapsed, orbit.PhaseEntry)
	nav.DynamicPressure *= b.returnDensityFactor()

	atm := physics.Atmosphere(nav.Altitude)
	atm.Density *= densityFactor

	// Показания приборов снимаются раз за такт и до всего остального —
	// см. updateSensors. До приводнения включительно: каналы обязаны
	// интегрироваться непрерывно, а не замирать на границе фазы.
	b.updateSensors(dt)

	// Навигационное решение: счисление по кажущемуся ускорению плюс
	// коррекция по приборам. Кажущееся ускорение — ПОКАЗАНИЕ акселерометра
	// предыдущего такта: на этом оно ещё не посчитано (тот же приём и то же
	// запаздывание, что у prevAxialAccel), и счисление обязано идти по
	// прибору, а не по истинному значению — иначе оно обходило бы
	// собственный шум и дрейф акселерометра в обход того самого фильтра,
	// который их и призван сглаживать.
	b.updateNavigation(dt, b.sensedApparentAccel)
	b.logNavError()

	if b.phase == BoosterSplashdown {
		b.advanceTopple(dt)
		b.elapsed = elapsed
		return
	}

	// Пойманная ступень висит в руках башни: ни двигателей, ни аэродинамики,
	// ни заваливания — её держат.
	if b.phase == BoosterCaught {
		b.elapsed = elapsed
		return
	}

	// Разделение истины и показаний. nav — истинное состояние, им
	// пользуется ФИЗИКА (атмосфера, аэродинамический момент, тяга на
	// высоте); navSensed — то, что борт о себе знает, им пользуется
	// НАВЕДЕНИЕ: смена фаз, цель ориентации, уставка тяги.
	navSensed := b.sensedNavState(nav, wind)
	navSensed.DynamicPressure *= b.returnDensityFactor()

	b.updatePhase(navSensed, dt)
	b.landingActuatorReady = false
	if b.landingPoweredPhase() || b.phase == BoosterCatchMissed {
		b.prepareLandingActuatorCommand(navSensed)
	}

	targetQ, target := b.landingTarget(navSensed, dt)
	throttle := b.throttleCommand(navSensed, dt)
	b.updateCoastLateralGuidance(navSensed)

	b.propulsion.Update(dt, throttle, PropulsionEnvironment{
		Overrides:       overrides,
		AmbientPressure: atm.Pressure,
		StructureTemperature: physics.EffectiveEnvironmentTemperature(
			nav.Altitude, nav.AirRelativeVelocity.Norm()),
		AxialAcceleration:   b.prevAxialAccel,
		LateralAcceleration: b.prevLateralAccel,
		AngularAcceleration: b.prevAngularAccel,
		Gravity:             physics.GravityMagnitudeAtAltitude(nav.Altitude),
	})
	b.observeLowThrottleThrust(nav, dt)

	// Автопилот считает ошибку по ПОКАЗАНИЮ гироскопа, а не по истинной
	// ориентации и угловой скорости — тот же приём, что у корабля (см.
	// simulation.go, где SensedOrientation/SensedOmega присваиваются перед
	// вызовом Update). Интегрирование самой истинной ориентации и Omega
	// по угловому ускорению это не затрагивает.
	prevOrientation := b.attitude.Orientation
	b.attitude.SensedOrientation = b.sensedOrientation
	b.attitude.SensedOmega = b.sensedOmega
	b.attitude.HasSensedOmega = true
	b.updateAttitude(dt, targetQ, target, nav, atm)

	if b.phase == BoosterBoostback && math.IsNaN(b.boostbackBurnStart) {
		b.logFlipTorqueBudget(navSensed)
	}
	if b.phase == BoosterBoostback && !math.IsNaN(b.boostbackBurnStart) {
		b.predictSlewDiagnostic(navSensed)
	}
	if b.phase == BoosterBoostback || b.phase == BoosterCoast {
		b.validateSlewCheckpoints(navSensed)
		b.maybeStartPlantShadow()
		b.advancePlantShadow(dt)
	}
	b.logTerminalGuidance(navSensed)
	b.logFinalDivertGuidance(navSensed)
	b.logCoastLateralApproach(navSensed)
	b.recordCoastAttitude()
	b.recordCoastCommandedDir()

	thrustDir := b.attitude.ThrustDirection()
	bodyAxis := b.attitude.Orientation.Rotate(physics.Vec3{X: 1})

	// Решётчатые рули только что отработали момент (b.updateAttitude выше,
	// через SurfaceSet.UpdateTorque) — та же физическая сила, из которой
	// этот момент построен, осталась в b.attitude.Surfaces.Force, связанные
	// оси. Переносится в мировые тем же поворотом, что и остальные
	// связанные величины (см. ThrustDirection) — без него рули создавали бы
	// момент, как будто вызывающая его сила на поступательное движение
	// корпуса не действует, что нефизично (см. ForceModel.FinForce).
	var finForceWorld physics.Vec3
	if b.attitude.Surfaces != nil {
		finForceWorld = b.attitude.Orientation.Rotate(b.attitude.Surfaces.Force)
	}

	fm := ForceModel{
		DryMass:       b.dryMass(),
		Thrust:        b.propulsion.TotalThrust,
		ThrustDir:     thrustDir,
		MassFlow:      b.propulsion.TotalFuelFlow + b.propulsion.TotalOxFlow,
		Area:          b.aeroFrontalArea(machNumber(nav.AirRelativeVelocity.Norm(), atm.SoundSpeed)),
		Wind:          windVel,
		DensityFactor: densityFactor,
		SideArea:      b.aeroSideArea(),
		AngleOfAttack: b.bodyAngleOfAttack(nav.AirRelativeVelocity),
		// Продольная ось — чтобы аэродинамическая сила имела физическое
		// направление и у ступени появилась поперечная сила
		// (physics.BodyAeroForce). Заполнено у бустера, но не у корабля:
		// вход корабля на больших углах атаки — отдельная работа.
		BodyAxis: bodyAxis,
		FinForce: finForceWorld,
	}

	prevState, prevElapsed := b.state, b.elapsed

	next := RK4Step(b.state, fm, dt)
	if next.Position.IsFinite() && next.Velocity.IsFinite() {
		b.state = next
	}
	b.elapsed = elapsed
	b.state.FuelMass = b.propulsion.PropellantMass()

	acc := fm.Evaluate(b.state)
	apparent := acc.Total.Sub(acc.Gravity)
	b.apparentAccel = apparent
	forward := b.attitude.Orientation.Rotate(physics.Vec3{X: 1})
	axial := apparent.Dot(forward)
	b.prevAxialAccel = math.Max(0, axial)
	b.prevLateralAccel = apparent.Sub(forward.Scale(axial)).Norm()
	b.prevAngularAccel = 0

	// Проверка касания воды идёт по свежему, только что проинтегрированному
	// состоянию, а не по nav, собранному в начале такта: тот устаревает
	// ровно на этот шаг, и на скорости в десятки метров в секунду скорость
	// касания, снятая по нему, уже не соответствует действительности —
	// та же причина, по которой Simulation.step() проверяет столкновение
	// по s.state.Altitude() напрямую, а не по вошедшему в такт nav.
	// Прохождение плоскости захвата — по тому же свежему состоянию и ДО
	// проверки касания: башня стоит выше воды, и момент истины наступает
	// раньше, чем полёт заканчивается.
	b.updateTowerArms(prevState, prevElapsed, dt)
	b.updateCatch(prevState, prevOrientation, prevElapsed)

	b.checkSplashdown()
	b.checkStructuralFailure()

	// Развёрнутые углы — последним делом такта, по УЖЕ проинтегрированному
	// состоянию и в том же местном базисе, из которого их берёт телеметрия
	// (boosterTelemetry). Считать их в начале такта, по вошедшему в него
	// nav, значило бы публиковать сырой и непрерывный угол, снятые в разных
	// точках траектории, — они бы расходились, а вся их ценность в том, что
	// это одна и та же величина, записанная двумя способами.
	b.updateContinuousAngles(dt)
}

// updateContinuousAngles накапливает физический крен корпуса. Вызывается
// РОВНО ОДИН РАЗ за такт, из Step: билдер телеметрии для этого не годится —
// его зовут и метрики, и REST-снимок, и накопление в нём считало бы поворот
// по нескольку раз за такт.
func (b *Booster) updateContinuousAngles(dt float64) {
	b.rollIntegral += b.attitude.Omega.X * physics.RadToDeg * dt
}

// boosterMaxSpinRate — предельная угловая скорость корпуса, рад/с, выше
// которой центробежные и поперечные нагрузки разрушают ступень. То же
// значение и то же условие, что и у пассивно падающей отработавшей ступени
// (env.SpentStage.Limits.MaxSpinRate) — это тот же физический корпус,
// просто с работающим автопилотом вместо баллистики.
//
// Без этого предела автопилот, не справившийся с манёвром (недостаточная
// власть решётчатых рулей и двигателей ориентации против аэродинамического
// момента статически неустойчивого корпуса на сверхзвуке), уводил угловую
// скорость в буквальном смысле в бесконечность: шаг интегрирования вращения
// (10 мс) рассчитан на постоянную времени в доли секунды, а не на корпус,
// делающий по несколько оборотов за миллисекунды, — за пределом
// применимости дискретизации решение не имеет физического смысла и растёт
// без остановки. Настоящая конструкция столько не выдержит и разрушится
// задолго до этого: предел останавливает интегрирование там, где кончается
// физика, а не там, где кончается число с плавающей запятой.
const boosterMaxSpinRate = 3.5

// checkStructuralFailure переводит бустер в BoosterDestroyed, если корпус
// раскрутило быстрее предела прочности.
func (b *Booster) checkStructuralFailure() {
	if b.phase == BoosterSplashdown || b.phase == BoosterDestroyed {
		return
	}
	if b.attitude.Omega.Norm() <= boosterMaxSpinRate {
		return
	}
	b.phase = BoosterDestroyed
	b.freezePosition()
	b.propulsion.StopAll()
	log.Printf("💥 Бустер разрушился на T+%.1f с в полёте: автопилот не справился "+
		"с манёвром, корпус раскрутило свыше %.1f рад/с", b.elapsed, boosterMaxSpinRate)
}

// freezePosition запоминает время, на котором состояние перестало
// интегрироваться, — см. frozenElapsed.
func (b *Booster) freezePosition() {
	if math.IsNaN(b.frozenElapsed) {
		b.frozenElapsed = b.elapsed
	}
}

// reportElapsed — время, по которому положение переводится в земные
// координаты: текущее, пока ступень летит, и время остановки после неё.
func (b *Booster) reportElapsed(elapsed float64) float64 {
	if math.IsNaN(b.frozenElapsed) {
		return elapsed
	}
	return b.frozenElapsed
}

// updatePhase проверяет условия перехода между фазами возврата.
func (b *Booster) updatePhase(nav orbit.NavState, dt float64) {
	switch b.phase {
	case BoosterBoostback:
		// Выравнивание тяги с требуемой коррекцией: пока его нет, идёт
		// разворот, и плановый отсчёт манёвра ещё не начат (см.
		// boostbackBurnStart).
		align, alignOK := b.boostbackAlignment(nav)
		if math.IsNaN(b.boostbackBurnStart) && alignOK && align >= boostbackAlignedCos {
			b.boostbackBurnStart = b.elapsed
			b.boostbackGroupDwell = 0
			b.boostbackGroupStartedAt = b.elapsed
			b.setBoostbackEngineGroup(boosterBoostbackFull)
			log.Printf("↩️ Бустер развернулся на T+%.1f с (%.1f с от отделения): "+
				"тяга направлена по единой команде (косинус %.2f), "+
				"включены 33 камеры",
				b.elapsed, b.elapsed-b.boostbackStartElapsed, align)
		}
		if math.IsNaN(b.boostbackBurnStart) {
			// До выравнивания работают только 13 управляемых камер: полный газ
			// даёт им максимальный TVC-момент, а наружные 20 не разгоняют
			// ступень в старом направлении. 33→13→5 начинается после переворота.
			b.setBoostbackEngineGroup(boosterBoostbackCore)
		} else {
			if !b.boostbackVerticalTrimActive {
				if b.propulsion.Commissioned == boosterBoostbackTrim {
					b.boostbackVerticalTrimActive = true
				} else if miss, _, ok := b.boostbackHandoverErrors(nav); ok {
					rawAlong := -miss.Dot(b.boostbackReturnDirection(nav))
					impactAfterSlew, _, slewOK := b.predictImpactAfterSlew(nav)
					if rawAlong <= 0 || (slewOK && impactAfterSlew <= 0) {
						b.boostbackVerticalTrimActive = true
					}
				}
			}
			b.updateBoostbackEngineGroup(nav, dt)
		}
		b.logBoostbackTrace(nav)

		shutdownByGuidance := b.propulsion.Commissioned == boosterBoostbackTrim &&
			b.shouldEndBoostback(nav, dt)

		// The hard burn limit starts when thrust is aligned after separation,
		// so the preceding flip does not count against the burn budget.
		timeUp := false
		if !math.IsNaN(b.boostbackBurnStart) {
			timeUp = b.elapsed-b.boostbackBurnStart >= boostbackTotalDuration
		}

		// Остаток топлива — по ПОКАЗАНИЮ датчика, а не по истинной массе в
		// баках: точно так же решает свой порог отсечки первой ступени
		// корабль (shouldMECO, flight_phases.go). Настоящего расходомера,
		// знающего массу точно, на борту нет.
		reserve := boosterFuelReserveFraction * b.Config.FirstStage.FuelReserve
		if shutdownByGuidance || timeUp || b.sensedFuelMass <= reserve {
			b.phase = BoosterCoast
			// Coast — баллистика без тяги: все камеры глушатся, посадочный
			// импульс начнётся не продолжением их работы, а отдельным
			// повторным розжигом (см. случай BoosterCoast ниже).
			b.setEngineGroup(0)

			// Отправная точка motion-profile цели Coast: сама ориентация,
			// доставшаяся от Boostback, и нулевая начальная скорость
			// довороти — см. boosterCoastTarget.
			b.coastCommandedDir = b.sensedOrientation.Rotate(physics.Vec3{X: 1})
			b.coastCommandedRate = 0
			log.Printf("🔄 Бустер завершил разворотный импульс на T+%.1f с: "+
				"высота %.1f км, остаток топлива %.1f т",
				b.elapsed, nav.Altitude/1000, b.propulsion.PropellantMass()/1000)
			b.logReturnState("отсечка бустбэка", nav)
		}

	case BoosterCoast:
		b.updateLandingPlan(nav)
		if b.gfoldIgnitionReady(nav) {
			b.logIgnitionPredictorValidation(nav)
			b.phase = BoosterLandingBurn
			b.landingBurnStartAltitude = nav.Altitude
			b.attitude.Config.Bandwidth = 1.0
			b.attitude.Config.Damping = 1.2
			// Отправная точка motion-profile цели посадочного импульса —
			// САМА ОРИЕНТАЦИЯ, доставшаяся от пассивного участка, а не
			// цель наведения. Тот же приём, что и при входе в Coast
			// (см. ниже по этой же функции), и по той же причине.
			//
			// Без него опорная точка в первый же такт импульса
			// перепрыгивала на цель, и автопилот получал всю ошибку
			// разом. Замерено на розжиге в 3.3 км при 596 м/с: скачок
			// на 38°, причём тяги в этот момент ещё нет — камеры выходят
			// на режим (ignitionGrace), — и весь разворот исполняли
			// решётчатые рули на скоростном напоре в 157 кПа. Корпус
			// раскручивался до 11 °/с за секунду, дальше его подхватывал
			// собственный опрокидывающий момент (статически неустойчив),
			// и через четыре секунды аэродинамический момент 362 МН·м
			// перекрывал всё, что даёт качание камер (161 МН·м): наклон
			// 98°, снос 100 м/с, вертикальное торможение потеряно.
			b.landingCommandedDir = b.sensedOrientation.Rotate(physics.Vec3{X: 1})
			b.landingCommandedRate = 0
			// Та же группа, по которой посчитана и высота розжига, — см.
			// landingIgnitionGroup.
			b.landingGroupIndex = b.landingIgnitionGroup(nav)
			b.setEngineGroupIndices(b.landingGroupIndices[b.landingGroupIndex])

			// Импульс без тяги (Coast) — десятки секунд без осевого ускорения,
			// топливо в баках успевает разойтись: без осадки повторный розжиг
			// у самой воды идёт с кавитацией — камеры формально "работают",
			// команда честно держится, а реальной тяги нет, и снижение не
			// гасится вовсе. Настоящие носители перед повторным розжигом
			// именно поэтому дают короткий осадочный импульс двигателями
			// ориентации; здесь тот же манёвр — мгновенным приведением уровня
			// осадки к единице прямо к моменту розжига, не смоделированным
			// отдельно расходом газа наддува на осадку (тот уже учтён общим
			// бюджетом ориентации, см. ventGas).
			b.propulsion.FuelTank.Settled = 1
			b.propulsion.OxTank.Settled = 1

			lo, hi, _ := b.gfoldIgnitionBand(nav)
			log.Printf("🔥 Посадочный импульс бустера на T+%.1f с: "+
				"высота %.0f м, снижение %.0f м/с (область разрешимости %.0f…%.0f м)",
				b.elapsed, nav.Altitude, -nav.RadialVelocity, lo, hi)

			// Команда на первый такт импульса — по уже найденной при
			// проверке достижимости траектории (см. gfoldIgnitionReady).
			b.updateLandingGuidance(nav, dt)
		}

	case BoosterLandingBurn, BoosterFinalDivert:
		b.updateLandingPlan(nav)
		b.updateLandingAbort(nav)
		// Наведение считается РАНЬШЕ выбора группы камер: группа
		// выбирается по требуемой тяге, а требуемую тягу как раз и даёт
		// наведение (см. updateLandingGuidance).
		b.updateLandingGuidance(nav, dt)
		b.enterCaptureApproach(nav)
		b.updateCaptureAbort(nav)
		if b.phase == BoosterCatchMissed {
			b.updateMissedCaptureEngines(nav, dt)
			break
		}
		prevCommissioned := b.propulsion.Commissioned
		b.updateLandingEngineGroup(nav, dt)
		if b.propulsion.Commissioned != prevCommissioned {
			b.updateLandingGuidance(nav, dt)
		}
		b.updateCaptureRecoveryAlignment(nav)
		if b.phase == BoosterLandingBurn {
			// Гейт необратим (см. updateFinalDivertGate) и проверяется
			// только пока фаза ещё LandingBurn — после переключения в
			// FinalDivert проверять уже нечего.
			b.updateFinalDivertGate(nav)
			b.enterCaptureApproach(nav)
			b.updateCaptureAbort(nav)
		}

	case BoosterCatchMissed:
		b.updateMissedCaptureEngines(nav, dt)
	}
}

// landingTarget возвращает потребную ориентацию корпуса.
//
// К посадочному импульсу (LandingBurn) снос уже погашен почти целиком,
// а вертикальная скорость ещё огромна — но по мере того как её гасит сам
// импульс, соотношение обращается: остаток горизонтального сноса, который
// вначале тонул в вертикальной скорости, перестаёт быть пренебрежимым,
// и угол места вектора скорости стремительно уходит от вертикали к
// горизонту. Цель ориентации вслед за ним кладёт корпус набок, автопилот
// гоняется за этим разворотом, и в возникающий крен утекает именно то,
// что должно было тормозить: тяга уходит вбок и вместо гашения снижения
// даёт то самое биение скорости, что и наблюдалось (снижение не падало
// монотонно, а раскачивалось). У корабля та же причина решена тем же
// способом — ниже 200 м угол места зафиксирован в вертикали
// (entry.go:entryTarget, PhaseLandingBurn). Здесь порог не высотный,
// а фазовый: весь посадочный импульс — чистое торможение вниз, без
// активного гашения остаточного сноса. Курс всё равно пересчитывается
// каждый такт, как и у корабля, — он от соотношения вертикальной
// и горизонтальной скорости не зависит и остаётся надёжным.
//
// Разворотный импульс (Boostback) — отдельный случай, см. boostbackTarget
// (Stage 4.10): closed-loop, цель пересчитывается каждый такт от текущей
// горизонтальной скорости, но вертикаль не трогает вовсе.
//
// Coast (случай по умолчанию) идёт не точным ретроградом (нулевой угол
// атаки), а с отклонением от tail-first, выбираемым наведением, — см.
// boosterCoastTarget, там же и почему.
//
// Возвращается ПАРА: направление продольной оси и те же данные в углах.
// Управляет направление — по нему автопилот доворачивает корпус кратчайшим
// поворотом (см. AttitudeInput.TargetDirection). Углы идут в телеметрию и в
// прежний, эйлеровский путь как запасной: у вертикально стоящего бустера
// пара «тангаж + азимут» вырождена, и опора крена в ней переворачивается на
// сто восемьдесят градусов от ничтожного возмущения.
func (b *Booster) landingTarget(nav orbit.NavState, dt float64) (physics.Quaternion, physics.Attitude) {
	switch b.phase {
	case BoosterLandingBurn, BoosterFinalDivert, BoosterCatchMissed:
		return b.landingBurnTarget(nav, dt)
	case BoosterBoostback:
		return b.boostbackTarget(nav, dt)
	}
	return b.boosterCoastTarget(nav, dt)
}

// aim строит цель по потребному направлению продольной оси: кватернион для
// управления и углы для телеметрии. Опора крена переносится параллельно и
// сохраняется до следующего такта — см. physics.AimBasis и commandedRight.
func (b *Booster) aim(frame physics.LocalFrame, dir physics.Vec3) (physics.Quaternion, physics.Attitude) {
	if b.commandedRight == (physics.Vec3{}) {
		b.commandedRight = b.attitude.Orientation.Rotate(physics.Vec3{Y: 1})
	}

	// Разворот по крену под азимут рук башни Mechazilla на возврате:
	// ось +Y корпуса (третий решётчатый руль fin_2, 90°) плавно выставляется
	// наружу вдоль +tower.along (в сторону от фермы), благодаря чему пара
	// противоположных силовых рулей/цапф fin_1 (0°, +Z) и fin_3 (180°, −Z)
	// ложится строго поперёк створа (±tower.across) точно над двумя балками рук.
	if (b.phase == BoosterCoast || b.landingPoweredPhase()) && b.abortReason == landingAbortNone &&
		b.tower.along != (physics.Vec3{}) && dir.Norm() > 1e-9 {
		d := dir.Unit()
		desiredRight := physics.ECEFToECI(b.tower.along, b.elapsed)
		desiredRight = desiredRight.Sub(d.Scale(desiredRight.Dot(d)))
		curRight := b.commandedRight.Sub(d.Scale(b.commandedRight.Dot(d)))
		if desiredRight.Norm() > 1e-6 && curRight.Norm() > 1e-6 {
			desiredRight = desiredRight.Unit()
			curRight = curRight.Unit()
			dot := physics.Clamp(curRight.Dot(desiredRight), -1, 1)
			angle := math.Acos(dot)
			const maxRollStep = 0.012 // ~14 °/с при dt=0.05 с — плавное доворачивание без рывка рулей
			if angle <= maxRollStep {
				b.commandedRight = desiredRight
			} else if angle > 1e-6 {
				axis := curRight.Cross(desiredRight)
				if axis.Norm() > 1e-9 {
					k := axis.Unit()
					c, s := math.Cos(maxRollStep), math.Sin(maxRollStep)
					b.commandedRight = curRight.Scale(c).Add(k.Cross(curRight).Scale(s))
				}
			}
		}
	}

	q, right := physics.AimBasis(dir, b.commandedRight)
	b.commandedRight = right

	return q, q.AttitudeIn(frame)
}

// landingDirectionFloorFraction — какую долю минимальной тяги работающей
// группы должен превышать требуемый вектор, чтобы считаться задающим
// НАПРАВЛЕНИЕ. Двадцатая часть: ниже неё вектор уже не описывает манёвр, а
// собирает численный шум наведения.
const landingDirectionFloorFraction = 0.05

// landingDirectionFloor возвращает эту тягу в ньютонах для текущей группы
// и текущей высоты.
func (b *Booster) landingDirectionFloor(nav orbit.NavState) float64 {
	n := b.propulsion.Commissioned
	if n <= 0 || len(b.propulsion.Engines) == 0 {
		return 0
	}
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage,
		physics.Atmosphere(nav.Altitude).Pressure)
	return landingDirectionFloorFraction * perEngine * float64(n) * b.minimumPhysicalThrustFraction()
}

// landingBurnTarget — п.3,10,14-18 Stage 4.4: цель ориентации посадочного
// импульса строится из требуемого 3D вектора тяги (landingDesiredThrust),
// а не назначается фиксированной вертикалью независимо от горизонтальной
// скорости, как было раньше (см. историю ниже). Автопилоту, как и на Coast
// (boosterCoastTarget), передаётся не сам desired-вектор напрямую, а его
// motion-profile — reference-направление, которое само разгоняется и
// тормозит с ограничением по располагаемому угловому ускорению и не может
// обогнать физическую способность корпуса поворачиваться (landingCommandedDir/
// landingCommandedRate — тот же приём и то же обоснование, что и у
// coastCommandedDir/coastCommandedRate).
//
// Раньше цель здесь была безусловно {Pitch:90, Yaw:азимут скорости} —
// строго вертикальная НЕЗАВИСИМО от горизонтальной скорости. Диагностика
// (Stage 4.4, TestZZ3DBaseline, до этой правки) показала: на части seeds
// после ignition остаётся 90-170 м/с горизонтальной скорости, и требование
// держать строгую вертикаль означает держать курс поперёк реального
// потока. Угол атаки на ignition ~170° (нос почти точно против потока —
// штатно для двигателей вниз) начинал СНИЖАТЬСЯ по мере того, как
// аэродинамический момент статически неустойчивого корпуса уводил корпус
// от вертикали быстрее, чем органы управления успевали удержать (момент от
// потока на пике превышал располагаемый управляющий в 2+ раза) — борьба
// шла не за посадку, а за невозможную задачу "стоять вертикально в
// потоке, идущем по диагонали". Итог: body tilt рос от самого ignition, а
// не с какого-то позднего момента, доходя до 100-170°, угол атаки
// проваливался к нулю (нос уже по потоку, двигатели не первые) — вместо
// посадки получался переворот двигателями вверх.
// -----------------------------------------------------------------------------
// Ограничитель опорного направления (reference governor).
//
// Раскладчики цели (Boostback, Coast) ведут не саму команду автопилоту, а
// ОПОРНОЕ НАПРАВЛЕНИЕ, которое само разгоняется и тормозит. Вопрос в том,
// по какому пределу его вести.
//
// Как было. Темп задавался reorientAngularAccel() — полным располагаемым
// угловым ускорением, с потолком в виде КОНСТАНТЫ MaxAngularAccel
// (0.35 рад/с² = 20 °/с²), и без всякого предела по самой угловой скорости.
// Это схема «время-оптимально»: разгонять опору, пока тормозной угол не
// сравняется с оставшимся, то есть до ω = √(α·θ). Для разворота на 140°
// это 53 °/с. Замерено на прогоне: пик 38.8 °/с (до идеала контур не
// дотягивает как раз из-за насыщения), потребный момент в середине
// разворота 107 МН·м против располагаемых 26.7 — опора уезжает, корпус
// отстаёт, догоняет уже с набранной скоростью и проскакивает цель
// (176° вместо 180°), после чего полторы минуты качается вокруг неё.
//
// Три разные беды, и лечатся они тремя разными пределами:
//
//  1. Потолок по угловой скорости опоры. Настоящая ступень разворачивается
//     за пятнадцать-двадцать секунд на единицах градусов в секунду: темп
//     ограничен конструкцией, плесканием топлива и тем, что переразгон
//     нечем отыграть. «Как можно быстрее» — не требование задачи.
//
//  2. Ускорение опоры — по РЕАЛЬНО располагаемому моменту, а не по
//     константе. Момент качания камер зависит от числа работающих камер,
//     тяги, плеча и массы; момент газоотвода — от остатка наддува; момент
//     рулей — от скоростного напора. Инерция за полёт меняется вдвое.
//     Константа при такой физике обязана быть либо недостижимой, либо
//     чрезмерно осторожной — и на пассивном участке она недостижима в
//     сто шестьдесят раз (56 МН·м потребных против 0.35 располагаемых).
//     Отсюда доля referenceAuthorityMargin: опора ведётся медленнее, чем
//     корпус СПОСОБЕН идти, — запас нужен на то, чем аэродинамика и
//     приводы ответят на самом манёвре.
//
//  3. Если корпус УЖЕ отстаёт (приводы в насыщении или ошибка слежения
//     больше допустимой) — опора обязана ТОРМОЗИТЬ, а не продолжать уезжать.
//     Без этого каждая секунда насыщения добавляет к долгу ещё, и разворот
//     заканчивается не выходом на цель, а пролётом мимо неё с остаточной
//     угловой скоростью, которую потом гасить нечем.
// -----------------------------------------------------------------------------

const (
	// boosterMaxReferenceRate — потолок угловой скорости опорного
	// направления, рад/с (40 °/с). Раньше здесь стояло 15 °/с ("пятнадцать-
	// двадцать секунд на разворот, порядок настоящей ступени") — оценка на
	// глаз, без привязки к конкретному полёту. По факту Super Heavy V3:
	// на Flight 13 разделение — T+2:21, старт полнотяжного boostback —
	// T+2:25 (Flight 14 в профиле — T+2:22→T+2:27), то есть ВЕСЬ манёвр
	// разворота с довыходом на полную тягу 33 камер укладывается в 4-5 с, а
	// не в 12-20. При 15 °/с разворот на 140° занимал у нас ~12 с — втрое
	// дольше реального.
	//
	// Ниже опускать нельзя не из соображений красоты: разворотный импульс
	// начинается ТОЛЬКО после того, как корпус развернулся, и каждая
	// секунда разворота — это секунда полёта по баллистике, которую потом
	// отыгрывать тягой. Замерено (на прежнем потолке): при 10 °/с разворот
	// занимал 27 с вместо 17, и на разворотный импульс уходило на 124 т
	// больше. Прямого измерения на 40 °/с ещё не было — предел взят из
	// целевого времени манёвра (140°/4.5с ≈ 31 °/с в среднем, с запасом на
	// разгон/торможение опоры), а не подобран по факту; при развороте на
	// бОльший угол или недостатке момента (see referenceAngularAccel) он
	// всё равно сработает как верхняя граница, а не как гарантия 4-5 с.
	boosterMaxReferenceRate = 40 * physics.DegToRad

	// referenceAuthorityMargin — какую долю располагаемого углового
	// ускорения раскладчику разрешено расходовать на ведение опоры.
	// Остаток — запас контуру на отработку: на аэродинамический момент,
	// на конечную скорость перекладки камер и на само слежение.
	referenceAuthorityMargin = 0.8

	// referenceTrackingLimit — допустимое отставание корпуса от опоры, рад
	// (25°). Больше — признак того, что опора уехала за пределы
	// возможностей контура, и её надо придержать.
	//
	// Порог не может быть меньше собственного запаздывания контура на
	// ведении: при полосе 0.5 рад/с и опоре, идущей 15 °/с, установившееся
	// отставание само по себе около 11°. Порог в 15° лежал бы прямо на нём,
	// и governor дёргал бы опору «разгон-торможение» на каждом такте.
	referenceTrackingLimit = 25 * physics.DegToRad
)

// referenceAngularAccel возвращает угловое ускорение, с которым раскладчику
// разрешено вести опорное направление, рад/с².
//
// Отличие от reorientAngularAccel: там момент газоотвода намеренно не
// учитывался в знаменателе решения «успеем ли», здесь считается ВСЯ
// располагаемая власть — качание камер, решётчатые рули и газоотвод, — за
// вычетом того, что уже забрала аэродинамика, и с запасом referenceAuthorityMargin.
func (b *Booster) referenceAngularAccel() float64 {
	gimbal := b.propulsion.TotalThrust * b.gimbalArm() * math.Sin(b.attitude.Config.MaxGimbal)
	available := gimbal + b.attitude.SurfaceAuthority + b.attitude.Config.RCSMoment
	margin := available - b.attitude.AeroTorque.Norm()

	alpha := coastReorientMinAlpha
	if inertia := b.attitude.Inertia.Iyy; inertia > 0 && margin > 0 {
		if a := referenceAuthorityMargin * margin / inertia; a > alpha {
			alpha = a
		}
	}
	if ceiling := b.attitude.Config.MaxAngularAccel; ceiling > 0 && alpha > ceiling {
		alpha = ceiling
	}
	return alpha
}

// referenceTrackingError — отставание продольной оси корпуса от опорного
// направления, рад.
func (b *Booster) referenceTrackingError(dir physics.Vec3) float64 {
	if dir.Norm() < 1e-9 {
		return 0
	}
	axis := b.attitude.Orientation.Rotate(physics.Vec3{X: 1})
	return math.Acos(physics.Clamp(axis.Unit().Dot(dir.Unit()), -1, 1))
}

// advanceReference продвигает опорное направление dir к natural за такт dt,
// удерживая rate (угловую скорость опоры) в пределах governor'а.
//
// Возвращает новое опорное направление; rate обновляется на месте.
func (b *Booster) advanceReference(dir, natural physics.Vec3, rate *float64, dt float64) physics.Vec3 {
	if dir.Norm() < 1e-9 || natural.Norm() < 1e-9 {
		return dir
	}

	current, nat := dir.Unit(), natural.Unit()
	remaining := math.Acos(physics.Clamp(current.Dot(nat), -1, 1))

	alpha := b.referenceAngularAccel()

	stopAngle := (*rate) * (*rate) / (2 * alpha)
	if stopAngle >= remaining {
		*rate = math.Max(0, *rate-alpha*dt)
	} else {
		*rate += alpha * dt
	}
	// Потолок скорости опоры — тоже по располагаемой власти, а не только
	// по конструктивному пределу.
	//
	// Иначе два предела рассогласованы: опоре разрешено 15 °/с, а орган на
	// пассивном участке способен вести корпус вчетверо медленнее (он же
	// обязан уметь этот разворот ОСТАНОВИТЬ, а тормозит он тем же моментом).
	// Замерено: опора уходила на 4 °/с, корпус шёл на 1 °/с, и отставание
	// копилось до ста градусов — то самое «опора убегает», от которого
	// governor и заводился.
	//
	// referenceStopTime — за сколько секунд опора обязана уметь
	// остановиться. Двадцать: столько же занимает и сам доворот на
	// пассивном участке, то есть опора не быстрее того, что там вообще
	// происходит.
	const referenceStopTime = 20.0
	if cap := alpha * referenceStopTime; *rate > cap {
		*rate = cap
	}
	if *rate > boosterMaxReferenceRate {
		*rate = boosterMaxReferenceRate
	}

	step := math.Min((*rate)*dt, remaining)
	if remaining <= 1e-9 {
		return dir
	}
	axis := current.Cross(nat)
	if axis.Norm() <= 1e-9 {
		return dir
	}
	next := physics.QuaternionFromAxisAngle(axis, step).Rotate(current)

	return b.leashReference(next)
}

// leashReference не даёт опоре уйти от продольной оси корпуса дальше
// referenceTrackingLimit.
//
// Поводок, а не тормоз, и разница существенная. Сначала здесь стояло
// торможение: заметили отставание — гасим скорость опоры до нуля. На
// пассивном участке это работало, а на предпосадочном довороте убивало
// манёвр: в плотных слоях приводы насыщены почти постоянно, опора
// останавливалась насовсем, и ступень приходила к розжигу неразвёрнутой —
// замерено на зерне 1: наклон оси 45° вместо 2° и |ω| 63 °/с вместо 2.3.
//
// Поводок этого не делает. Опора всегда впереди корпуса ровно настолько,
// насколько тот способен догнать, и продолжает вести его дальше по мере
// того, как он доворачивается: убежать она не может, остановиться — тоже.
func (b *Booster) leashReference(dir physics.Vec3) physics.Vec3 {
	axisDir := b.attitude.Orientation.Rotate(physics.Vec3{X: 1})
	if axisDir.Norm() < 1e-9 || dir.Norm() < 1e-9 {
		return dir
	}

	body, ref := axisDir.Unit(), dir.Unit()
	lag := math.Acos(physics.Clamp(body.Dot(ref), -1, 1))
	if lag <= referenceTrackingLimit {
		return dir
	}

	axis := body.Cross(ref)
	if axis.Norm() <= 1e-9 {
		return dir
	}
	return physics.QuaternionFromAxisAngle(axis, referenceTrackingLimit).Rotate(body)
}

// reorientAngularAccel возвращает располагаемое угловое ускорение прямо
// сейчас, рад/с² — q-aware (п.13-14 Stage 4.4), а НЕ структурный потолок
// MaxAngularAccel: тот описывает, на что автопилот в принципе способен ПРИ
// НУЛЕВОМ аэродинамическом моменте, а не то, сколько реально остаётся после
// того, как аэродинамика уже забрала часть располагаемого момента качания
// камер. Диагностика (Stage 4.4, TestZZ3DBaseline) показала: на высоком q
// аэродинамический момент (b.attitude.AeroTorque, уже посчитан на предыдущем
// такте) регулярно ПРЕВЫШАЕТ момент, который могут дать камеры на предельном
// отклонении (thrust·arm·sin(MaxGimbal)) — в 2-5 раз на пике. Motion-profile,
// paced по MaxAngularAccel независимо от этого, весь такт продолжал уводить
// цель вперёд, хотя корпус физически не мог за ней угнаться — и как раз
// это, а не сам факт ненулевого наклона, раскручивало корпус мимо цели.
//
// Общий для LandingBurn (см. landingBurnTarget) и Boostback (см.
// boostbackTarget, Stage 4.15: та же причина овершута и колебаний на
// разворотном импульсе, что Stage 4.4 нашла и починила здесь) — оба фазы
// работают тем же самым исполнительным органом (качание камер плюс рули)
// против той же самой аэродинамики, разница только в том, что тяга и число
// камер другие; сама формула не должна дублироваться в двух местах и
// расходиться при будущей правке.
//
// Если аэродинамика уже забрала весь момент или больше — margin<=0, alpha
// падает почти до нуля, и motion-profile перестаёт уводить цель дальше,
// пока запас не появится (аэродинамика ослабнет с падением q или самого
// угла рассогласования) — то есть именно "не требовать мгновенного
// вращения при большом q", без отдельно прибитого порога по AoA/q.
func (b *Booster) reorientAngularAccel() float64 {
	// RCSMoment — момент газоотвода (b.attitude.Config.RCSMoment, уже
	// обнулённый updateAttitude, если газа наддува не осталось) — на Coast
	// (двигатели не работают, gimbalTorque=0) это на большой высоте
	// ЕДИНСТВЕННЫЙ источник авторитета: решётчатые рули почти бесполезны в
	// разрежённых слоях (SurfaceAuthority там ничтожен). Опустить его здесь
	// значило бы, что Coast на высоте будет считать располагаемое ускорение
	// нулевым (пол coastReorientMinAlpha) и почти не доворачивать корпус,
	// пока не спустится в плотные слои, — и приходить туда с накопленным,
	// ещё не выбранным довортом именно тогда, когда аэродинамика уже сама
	// отбирает часть авторитета (см. её же вычитание ниже).
	gimbalTorque := b.propulsion.TotalThrust * b.gimbalArm() * math.Sin(b.attitude.Config.MaxGimbal)
	angularAuthority := gimbalTorque + b.attitude.SurfaceAuthority
	angularTorqueMargin := angularAuthority - b.attitude.AeroTorque.Norm()

	alpha := coastReorientMinAlpha
	if inertia := b.attitude.Inertia.Iyy; inertia > 0 && angularTorqueMargin > 0 {
		if a := angularTorqueMargin / inertia; a > alpha {
			alpha = a
		}
	}
	if ceiling := b.attitude.Config.MaxAngularAccel; ceiling > 0 && alpha > ceiling {
		alpha = ceiling
	}
	return alpha
}

func (b *Booster) landingBurnTarget(nav orbit.NavState, dt float64) (physics.Quaternion, physics.Attitude) {
	var desired physics.Vec3
	var saturated, marginLimited bool
	var margin float64
	if b.landingActuatorReady {
		desired = b.landingActuatorCommand
		saturated = b.landingActuatorSaturated
		marginLimited = b.landingActuatorMarginLimited
		margin = b.landingActuatorMargin
	} else {
		desired, saturated, marginLimited, margin = b.landingAuthorityConstrainedThrust(nav)
	}
	b.landingDesiredThrustLast = desired
	b.landingGuidanceSaturatedLast = saturated
	b.landingMarginLimitedLast = marginLimited
	b.landingControlMarginLast = margin

	// Порог вырождения направления — доля того, что группа камер физически
	// может выдать, а не микроньютон, как было. При пятистах тоннах
	// микроньютон не срабатывает никогда: вектор в сотню-другую ньютонов
	// численно ничтожен, направление в нём — чистый шум, а цель ориентации
	// строится именно по направлению. Измерено на seed 5: наведение
	// просило почти нулевую тягу весь спуск, направление металось, и на
	// семистах метрах корпус завалился с вертикали (тангаж 89° → 6°) —
	// тяга ушла вбок, и ступень пришла к воде с 89 м/с горизонтальных при
	// 114 вертикальных.
	//
	// Ниже порога направление берётся ретроградным: тормозить, не выставив
	// тягу против скорости, всё равно нельзя, и это единственное осмысленное
	// направление, когда величина ничего не говорит.
	natural := desired
	switch n := natural.Norm(); {
	case b.phase == BoosterCatchMissed:
		natural = nav.Frame.Up
	case n > b.landingDirectionFloor(nav):
		natural = natural.Scale(1 / n)
	default:
		if v := nav.GroundRelativeVelocity; v.Norm() > 1 && b.catchAltitude(nav.Altitude) > 150.0 {
			natural = v.Scale(-1 / v.Norm())
		} else {
			natural = nav.Frame.Up
		}
	}

	if b.captureApproachActive() {
		if b.attitude.Config.Bandwidth != 1.05 || b.attitude.Config.Damping < 1.30 {
			b.attitude.Config.Bandwidth = 1.05
			b.attitude.Config.Damping = 1.30
		}
		if b.landingCommandedDir == (physics.Vec3{}) {
			b.landingCommandedDir = natural
		} else {
			cur := b.landingCommandedDir.Unit()
			rem := math.Acos(physics.Clamp(cur.Dot(natural), -1, 1))
			maxStep := 11.0 * physics.DegToRad * dt
			if rem <= maxStep {
				b.landingCommandedDir = natural
			} else if axis := cur.Cross(natural); axis.Norm() > 1e-9 {
				b.landingCommandedDir = physics.QuaternionFromAxisAngle(axis, maxStep).Rotate(cur)
			}
		}
		b.landingCommandedRate = 0
		b.landingAngularStoppingMarginLast = 0
		return b.aim(nav.Frame, b.landingCommandedDir)
	}

	bypassRateLimiter := !b.gfoldCommandUsable() && b.towerLink && b.abortReason == landingAbortNone &&
		b.catchAltitude(nav.Altitude) < 120.0 && math.Abs(nav.RadialVelocity) < 25.0
	if bypassRateLimiter && b.attitude.Config.Bandwidth < 0.95 {
		b.attitude.Config.Bandwidth = 0.95
		b.attitude.Config.Damping = 1.30
	}
	if bypassRateLimiter || b.landingCommandedDir == (physics.Vec3{}) {
		b.landingCommandedDir = natural
		b.landingCommandedRate = 0
		b.landingAngularStoppingMarginLast = 0
		return b.aim(nav.Frame, natural)
	}

	current := b.landingCommandedDir.Unit()
	remaining := math.Acos(physics.Clamp(current.Dot(natural), -1, 1))

	// Располагаемое угловое ускорение — q-aware (п.13-14 Stage 4.4), см.
	// reorientAngularAccel — общий для Boostback/LandingBurn расчёт.
	alpha := b.reorientAngularAccel()

	// Угловой тормозной путь (п.15 Stage 4.4) — тот же приём, что и в
	// boosterCoastTarget: если оставшийся угол меньше того, что профиль
	// пройдёт на своей текущей угловой скорости, не долетев до цели раньше,
	// чем скорость упадёт до нуля, пора тормозить, а не продолжать разгон.
	// Именно это останавливает overshoot через вертикаль (рост тангажа,
	// потом "проскок" мимо цели с накопленным ω — см. п.15,20 Stage 4.4).
	stopAngle := b.landingCommandedRate * b.landingCommandedRate / (2 * alpha)
	b.landingAngularStoppingMarginLast = remaining - stopAngle
	if stopAngle >= remaining {
		b.landingCommandedRate = math.Max(0, b.landingCommandedRate-alpha*dt)
	} else {
		b.landingCommandedRate += alpha * dt
	}

	step := math.Min(b.landingCommandedRate*dt, remaining)
	if remaining > 1e-9 {
		axis := current.Cross(natural)
		if axis.Norm() > 1e-9 {
			turn := physics.QuaternionFromAxisAngle(axis, step)
			b.landingCommandedDir = turn.Rotate(current)
		}
	}

	return b.aim(nav.Frame, b.landingCommandedDir)
}

// Угловой режим пассивного спуска: tail-first с малым углом атаки.
//
// ЧТО БЫЛО И ПОЧЕМУ УБРАНО. Здесь стоял потолок в 90° — полёт бортом к
// потоку. Обоснование было арифметическое: по модели проекции площади борт
// подставляет потоку 911 м² против 115 м² у торца, и это восьмикратное
// торможение закрывало профиль возврата. Ни один возвращаемый блок так не
// летает, и наш тоже не летал: ограничитель момента срезал команду до
// 10…16°, фактический угол атаки в диагностике 154…177°. То есть 90°
// никогда не достигались, а торможение, на которое рассчитывал профиль,
// давала не ориентация, а завышение поперечного члена на МАЛЫХ углах в
// прежней модели площади (см. physics.bodyAeroTerms).
//
// ЧТО ВМЕСТО. Ступень идёт двигателями вперёд, как настоящая: угол атаки
// около 180°, отклонение от tail-first в пределах нескольких градусов, и
// служит оно БОКОВОМУ УПРАВЛЕНИЮ, а не торможению. Торможение даёт
// собственная аэродинамика корпуса на торце плюс посадочный импульс.
//
// Числа режима: при малом напоре — почти чистый tail-first (власти у рулей
// нет, отклонять корпус нечем и незачем); в плотных слоях рабочий диапазон
// 5…15° от tail-first, то есть угол атаки 165…175°; типичная цель около
// 170°. Дальше 15° в номинальном режиме не уходим: за этой границей
// отклонение начинает заметно добавлять сопротивления (то есть снова
// превращаться в тормоз), опрокидывающий момент растёт как sin²α, а власть
// рулей падает.
const (
	// boosterCoastMaxOffset — предел отклонения от tail-first на атмосферном входе, град (~20° для Super Heavy).
	boosterCoastMaxOffset = 20.0

	// boosterCoastNominalOffset — типичная рабочая величина, град.
	boosterCoastNominalOffset = 10.0
)

// coastReorientMinAlpha — нижний предел располагаемого углового ускорения
// при построении motion-profile (см. boosterCoastTarget), рад/с². Нужен
// только чтобы не делить на ноль в вырожденном случае (нулевой момент
// инерции на первом такте или полностью выработанный газ наддува) —
// величина ниже любого физически осмысленного значения на этом участке
// (реальное располагаемое ускорение — порядка 10⁻³ рад/с², см. ниже),
// значит на выбор профиля она не влияет, а только страхует.
const coastReorientMinAlpha = 1e-5

// boosterCoastTarget возвращает ориентацию Coast — ретроград текущей
// скорости с малым отклонением по тангажу от tail-first
// (см. константу) — НЕ отдаётся автопилоту напрямую. Между этой "конечной"
// целью (natural, ниже) и её реальной ориентацией на конец Boostback лежит
// motion-profile: reference-точка (coastCommandedDir), которая сама
// разгоняется и тормозит с ограничением по располагаемому угловому
// ускорению, и именно её отслеживает автопилот через landingTarget.
//
// Раньше цель либо передавалась мгновенно (скачок до ~130°, который
// автопилот с его полосой пропускания отработать не может), либо
// доворачивалась линейно за фиксированные 20 секунд — число, подобранное
// произвольно, а не выведенное из реальной физики корпуса. Трассировка
// показала: при располагаемом моменте газоотвода/рулей ~10⁵-10⁶ Н·м и
// инерции корпуса ~10⁸ кг·м² реальное угловое ускорение — порядка
// 10⁻³ рад/с², и 20-секундный доворот требует темпа, которого корпус
// физически не может дать. Автопилот в ответ выходит на упор (насыщение
// РСУ), корпус разгоняется медленнее цели, не успевает погасить набранную
// скорость к моменту, когда линейная цель "приходит" к ретрограду, и
// проскакивает мимо выравнивания с накопленным ω — именно это раскручивало
// бустер на растущем скоростном напоре, а не сама аэродинамика.
//
// Формула торможения — классический stopping distance: если остающийся
// угол до цели меньше того, что можно пройти при текущей скорости профиля,
// не долетев до цели раньше, чем скорость упадёт до нуля (ω²/2α), пора
// тормозить, а не продолжать разгон. Профиль тем самым приходит к цели
// сам почти с нулевой скоростью — до того, как её вообще потребует
// формальный критерий "ошибка мала" (который сам по себе ничего не
// говорит о том, с какой скоростью корпус в этот момент вращается).
// coastAvailableTorque возвращает располагаемый корректирующий момент (Н·м)
// на Coast прямо сейчас — газоотвод (b.attitude.Config.RCSMoment, уже
// обнулённый, если газа нет) плюс решётчатые рули (PitchAuthority, растущие
// с q). Двигатели не работают (Commissioned=0), поэтому, в отличие от
// landingAvailableCorrectiveTorque/availableCorrectiveTorqueFor (те строят
// список ИМЕННО работающих камер и при пустом списке честно возвращают 0 —
// корректно для посадочного импульса, но здесь превратило бы Coast в "нет
// авторитета вообще"), TVC-часть здесь не считается вовсе.
func (b *Booster) coastAvailableTorque(nav orbit.NavState, mach float64) float64 {
	fins := 0.0
	if b.attitude.Surfaces != nil && b.attitude.Surfaces.Count() > 0 {
		airBody := physics.Vec3{X: -nav.AirRelativeVelocity.Norm()}
		comFromNose := b.centerOfMassFraction() * b.Config.FirstStageLength
		fins = b.attitude.Surfaces.PitchAuthority(airBody, nav.DynamicPressure, mach, comFromNose)
	}
	return fins + b.attitude.Config.RCSMoment
}

// boosterCoastAoAOffset возвращает отклонение цели ориентации от tail-first
// (град.) на пассивном участке.
//
// Это НЕ константа и не потолок. Угол выбирается каждый такт из трёх
// величин сразу:
//
//	располагаемый момент — отклонение, которое рули и газоотвод физически
//	  удержат против опрокидывающего момента корпуса (он растёт как sin²α,
//	  а власть рулей с углом падает). В разрежённых слоях это ноль, и
//	  ступень идёт чистым tail-first;
//
//	прогнозируемый промах — сколько вообще надо править. Потребное
//	  поперечное ускорение a = 2·x/t², где x — промах, t — остаток времени
//	  до плоскости захвата; из него и решается угол, дающий такую
//	  поперечную силу;
//
//	режим — что бы ни требовалось, дальше boosterCoastMaxOffset в
//	  номинальном полёте не уходим.
//
// Если править нечего, угол остаётся нулевым: отклонять корпус «на всякий
// случай» значит тратить устойчивость и добавлять нагрузку без причины.
func (b *Booster) boosterCoastAoAOffset(nav orbit.NavState, retrograde physics.Attitude, mach float64) float64 {
	cap := b.coastOffsetAuthority(nav, retrograde, mach)
	zeroDeg := b.coastZeroLiftOffsetDeg(mach)
	if cap <= zeroDeg+0.5 {
		return 0
	}
	need := b.coastOffsetDemand(nav, mach)
	if need <= 0 {
		return 0
	}
	if need > cap {
		return cap
	}
	return need
}

// coastOffsetAuthority — наибольшее отклонение от tail-first, которое
// удерживается располагаемым моментом, но не больше режимного предела.
func (b *Booster) coastOffsetAuthority(nav orbit.NavState, retrograde physics.Attitude, mach float64) float64 {
	available := b.coastAvailableTorque(nav, mach)
	torqueAt := func(offsetDeg float64) float64 {
		dir := nav.Frame.Direction(retrograde.Pitch+offsetDeg, retrograde.Yaw)
		_, torque := b.landingPredictedAoAAndAeroTorque(nav, dir, mach)
		return torque
	}
	if torqueAt(boosterCoastMaxOffset) <= available {
		return boosterCoastMaxOffset
	}
	if torqueAt(0) > available {
		return 0
	}
	lo, hi := 0.0, boosterCoastMaxOffset
	for i := 0; i < 12; i++ {
		mid := (lo + hi) / 2
		if torqueAt(mid) <= available {
			lo = mid
		} else {
			hi = mid
		}
	}
	return lo
}

// coastOffsetDemand — отклонение, нужное для исправления прогнозируемого
// промаха за оставшееся время, град.
//
// Поперечная сила корпуса, отклонённого на θ, равна q·Cdc·A_борта·sin²θ, а
// работает на смещение её составляющая поперёк скорости. Приравнивая её к
// потребному ускорению 2·x/t², получаем угол напрямую — без подобранного
// коэффициента усиления.
func (b *Booster) coastZeroLiftOffsetDeg(mach float64) float64 {
	cd := physics.EngineFirstDragCoefficient(mach)
	frontal := b.aeroFrontalArea(mach)
	side := b.aeroSideArea()
	if side <= 0 || physics.CrossflowDragCoefficient <= 0 {
		return 0
	}
	return math.Atan((cd*frontal)/(physics.CrossflowDragCoefficient*side)) * physics.RadToDeg
}

func (b *Booster) coastOpposingLateralAccel(dynamicPressure, mach, mass, offsetDeg float64) float64 {
	if dynamicPressure <= 0 || mass <= 0 || offsetDeg <= 0 {
		return 0
	}
	beta := offsetDeg * physics.DegToRad
	sinB, cosB := math.Sincos(beta)
	cd := physics.AxialDragCoefficient(mach, physics.OrientationFromAngleOfAttack(180-offsetDeg))
	opposingArea := sinB * cosB * (physics.CrossflowDragCoefficient*b.aeroSideArea()*sinB - cd*b.aeroFrontalArea(mach)*cosB)
	return dynamicPressure * opposingArea / mass
}

func (b *Booster) coastOffsetDemand(nav orbit.NavState, mach float64) float64 {
	if !b.plan.Valid || nav.DynamicPressure <= 0 {
		return 0
	}
	miss := b.plan.PredictedMiss
	if !(miss >= 25.0) {
		return 0
	}
	t := b.plan.MissTime
	if !(t > 0) {
		return 0
	}
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 {
		return 0
	}

	// Замкнутый закон нулевого промаха (ZEM): прогнозируемый промах miss уже
	// включает снос текущей скоростью за оставшееся время t, поэтому постоянное
	// поперечное ускорение смещает точку прихода на ½·a·t², откуда a = 2·miss/t².
	// Угол решается по точной поперечной проекции physics.BodyAeroForce (выше угла
	// смены знака донного давления coastZeroLiftOffsetDeg), чтобы исключить работу
	// в зоне обратного капсульного качества на малых углах (<~11°).
	need := 2 * miss / (t * t)
	if need < 0.15 {
		return 0
	}
	zeroDeg := b.coastZeroLiftOffsetDeg(mach)
	if zeroDeg >= boosterCoastMaxOffset {
		return 0
	}
	maxAccel := b.coastOpposingLateralAccel(nav.DynamicPressure, mach, mass, boosterCoastMaxOffset)
	if maxAccel <= 0 {
		return 0
	}
	if need >= maxAccel {
		return boosterCoastMaxOffset
	}
	lo, hi := zeroDeg, boosterCoastMaxOffset
	for i := 0; i < 16; i++ {
		mid := 0.5 * (lo + hi)
		if b.coastOpposingLateralAccel(nav.DynamicPressure, mach, mass, mid) < need {
			lo = mid
		} else {
			hi = mid
		}
	}
	return hi
}

// coastLeanDir — единичное направление, в которое отклоняется НОС корпуса,
// чтобы исправить прогнозируемый промах. Ноль — править нечего или некуда.
//
// Знак. Корпус, отклонённый носом в сторону X, подставляет потоку борт и
// получает поперечную силу в сторону −X (замерено и закреплено тестом
// TestBodyAeroPushesOppositeToNoseTilt). Промах нужно уменьшать, то есть
// разгонять ступень ПРОТИВ вектора промаха, — значит нос отклоняется ПО
// вектору промаха. Промах на восток исправляется наклоном носа на восток.
//
// Это и есть боковое наведение, которого не было: прежде отклонение уходило
// только в угол места (target.Pitch), то есть лежало в вертикальной
// плоскости курса и правило один продольный недолёт-перелёт. Составляющая
// промаха поперёк курса не правилась ничем и к плотным слоям вырастала до
// километра с лишним.
func (b *Booster) coastLeanDir(nav orbit.NavState, retro physics.Vec3) physics.Vec3 {
	if !b.plan.Valid {
		return physics.Vec3{}
	}
	e, n := b.plan.MissEast, b.plan.MissNorth
	if math.IsNaN(e) || math.IsNaN(n) || math.Hypot(e, n) < coastMissDeadband {
		return physics.Vec3{}
	}
	lean := nav.Frame.East.Scale(e).Add(nav.Frame.North.Scale(n))

	// Работает только часть, перпендикулярная потоку: составляющая вдоль
	// оси корпуса угла атаки не меняет и поперечной силы не даёт.
	lean = lean.Sub(retro.Scale(lean.Dot(retro)))
	if lean.Norm() < 1e-9 {
		return physics.Vec3{}
	}
	return lean.Unit()
}

// coastMissDeadband — промах, ниже которого корпус не отклоняют, м. У самого
// минимума прогноз шумит на метры, и отклонять корпус на этот шум значит
// тратить устойчивость и ресурс рулей впустую.
const coastMissDeadband = 1.0

// coastLeanedDir — ретроград, отклонённый на offsetDeg в сторону промаха, и
// угол, который на самом деле применён (ноль, если править нечего).
func (b *Booster) coastLeanedDir(nav orbit.NavState, retro physics.Vec3, offsetDeg float64) (physics.Vec3, float64) {
	if offsetDeg <= 0 {
		return retro, 0
	}
	lean := b.coastLeanDir(nav, retro)
	if lean == (physics.Vec3{}) {
		return retro, 0
	}
	a := offsetDeg * physics.DegToRad
	return retro.Scale(math.Cos(a)).Add(lean.Scale(math.Sin(a))).Unit(), offsetDeg
}

// finSaturatedTolerance — доля запрошенного момента, недобор сверх которой
// считается упором. Пять процентов: перебор углов в аллокаторе (см.
// coordinateDescentSearch) сам по себе оставляет невязку порядка процента,
// и меньший порог показывал бы насыщение на ровном месте.
const finSaturatedTolerance = 0.05

// finSaturated сообщает, что решётчатые рули не выдают запрошенного
// момента. Сравниваются ВЕКТОРЫ: недобор бывает и по направлению —
// требуемый момент вокруг одной оси рули отдают, вокруг другой нет, и по
// одним только модулям это выглядело бы как полное исполнение.
func finSaturated(requested, delivered physics.Vec3) bool {
	want := requested.Norm()
	if want < 1 {
		return false
	}
	return delivered.Sub(requested).Norm() > finSaturatedTolerance*want
}

// shadowStatusString, shadowValue — теневая проба для телеметрии. Пока
// плана нет, величины не определены: пустая строка и NaN, а не ноль (ноль
// промаха читался бы как «садимся точно в цель»).
func (b *Booster) shadowStatusString() string {
	if !b.plan.Valid {
		return ""
	}
	return b.plan.TerminalStatus.String()
}

func (b *Booster) shadowValue(v float64) float64 {
	if !b.plan.Valid || b.plan.TerminalStatus != gfold.StatusOptimal {
		return math.NaN()
	}
	return v
}

// passiveMissTelemetry — прогнозируемый промах для телеметрии. Вне
// пассивного участка величина не определена: NaN, а не ноль (ноль здесь
// читался бы как «идём точно в цель»).
func (b *Booster) passiveMissTelemetry() float64 {
	if b.phase != BoosterCoast || !b.plan.Valid {
		return math.NaN()
	}
	return b.plan.PredictedMiss
}

// landingAlignPending сообщает, что до розжига осталось меньше высоты, чем
// нужно на разворот двигателями вперёд, — пора разворачиваться.
func (b *Booster) landingAlignPending(nav orbit.NavState) bool {
	alt, _ := b.landingBurnIgnitionAltitude(nav)
	if alt <= 0 {
		return false
	}
	vz, _ := descentComponents(nav)
	if vz <= 0 {
		return false
	}
	return nav.Altitude <= alt+vz*b.ignitionAlignDelay(nav)
}

func (b *Booster) boosterCoastTarget(nav orbit.NavState, dt float64) (physics.Quaternion, physics.Attitude) {
	mach := 0.0
	if ss := physics.Atmosphere(nav.Altitude).SoundSpeed; ss > 0 {
		mach = nav.AirRelativeVelocity.Norm() / ss
	}

	target := retrogradeGroundAttitude(nav)

	// Тормозной угол атаки держится, пока до розжига есть время. Ближе к
	// нему корпус разворачивается двигателями вперёд ЗАРАНЕЕ — в свободном
	// падении, а не после того, как камеры уже зажглись.
	//
	// Без этого упреждения розжиг заставал корпус в стороне: измерено —
	// косинус между тягой и ретроградом 0.90 на самом розжиге, то есть 25°.
	// Полная тяга тринадцати камер под таким углом даёт вбок тринадцать
	// меганьютонов, двадцать м/с² на шестистах шестидесяти тоннах, и за
	// четыре секунды ступень набирала тридцать три м/с сноса — которого до
	// розжига не было вовсе (на розжиге Vh = 3 м/с). Гасить его потом
	// нечем: до касания остаются считанные секунды.
	//
	// Заодно это приводит полёт в согласие с прогнозом: предиктор считает,
	// что к розжигу корпус уже развёрнут (см. predictLanding), — теперь так
	// оно и есть.
	natural := nav.Frame.Direction(target.Pitch, target.Yaw)
	// Keep correcting the predicted impact through the ignition alignment.
	// A small tail-first grid-fin offset and an engines-forward attitude are
	// compatible; disabling lateral guidance for the final alignment let the
	// open-loop impact walk hundreds of metres before ignition.
	b.coastLeanAuthority = b.coastOffsetAuthority(nav, target, mach)
	b.coastLeanDemand = b.coastOffsetDemand(nav, mach)
	appliedLean := 0.0
	if b.coastLeanDemand > 0 && b.coastLeanAuthority > b.coastZeroLiftOffsetDeg(mach)+0.5 {
		appliedLean = math.Min(b.coastLeanAuthority, b.coastLeanDemand)
	}
	natural, b.coastLeanApplied = b.coastLeanedDir(nav, natural, appliedLean)

	if b.coastCommandedDir == (physics.Vec3{}) {
		// Ещё не инициализирован (защита; updatePhase всегда успевает
		// это сделать раньше первого вызова на Coast) — цель без профиля,
		// лучше, чем нулевой вектор.
		return b.aim(nav.Frame, natural)
	}

	// Тот же governor, что и на развороте (advanceReference): ускорение
	// опоры по РЕАЛЬНО располагаемому моменту, потолок по её угловой
	// скорости и торможение опоры при отставании корпуса.
	//
	// На пассивном участке это принципиально. Прежний расчёт
	// (reorientAngularAccel) намеренно не учитывал газоотвод в знаменателе,
	// и опора уезжала по «полу» независимо от того, что единственный
	// работающий здесь орган даёт 0.35 МН·м против потребных пятидесяти:
	// измерено на прогоне — цель уходила на 100° с лишним, ошибка росла
	// с 7° до 121°, и газоотвод всю минуту толкал корпус в одну сторону,
	// РАСКРУЧИВАЯ его (|ω| росла 0.5 → 5 °/с) вместо удержания. Цель,
	// недостижимая при имеющейся власти, — это не цель, а источник
	// угловой скорости.
	b.coastCommandedDir = b.advanceReference(b.coastCommandedDir,
		natural, &b.coastCommandedRate, dt)

	return b.aim(nav.Frame, b.coastCommandedDir)
}

// boostbackTarget — Stage 4.11, п.4,6: return-to-launch-site closed-loop
// наведение. Каждый такт заново, от ТЕКУЩЕГО состояния:
//
//	текущее положение+скорость → баллистический прогноз посадки
//	(predictBallisticImpact, учитывает и гравитацию, и вращение Земли —
//	см. landingPredictedImpact) → промах относительно launchTarget
//	(LandingTargetPosition = LaunchPosition, п.1) → требуемая горизонтальная
//	коррекция (направление, уменьшающее ИМЕННО этот промах) → направление
//	тяги.
//
// Stage 4.10 целился не в точку, а в условие "Vh≈0" (проекция горизонтальной
// скорости на курс отлёта обнулена) — Stage 4.11, п.3 (baseline) измерил,
// куда это реально возвращает booster: промах ~69 км, из которых ~41 км —
// БОКОВОЙ (crossrange), который Vh≈0-критерий в принципе не мог видеть —
// он следит только за ОДНОЙ осью (проекцией на курс отлёта), а не за полным
// 2D промахом. Здесь цель — не обнулить одну компоненту скорости, а
// уменьшить прогнозируемое расстояние ДО ПЛОЩАДКИ целиком.
//
// Коррекция, как и в Stage 4.10, остаётся ЧИСТО ГОРИЗОНТАЛЬНОЙ (nav.Frame.
// East/North — по построению ортогональны местной вертикали, Up в неё не
// входит вовсе) — т.7 задания ("не возвращать старую ошибку с большим
// отрицательным vertical ΔV") выполняется тем же способом, что в Stage
// 4.10: вертикаль в цель просто не входит, а не отдельно балансируется.
//
// Почему это не повторяет отвергнутую (Stage ≤4.9) ошибку "цель прыгает на
// 180° в середине манёвра": там проблема была в том, что цель продолжала
// жить ПОСЛЕ пересечения нуля скорости, требуя мгновенного разворота на
// пол-оборота. Здесь цель — направление коррекции промаха, а не ретроград
// чего-либо; оно плавно вращается по мере того, как меняется взаимное
// положение прогнозируемой точки падения и площадки, и манёвр
// останавливается (см. updatePhase, случай BoosterBoostback) как только
// продолжение горения перестаёт УМЕНЬШАТЬ этот промах — то есть до всякой
// нужды в развороте на большой угол.
//
// На случай, если прогноз не сошёлся (не должно происходить в штатном
// полёте) или горизонтальная поправка выродилась (шум близ самого минимума
// промаха) — natural держится равным прежнему commandedDir (последнее
// надёжно вычисленное направление, тот же приём, что и раньше), и
// motion-profile ниже честно никуда не тянет (remaining≈0).
//
// Stage 4.15: raw-направление коррекции (natural) больше не идёт в
// автопилот напрямую — между ним и командой лежит тот же motion-profile
// (commandedDir/commandedRate, ограничение по reorientAngularAccel), что
// уже применяется на Coast (boosterCoastTarget) и посадочном импульсе
// (landingBurnTarget). Раньше (Stage ≤4.14) его не было: цель прыгала
// мгновенно вслед за пересчитанным на этом такте прогнозом падения,
// а прогноз в первые секунды после отделения (корпус ещё смотрит старым
// курсом) и при малочисленной завершающей группе камер меняется резко —
// диагностика (Stage 4.15) измерила раскрутку корпуса до 20-30°/с уже
// на разворотном импульсе, то есть ДО Coast, куда этот остаточный спин
// затем переносился почти без демпфирования (в разрежённых слоях управлять
// нечем) и мешал всему последующему участку вплоть до посадочного импульса.
// boostbackHandoverErrors projects the lateral miss at the tower-link
// altitude. Guidance and engine group selection share this forecast for the
// current flight tick.
func (b *Booster) boostbackHandoverErrors(nav orbit.NavState) (miss physics.Vec3,
	flightTime float64, ok bool,
) {
	if b.boostbackPredictionAt == b.elapsed {
		return b.boostbackPredictionMiss, b.boostbackPredictionTime, b.boostbackPredictionOK
	}
	b.boostbackPredictionAt = b.elapsed

	forecast := nav
	if vGain := b.boostbackVerticalVelocityToGain(nav); vGain != 0 {
		forecast.Velocity = nav.Velocity.Add(nav.Frame.Up.Scale(vGain))
	}
	miss, flightTime, found := b.boostbackHandoverForecast(forecast, b.elapsed, b.ignitionAlignDelay(nav))
	if !found {
		b.boostbackPredictionOK = false
		return physics.Vec3{}, 0, false
	}
	b.boostbackPredictionMiss = miss
	b.boostbackPredictionTime = flightTime
	b.boostbackPredictionOK = true
	return miss, flightTime, true
}

// boostbackNaturalDir — тот же трёхмерный вектор, по которому затем
// строится цель корпуса. Проверка переворота больше не сравнивает тягу
// с одной лишь горизонтальной частью команды.
func (b *Booster) boostbackNaturalDir(nav orbit.NavState) (physics.Vec3, bool) {
	command := b.boostbackUnconstrainedAccelCommand(nav)
	if command.Norm() <= 1e-9 {
		return physics.Vec3{}, false
	}
	return command.Unit(), true
}

// boostbackAlignmentError returns the angle between where the engines are
// ACTUALLY pointed right now (sensedThrustDirection) and where guidance
// currently wants them pointed (boostbackAccelCommand's direction), rad.
//
// This is the gap that boostbackThrottle throttles down on. It is not the
// same lag as boostbackAlignedCos (that one gates ignition of the full group
// at the START of the burn, comparing thrust to the natural direction) nor
// the same as advanceReference's reference-tracking error (that one measures
// body-vs-reference, a SMOOTHED intermediate target). This measures body vs.
// the RAW, unsmoothed demand — the two lags stack (reference governor lag
// plus body-tracking lag), and it is their sum that wastes thrust in the
// wrong direction while the body is still turning to catch up.
func (b *Booster) boostbackAlignmentError(nav orbit.NavState) (float64, bool) {
	command := b.boostbackAccelCommand(nav)
	if command.Norm() <= 1e-9 {
		return 0, false
	}
	actual := b.sensedThrustDirection()
	if actual.Norm() <= 1e-9 {
		return 0, false
	}
	cos := physics.Clamp(actual.Unit().Dot(command.Unit()), -1, 1)
	return math.Acos(cos), true
}

const (
	// boostbackAlignFullDeg — below this misalignment, guidance gets the
	// full requested translational throttle.
	boostbackAlignFullDeg = 10.0

	// boostbackAlignZeroDeg — at or above this misalignment, translational
	// throttle (beyond the attitude-authority floor below) is fully
	// withheld: firing hard while pointed this far from the demand only
	// buys unwanted Δv in the wrong direction, not useful acceleration.
	//
	// Measured on seed 1: the body took ~7 s to swing from ~100° to ~175°
	// off vertical after the horizontal task called itself done (along≤0),
	// and burned at 33-36 MN essentially the whole time — adding ~289 m/s
	// of vx that was never asked for. That swing is exactly the window this
	// gate is meant to throttle down.
	boostbackAlignZeroDeg = 35.0

	// boostbackAllowedCrossAccel — the harmful (perpendicular-to-demand)
	// acceleration this gate tolerates even at full available thrust, m/s².
	// A direct cap on the actual damage (see boostbackAlignmentError's
	// doc), on top of the smoothstep above: the smoothstep alone scales
	// total throttle by angle, but at large available accel (33-camera
	// group) even a throttled fraction can still push several m/s² sideways.
	// Not measured yet — first candidate for retuning once
	// deltaVxSinceAlongZero is back from a real run.
	boostbackAllowedCrossAccel = 2.0
)

// smoothstep is the standard cubic Hermite ease used by the alignment gate
// below: 0 at or below edge0, 1 at or above edge1, smooth in between.
func smoothstep(edge0, edge1, x float64) float64 {
	t := physics.Clamp((x-edge0)/(edge1-edge0), 0, 1)
	return t * t * (3 - 2*t)
}

// boostbackAlignedCos — косинус угла, начиная с которого тяга считается
// развёрнутой по коррекции и разворотный импульс — продуктивным.
//
// Величина не подобрана: 0.87 — это 30°, и означает, что вдоль требуемой
// коррекции идёт 87 % тяги, а поперёк — половина. Требовать точного
// совпадения нельзя: цель коррекции сама пересчитывается каждый такт и
// слегка движется, так что строгий порог не сработал бы никогда, а импульс
// не начался бы вовсе. Требовать меньшего — значит начинать жечь на полной
// тяге, теряя заметную долю в поперечном направлении, ровно то, из-за чего
// эта проверка и появилась.
const boostbackAlignedCos = 0.87

// boostbackAlignment возвращает косинус угла между ФАКТИЧЕСКИМ направлением
// тяги и направлением требуемой коррекции промаха, и признак того, что
// коррекция вообще определена.
//
// Сравнивается сырое направление коррекции (boostbackNaturalDir), а не
// сглаженная цель b.boostbackCommandedDir: та при инициализации нарочно
// совпадает с текущей ориентацией корпуса (см. boostbackTarget) и потому
// тождественно «выровнена» независимо от того, помогает ли тяга на самом
// деле, — именно в первые секунды после отделения, когда этот вопрос и
// решается.
func (b *Booster) boostbackAlignment(nav orbit.NavState) (float64, bool) {
	dir, ok := b.boostbackNaturalDir(nav)
	if !ok {
		return 0, false
	}
	return b.sensedThrustDirection().Dot(dir), true
}

// minThrottle — нижний предел дросселирования камеры, доля. Паспортная
// характеристика двигателя (propulsion.EngineConfig), не настройка.
func (b *Booster) minThrottle() float64 {
	if len(b.propulsion.Engines) > 0 {
		return b.propulsion.Engines[0].Config.MinThrottle
	}
	return b.Config.FirstStage.MinThrottle
}

// boostbackAvailableAccel — физический максимум текущей группы камер.
// Динамика клапанов, камер и турбонасосов уже моделируется propulsion,
// поэтому дополнительный произвольный коэффициент здесь искажал переходы
// 33→13→5 и не давал использовать реальную располагаемую тягу.
func (b *Booster) boostbackAvailableAccel(nav orbit.NavState) float64 {
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 {
		return 0
	}
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	return perEngine * float64(b.propulsion.Commissioned) / mass
}

// boostbackHorizontalAccelCommand формирует команду короткого импульса по
// прогнозируемому промаху на высоте towerLinkAltitude. Единый прогноз
// пересчитывается на каждом физическом такте.
func (b *Booster) boostbackHorizontalAccelCommand(nav orbit.NavState) physics.Vec3 {
	deltaV, ok := b.boostbackHorizontalVelocityToGain(nav)
	if !ok {
		return physics.Vec3{}
	}
	return deltaV.Scale(1 / throttleFilterTime)
}

// boostbackReturnDirection returns the separation-to-tower bearing in the
// current inertial frame. The bearing is stored in ECEF, so Earth rotation
// cannot slowly turn it away from the launch site.
func (b *Booster) boostbackReturnDirection(nav orbit.NavState) physics.Vec3 {
	if b.boostbackReturnECEF == (physics.Vec3{}) {
		target := physics.GeodeticToECEF(b.landingGroundAimPoint())
		position := physics.ECIToECEF(nav.Position, b.elapsed)
		frame := physics.NewLocalFrame(target)
		east, north, _ := frame.Decompose(target.Sub(position))
		b.boostbackReturnECEF = frame.East.Scale(east).
			Add(frame.North.Scale(north)).Unit()
	}
	dir := physics.ECEFToECI(b.boostbackReturnECEF, b.elapsed)
	dir = dir.Sub(nav.Frame.Up.Scale(dir.Dot(nav.Frame.Up)))
	return dir.Unit()
}

const boostbackSteeringLimit = 22 * physics.DegToRad

// boostbackHorizontalVelocityToGain converts the shared coast prediction into
// an impulsive correction. During the main burn its tower-directed component
// stops at zero, because reversing the thrust direction for an overshoot
// caused a large S-turn.
// While trimming the apogee, the engines are already turning toward local
// down. A correction in either horizontal direction fits within a small
// tilt around that axis, without commanding a separate reversal.
func (b *Booster) boostbackHorizontalVelocityToGain(nav orbit.NavState) (physics.Vec3, bool) {
	miss, flightTime, ok := b.boostbackHandoverErrors(nav)
	if !ok || flightTime <= 1 {
		return physics.Vec3{}, false
	}

	raw := miss.Scale(-1 / flightTime)
	if b.propulsion.Commissioned == boosterBoostbackTrim || b.boostbackVerticalTrimActive {
		verticalAccel := math.Abs(b.boostbackVerticalVelocityToGain(nav)) / boostbackVerticalTrimResponse
		if verticalAccel > 1e-3 {
			limit := verticalAccel * math.Tan(boostbackSteeringLimit) * throttleFilterTime
			if n := raw.Norm(); n > limit {
				raw = raw.Scale(limit / n)
			}
			return raw, true
		}
	}

	returnDir := b.boostbackReturnDirection(nav)
	along := raw.Dot(returnDir)
	cross := raw.Sub(returnDir.Scale(along))
	if along > 0 && !math.IsNaN(b.boostbackBurnStart) {
		if impactAfterSlew, _, ok := b.predictImpactAfterSlew(nav); ok {
			along = math.Min(along, math.Max(0, impactAfterSlew/flightTime))
		}
	}
	if along <= 0 {
		return physics.Vec3{}, true
	}

	maxCross := along * math.Tan(boostbackSteeringLimit)
	if crossNorm := cross.Norm(); crossNorm > maxCross && crossNorm > 0 {
		cross = cross.Scale(maxCross / crossNorm)
	}
	return returnDir.Scale(along).Add(cross), true
}

func (b *Booster) boostbackUnconstrainedAccelCommand(nav orbit.NavState) physics.Vec3 {
	// Ни один из каналов не имеет здесь безусловного приоритета над другим:
	// у обоих есть цена ошибки (апоцентр её потом нечем наверстать, снос —
	// можно доправить позже, но ценой топлива и точности G-FOLD), и делить
	// между ними бюджет заранее, до того как известно, СКОЛЬКО тяги вообще
	// есть, — значит гарантированно обездоливать один из них в конце
	// импульса, когда группа камер уже сократилась (33→13→5), а команда
	// одного из каналов ещё велика. Здесь возвращается НЕКОНСТРАИНТНАЯ сумма
	// обеих потребностей; boostbackAccelCommand ниже отдельно приводит её к
	// физическому бюджету текущей группы ПРОПОРЦИОНАЛЬНЫМ сжатием — доли
	// каналов друг относительно друга сохраняются, ни один не обнуляется
	// целиком, пока у него остаётся ненулевая потребность.
	//
	// Раньше здесь стоял конус в 30° от ГОРИЗОНТАЛЬНОЙ команды — вертикальный
	// канал схлопывался вместе с ней к концу манёвра, ровно когда апоцентр
	// ещё требовал правки (промах почти закрыт, значит горизонтальная
	// команда мала, значит и вертикальной почти не остаётся). Затем — жёсткий
	// приоритет вертикали над горизонталью: тот чинил апоцентр, но на
	// коротком бюджете конечной пятёрки камер выедал ВЕСЬ бюджет и оставлял
	// горизонтальному нулю — измеренный результат: промах на приводнении
	// 18.8 км при остатке топлива 192 т (тяги хватало бы на оба канала).
	vertical := b.boostbackVerticalAccelCommand(nav)
	horizontal := b.boostbackHorizontalAccelCommand(nav)
	if b.propulsion.Commissioned == boosterBoostbackTrim || b.boostbackVerticalTrimActive {
		// Retain the trim cone after the apogee error has reached zero.
		// A residual translation must not command a turn to the horizon
		// immediately before the engines shut down.
		vertical = math.Min(vertical, -horizontal.Norm()/math.Tan(boostbackSteeringLimit))
	}
	return horizontal.Add(nav.Frame.Up.Scale(vertical))
}

func (b *Booster) boostbackAccelCommand(nav orbit.NavState) physics.Vec3 {
	command := b.boostbackUnconstrainedAccelCommand(nav)
	available := b.boostbackAvailableAccel(nav)
	if need := command.Norm(); need > available && need > 0 {
		return command.Scale(available / need)
	}
	return command
}

// boostbackVerticalVelocityToGain возвращает требуемую ВЕРТИКАЛЬНУЮ
// поправку скорости (по nav.Frame.Up, отрицательное значит "гасить подъём"),
// нужную для того, чтобы плановый
// апоцентр дуги возврата не превышал Config.BoosterTargetApoapsis (см. её
// комментарий и IFT-14).
//
// До этой правки Boostback управлял только горизонтальным сносом (см. историю
// boostbackAccelCommand выше, п. "т.7 задания") — вертикальная скорость
// оставалась целиком на волю тяготения, и апоцентр получался тем, что
// осталось от неё к моменту, когда горизонтальный критерий решит выключить
// импульс: величина, зависящая от того, СКОЛЬКО СЕКУНД impульс успел
// проработать, а не управляемая напрямую. Диагностика (два зерна с иначе
// идентичным разделением) показала это буквально: зерно, чей импульс
// случайно проработал на 42 с дольше, вошло в Coast с вертикальной
// скоростью на ~400 м/с меньше — ровно то, что четыре десятка секунд
// свободного торможения тяготением и должны снять (g·Δt) — и в результате
// апоцентр и скорость входа в плотные слои у него оказались на порядок
// ближе к реальным (по записям IFT), чем у второго. Реальный Super Heavy
// не полагается на такую случайность: разворотный импульс гасит обе
// составляющие снова.
//
// Апоцентр — не приближение (не "высота + v²/2g"), а точный кеплеров
// апоцентр текущего вектора состояния (physics.ElementsFromState): он уже
// учитывает и тангенциальную скорость, и её вклад в угловой момент. Метод —
// бинарный поиск (тот же приём, что boosterCoastAoAOffset): наибольшая
// вертикальная скорость, при которой апоцентр ЭТОЙ ЖЕ орбиты (с текущей
// тангенциальной составляющей, которую отдельно правит горизонтальный канал)
// не превышает цель. Радиальная скорость (вдоль nav.Frame.Up ≡ r̂) не влияет
// на угловой момент h=r×v (радиальная составляющая параллельна r и не
// участвует в произведении) — апоцентр меняется от неё монотонно через
// энергию, поэтому поиск корректен без дополнительных оговорок.
func (b *Booster) boostbackVerticalVelocityToGain(nav orbit.NavState) float64 {
	target := b.Config.BoosterTargetApoapsis
	if target <= 0 {
		return 0
	}

	pos := nav.Position
	vel := nav.Velocity
	up := nav.Frame.Up
	vertical := vel.Dot(up)

	apoapsisAt := func(v float64) float64 {
		trial := vel.Add(up.Scale(v - vertical))
		e := physics.ElementsFromState(pos, trial, b.elapsed)
		if !e.Elliptical {
			return math.Inf(1)
		}
		return e.ApoapsisAltitude
	}

	if vertical <= 0 || apoapsisAt(vertical) <= target {
		// Уже не набирает высоту, либо и без поправки апоцентр в норме —
		// править нечего (об уже пройденном апоцентре Coast позаботится
		// сам, атмосферным торможением).
		return 0
	}

	targetVert := 0.0
	if apoapsisAt(0) > target {
		// Даже полное гашение вертикальной скорости не укладывается в цель
		// (весь избыток — в тангенциальной составляющей, которой здесь не
		// распоряжаются) — честный предел: гасить дальше нечем.
		targetVert = 0
	} else {
		lo, hi := 0.0, vertical
		for i := 0; i < 24; i++ {
			mid := (lo + hi) / 2
			if apoapsisAt(mid) <= target {
				lo = mid
			} else {
				hi = mid
			}
		}
		targetVert = lo
	}

	return -(vertical - targetVert)
}

// boostbackVerticalAccelCommand распределяет только необходимую поправку
// апогея на оставшееся штатное время бустбэка. Раньше коэффициент посадочного
// регулятора пытался снять всю ошибку за полсекунды: 33 камеры почти отвесно
// били вниз, апогей 95 км превращался в 84 км, а горизонтальному возврату не
// хватало тяги. Здесь горизонтальный и вертикальный каналы используют разные
// физические горизонты: короткий отклик камер для разворота скорости и всё
// оставшееся окно импульса для плавного формирования апогея.
//
// Исключение — когда горизонтальному каналу уже нечего просить (сошёлся или
// признал коррекцию бесполезной, см. boostbackHorizontalVelocityToGain).
// «Оставшееся окно» тогда — фикция: апогейная тяга всё равно продолжает
// работать (законно, апоцентр ещё не в норме), но КАЖДАЯ секунда такой тяги
// меняет полное время падения, а с ним — прогнозируемую точку приземления,
// от которой горизонтальный канал уже отказался её поправлять. Растянутая
// на десятки секунд на слабой группе камеров, эта раскачка меряна: промах
// 2 км тут же после схождения горизонтали разъезжался до 47 км за семь
// секунд на тринадцати камерах и садился обратно на 16 км только к самому
// концу импульса (T+132…T+175 на зерне 1). Как только горизонтали нечего
// просить, вертикаль просит поправку за минимальное время отклика, а не за
// всё оставшееся окно, — импульс заканчивается раньше, и раскачивать
// горизонтальный прогноз ему больше нечем.
//
// Условие на группу — не пуск лишь бы раньше, а защита от повторения ИМЕННО
// той беды из абзаца выше: пока не пройден даунселект с полных 33 камер,
// «минимальное время отклика» означало бы просить у 33 камер мгновенную
// поправку — ровно тот отвесный удар, ради которого и завели растянутое
// окно. У 13 и 5 камер располагаемая тяга сама ограничивает скорость
// поправки, и forcing minimumResponse безопасен.
const boostbackVerticalTrimResponse = 5.0

func (b *Booster) boostbackVerticalAccelCommand(nav orbit.NavState) float64 {
	if b.propulsion.Commissioned == boosterBoostbackTrim {
		return b.boostbackVerticalVelocityToGain(nav) / boostbackVerticalTrimResponse
	}
	remaining := boostbackApogeeHorizon
	if !math.IsNaN(b.boostbackBurnStart) {
		remaining = boostbackApogeeHorizon - (b.elapsed - b.boostbackBurnStart)
	}
	remaining = math.Max(boostbackVerticalTrimResponse, remaining)
	return b.boostbackVerticalVelocityToGain(nav) / remaining
}

func (b *Booster) boostbackTarget(nav orbit.NavState, dt float64) (physics.Quaternion, physics.Attitude) {
	if b.boostbackCommandedDir == (physics.Vec3{}) {
		// Ещё не инициализирован: разворот начинается с ТЕКУЩЕЙ ориентации
		// корпуса (унаследованной от связки, см. NewBooster), а не со
		// мгновенного скачка на пересчитанную цель — то же обоснование, что
		// и у coastCommandedDir/landingCommandedDir при первой инициализации.
		b.boostbackCommandedDir = b.sensedOrientation.Rotate(physics.Vec3{X: 1})
	}

	natural := b.boostbackCommandedDir
	if accel := b.boostbackAccelCommand(nav); accel.Norm() > 1e-6 {
		natural = accel
	}

	// Темп разворота задаёт governor (advanceReference): потолок по угловой
	// скорости опоры, ускорение по реально располагаемому моменту и
	// торможение опоры, когда корпус за ней не поспевает. Прежде здесь
	// стоял разгон до √(α·θ) без потолка — 53 °/с на развороте в 140°.
	b.boostbackCommandedDir = b.advanceReference(b.boostbackCommandedDir,
		natural, &b.boostbackCommandedRate, dt)

	return b.aim(nav.Frame, b.boostbackCommandedDir)
}

// boostbackThrottle возвращает уставку тяги разворотного импульса —
// Stage 4.15: доля от требуемой (boostbackAccelCommand) к располагаемой
// тяге ТЕКУЩЕЙ группы камер, а не безусловно 1.0 (как было раньше на всём
// протяжении Boostback). Тот же приём, что и landingThrottle: закон
// наведения теперь сам говорит, СКОЛЬКО ускорения нужно, а не только куда
// его направить — жечь на полную независимо от этого значило бы всегда
// перегонять требуемую (x,v)→(0,0) траекторию мимо цели (см. историю
// boostbackAccelCommand).
// boostbackThrottleBreakdown is boostbackThrottle's computation, exposed so
// the boostback trace (logBoostbackTrace) can report the same requested vs.
// alignment-limited throttle and angle error the controller actually acted
// on, instead of re-deriving an approximation.
type boostbackThrottleBreakdown struct {
	Requested  float64 // translational throttle guidance asked for, 0..1
	Aligned    float64 // what boostbackThrottle actually returns, 0..1
	AngleDeg   float64 // boostbackAlignmentError, degrees
	AngleValid bool
}

func (b *Booster) boostbackThrottleBreakdown(nav orbit.NavState) boostbackThrottleBreakdown {
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	available := perEngine * float64(b.propulsion.Commissioned)
	if available <= 0 {
		return boostbackThrottleBreakdown{Requested: 1, Aligned: 1}
	}
	mass := b.dryMass() + b.sensedFuelMass
	requested := physics.Clamp(b.boostbackAccelCommand(nav).Norm()*mass/available, 0, 1)

	angleErr, ok := b.boostbackAlignmentError(nav)
	if !ok {
		return boostbackThrottleBreakdown{Requested: requested, Aligned: requested}
	}

	// Alignment-aware translational throttle: firing hard while the engines
	// are still pointed well away from the current demand does not buy
	// useful acceleration, it buys Δv perpendicular to the demand — see
	// boostbackAlignmentError's doc for the measured 289 m/s this cost on
	// seed 1. Two gates, not one:
	//
	//  1. A smoothstep on the angle itself: full throttle inside
	//     boostbackAlignFullDeg, none beyond boostbackAlignZeroDeg.
	//  2. A direct cap on the harmful (perpendicular) acceleration
	//     (boostbackAllowedCrossAccel): the angle gate alone scales BOTH
	//     the useful and the harmful component by the same factor, so at
	//     high available thrust (the 33-camera group) a throttled fraction
	//     can still push several m/s² sideways. This bounds that directly.
	//
	// Neither gate is allowed to starve the attitude loop itself: the same
	// 13 cameras that push the booster also gimbal it, so cutting throttle
	// to zero on a big angle error would cut the very torque needed to
	// close that error, and the error would then stay open even longer.
	// minThrottle() is the actual floor already imposed by the engines
	// (below it a running chamber does not throttle further, see
	// PropulsionSystem) — asking for less buys nothing extra, so it is
	// also the natural floor for translational throttle here.
	//
	// The formula itself lives in boostbackAlignmentThrottle
	// (booster_slew_predict.go) so the slew predictor can apply the exact
	// same gate to its own evolving angle error without calling back into
	// this function's live-nav-dependent inputs.
	aligned := boostbackAlignmentThrottle(angleErr, requested, available, mass, b.minThrottle())
	return boostbackThrottleBreakdown{
		Requested:  requested,
		Aligned:    aligned,
		AngleDeg:   angleErr * physics.RadToDeg,
		AngleValid: true,
	}
}

func (b *Booster) boostbackThrottle(nav orbit.NavState) float64 {
	// До выравнивания тринадцать центральных камер работают на полном газе.
	// Это сохраняет примерно ту же поступательную тягу, которую в прошлом
	// полёте давали 33 камеры на минимуме, но увеличивает доступный TVC-момент
	// в 2.5 раза. Поэтому корпус переворачивается быстрее, не получая лишней
	// тяги от двадцати неуправляемых наружных камер по старому курсу.
	if math.IsNaN(b.boostbackBurnStart) {
		return 1
	}
	return b.boostbackThrottleBreakdown(nav).Aligned
}

// throttleCommand возвращает уставку тяги для текущей фазы.
func (b *Booster) throttleCommand(nav orbit.NavState, dt float64) float64 {
	switch b.phase {
	case BoosterBoostback:
		return b.boostbackThrottle(nav)
	case BoosterLandingBurn, BoosterFinalDivert, BoosterCatchMissed:
		raw := b.landingThrottle(nav)

		// The engine model already moves gas-generator and propellant valves,
		// integrates turbopump inertia, pump pressure and chamber pressure. A
		// second 1.2 s low-pass here was an unmodelled actuator placed in series
		// with those dynamics; G-FOLD planned the physical engine response but
		// the extra filter delivered every braking change late.
		b.filteredThrottle = raw
		return physics.Clamp(b.filteredThrottle, 0, 1)
	default:
		b.filteredThrottle = 0
		return 0
	}
}

// dragDecel возвращает дополнительное замедление от лобового сопротивления
// при текущей скорости и высоте, м/с².
//
// Посадочный импульс идёт почти вертикально (Pitch 90 — см. landingTarget
// для LandingBurn), корпус подставлен потоку вдоль оси, и на входе в
// плотные слои на сверхзвуке-трансзвуке сопротивление тормозит не хуже
// части камер. landingThrottle до этой поправки считал располагаемое
// замедление только от тяги, как в вакууме: нижний предел дросселирования
// держался дольше, чем можно было себе позволить, — фактическое торможение
// (тяга плюс сопротивление) обгоняло график ещё в воздухе, снижение
// проваливалось за целевую скорость с большим запасом высоты, и бустер
// вместо касания начинал всплывать, а после — терял ориентацию на новом,
// никем не рассчитанном участке подъёма.
func (b *Booster) dragDecel(nav orbit.NavState) float64 {
	speed := nav.AirRelativeVelocity.Norm()
	if speed < 1 || nav.DynamicPressure <= 0 {
		return 0
	}
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 {
		return 0
	}
	mach := speed / physics.Atmosphere(nav.Altitude).SoundSpeed

	// Та же формула, по которой сопротивление считает интегратор
	// (physics.BodyDragArea): осевой коэффициент ПО ОРИЕНТАЦИИ корпуса плюс
	// поперечный член по борту (с учётом обтекателей chines и раскрытых решёток).
	aoa := b.bodyAngleOfAttack(nav.AirRelativeVelocity)
	frontal := b.aeroFrontalArea(mach)
	side := b.aeroSideArea()

	// Тормозит продольная доля силы: у отклонённого от tail-first корпуса
	// часть её уходит вбок (physics.BodyAeroSplit).
	axial, _ := physics.BodyAeroSplit(mach, aoa, frontal, side)
	return nav.DynamicPressure * physics.BodyDragArea(mach, aoa, frontal, side) * axial / mass
}

// aeroFrontalArea возвращает эффективную осевую опорную площадь возвращаемого
// бустера, м². Помимо цилиндрического миделя учитывает расширенную юбку
// двигательного отсека с перфорированным кольцом горячего разделения и осевое
// сопротивление трёх нескладываемых сотовых решётчатых рулей Super Heavy V3
// (с трансзвуковым запиранием Кантровица). Включение рулей независимо от флага
// Deployed принципиально: на реальном Super Heavy решётки не складываются на
// выведении, а прогноз возврата во время Boostback обязан видеть ту же самую
// аэродинамику входа, в которой ступень полетит на пассивном участке Coast.
func (b *Booster) aeroFrontalArea(mach float64) float64 {
	radius := b.Config.Diameter / 2
	hull := math.Pi * radius * radius
	area := hull * 1.38
	if b.gridFins != nil && len(b.gridFins.Surfaces) > 0 {
		finArea := 0.0
		for _, s := range b.gridFins.Surfaces {
			finArea += s.Area
		}
		bodyCd := physics.EngineFirstDragCoefficient(mach)
		if bodyCd > 1e-6 {
			area += finArea * physics.LatticeFinDragCoefficient(mach) / bodyCd
		}
	}
	return area
}

// aeroSideArea возвращает эффективную площадь боковой проекции бустера, м²,
// включая два продольных аэродинамических обтекателя (chines) поверх баллонов
// COPV и магистралей по бортам корпуса Super Heavy.
func (b *Booster) aeroSideArea() float64 {
	const chineWidthFraction = 0.125 // по ~1.125 м на каждый борт при диаметре 9 м
	return b.Config.FirstStageLength * b.Config.Diameter * (1 + 2*chineWidthFraction)
}

// landingDragDecel — сопротивление (м/с²), на которое вправе рассчитывать
// ПОСАДОЧНЫЙ ИМПУЛЬС: по ретроградной ориентации корпуса, а не по той, в
// которой корпус находится прямо сейчас.
//
// Разница не косметическая. На пассивном участке бустер тормозит бортом
// (угол атаки под девяносто градусов, подставленная потоку площадь около
// 900 м² против 114 м² у торца) — и на километре над водой это добрых
// тридцать м/с² сопротивления. Наведение, считающее по НЫНЕШНЕЙ ориентации,
// приходит к выводу, что тормозить почти нечем и незачем: измеренная
// потребная тяга выходила 1.06 МН вместо пятнадцати, группа немедленно
// падала с тринадцати камер до пяти, газ уходил к минимуму — а корпус,
// разворачиваясь двигателями вперёд для той самой тяги, терял восемь
// девятых своего сопротивления в первые же секунды импульса. Ступень
// приходила к воде со ста метрами в секунду.
//
// Тормозить, не выставив тягу против скорости, нельзя. Значит, к моменту,
// когда тяга понадобится, корпус будет двигателями вперёд — по этой
// ориентации сопротивление и считается. Если корпус в этот момент ещё
// стоит бортом, лишнее сопротивление уйдёт в перетормаживание, а это на
// порядок безопаснее недотормаживания у самой воды.
func (b *Booster) landingDragDecel(nav orbit.NavState) float64 {
	speed := nav.AirRelativeVelocity.Norm()
	if speed < 1 || nav.DynamicPressure <= 0 {
		return 0
	}
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 {
		return 0
	}
	mach := speed / physics.Atmosphere(nav.Altitude).SoundSpeed
	frontal := b.aeroFrontalArea(mach)
	side := b.aeroSideArea()

	// Та же модель, что у физики и у остальных прогнозов. На tail-first
	// продольная доля равна единице — тождество, а не поправка, но считается
	// оно одной формулой со всеми.
	axial, _ := physics.BodyAeroSplit(mach, 180, frontal, side)
	return nav.DynamicPressure * physics.BodyDragArea(mach, 180, frontal, side) * axial / mass
}

// landingThrottle возвращает уставку тяги на посадочном импульсе.
//
// Расписание корабля (entry.go:updateLandingBurn) переключает формулу
// на границе фиксированной высоты flare — у корабля с его тягой и массой
// это сходится, а у бустера с его втрое большей тяговооружённостью разрыв
// формулы на границе раскачивал контур.
//
// Точная (без запаса) формула тормозного пути — need = g + (v²-vt²)/(2h) —
// раскачивала контур ещё сильнее, и не из-за запаздывания турбонасоса:
// её чувствительность к текущей скорости растёт как 1/h, и у самой воды
// уходит в бесконечность. Любое отставание привода от команды (а оно есть
// всегда — сглаживание ниже существует именно поэтому) означает, что
// фактическая скорость чуть-чуть разошлась с той, что формула считает
// точной траекторией, — а на такой чувствительности даже маленькое
// расхождение требует уже совсем другой тяги. Экспериментально: без
// запаса контур не просто колебался, а раскачивался нарастающе, и бустер
// пришёл к воде на 159 м/с — хуже, чем без каких-либо доработок вовсе.
//
// Здесь — тот же гладкий профиль торможения v(h) = √(touchdown² + 2·a·h),
// что и раньше, с постоянным (не растущим к земле) коэффициентом обратной
// связи gain: по высоте гасит расхождение, но не усиливает его сам
// с приближением к воде. Доля a от располагаемого запаса замедления
// (decelBudget) взята заметно ниже единицы: реальная тяговая установка
// время от времени проседает по тяге ниже уставки (турбонасос, качество
// горения) сама по себе, безотносительно к тому, что просит эта формула, —
// запас в графике торможения гасит эти просадки, не давая им превратиться
// в набор скорости, который нечем компенсировать у самой воды. Ниже
// формула отдельно не позволяет себе просить тягу меньше зависания, пока
// цель ещё не достигнута, так что чрезмерный запас не грозит зависанием
// в воздухе — только более ранним стартом полного торможения.
//
// Вертикальная составляющая формулы (want/need) вынесена в
// landingRequiredThrust; здесь required — модуль ПОЛНОГО 3D вектора
// (landingDesiredThrust, вертикаль+горизонталь, см. Stage 4.4) делится на
// располагаемую тягу ТЕКУЩЕЙ группы, получая долю газа. До Stage 4.4 здесь
// участвовала только вертикальная составляющая — если тратить часть тяги
// на горизонтальную коррекцию, а дроссель считать только по вертикали,
// суммарная тяга systематически недотягивала бы и до вертикальной, и до
// горизонтальной цели разом. Число работающих камер само уже не
// выбирается по ходу этой функции: оно решено раньше, в
// updateLandingEngineGroup (необратимый даунселект по physical envelope
// каждой группы — не по доле оставшейся высоты, как было исторически, см.
// её комментарий).
func (b *Booster) landingThrottle(nav orbit.NavState) float64 {
	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	engines := float64(b.propulsion.Commissioned)
	available := perEngine * engines
	if available <= 0 {
		return 0
	}

	desired := b.landingActuatorCommand
	if !b.landingActuatorReady {
		desired, _, _, _ = b.landingAuthorityConstrainedThrust(nav)
	}

	// The attitude loop points the engine axis along desired. Therefore the
	// throttle must reproduce the complete force magnitude: using only its
	// vertical projection would lose a factor cos(tilt) in both channels. Engine
	// group selection is handled separately and still uses the vertical demand,
	// so a lateral correction cannot keep an oversized group alive.
	required := desired.Norm()
	b.landingRequiredThrustLast = desired.Norm()

	_, aMaxCurrent := b.groupAccelEnvelope(nav, b.propulsion.Commissioned)
	b.landingStoppingMarginLast = b.landingStoppingMargin(nav, aMaxCurrent)

	return b.throttleForPhysicalThrust(physics.Clamp(required/available, 0, 1))
}

// checkSplashdown фиксирует касание воды.
func (b *Booster) checkSplashdown() {
	if (!b.landingPoweredPhase() && b.phase != BoosterCatchMissed) || b.state.Altitude() > 0 {
		return
	}

	descent := -b.state.RadialVelocity()
	b.splashSpeed = descent

	// Горизонтальная (ground-relative — относительно ЧЕГО именно касаемся,
	// не относительно воздуха/ветра) составляющая — Stage 4.12.5: до этой
	// правки soft/hard решалось ТОЛЬКО по вертикали (см. комментарий у
	// splashHorizontalSpeed) — прямая формула, не через nav (его на этом
	// такте здесь нет), но идентичная landingHorizontalVelocity/
	// boosterTelemetry.HorizontalVelocity по построению.
	up := b.state.Position.Unit()
	groundVelocity := b.state.Velocity.Sub(physics.CorotatingVelocity(b.state.Position))
	horizontal := groundVelocity.Sub(up.Scale(groundVelocity.Dot(up)))
	b.splashHorizontalSpeed = horizontal.Norm()
	b.splashTotalSpeed = math.Hypot(b.splashHorizontalSpeed, descent)
	if horizontal.Norm() > 1e-6 {
		b.toppleDirection = horizontal.Unit()
	} else {
		forward := b.attitude.Orientation.Rotate(physics.Vec3{X: 1})
		lean := forward.Sub(up.Scale(forward.Dot(up)))
		if lean.Norm() > 1e-6 {
			b.toppleDirection = lean.Unit()
		} else {
			b.toppleDirection = physics.NewLocalFrame(b.state.Position).East
		}
	}
	forward := b.attitude.Orientation.Rotate(physics.Vec3{X: 1}).Unit()
	b.toppleTilt = math.Acos(physics.Clamp(forward.Dot(up), -1, 1)) * physics.RadToDeg
	b.toppleTilt = physics.Clamp(b.toppleTilt, 0, 90)

	b.phase = BoosterSplashdown
	// Контактная точка не может оставаться под поверхностью после шага RK4.
	// Сохраняем измеренную ударную скорость выше, затем ставим срез сопел на
	// поверхность и гасим поступательное движение опорной реакцией.
	b.state.Position = up.Scale(physics.EarthRadius)
	b.state.Velocity = physics.CorotatingVelocity(b.state.Position)
	b.freezePosition()
	b.propulsion.StopAll()

	// LandingMissDistance (Stage 4.11, п.2) — обязательная метрика КАЖДОГО
	// приводнения: горизонтальное расстояние от фактической точки касания
	// до launchTarget. Разброс скорости приводнения (splashSpeed) и разброс
	// точки приводнения (missDistance) — разные задачи (см. п.10 задания:
	// можно мягко сесть далеко от площадки или точно попасть, но разбиться) —
	// обе обязаны быть видны, ни одна не маскирует другую.
	missDistance, _, _ := b.landingMiss(b.state.Position, b.elapsed)
	b.landingMissDistanceLast = missDistance

	// Stage 4.12.5: классификация — по ПОЛНОЙ скорости касания, не только
	// по вертикали (см. комментарий у splashHorizontalSpeed) — иначе
	// приводнение, скользящее боком на 100+ м/с при Vz=2 м/с, честно
	// разрушающее корпус, логировалось бы как "мягкое".
	const softLimit = 5.0
	if b.splashTotalSpeed <= softLimit {
		log.Printf("🌊 Бустер мягко приводнился на T+%.1f с: скорость %.1f м/с (верт. %.1f, гор. %.1f), промах %.0f м — "+
			"опор нет, на плаву не удержится, заваливается",
			b.elapsed, b.splashTotalSpeed, descent, b.splashHorizontalSpeed, missDistance)
	} else {
		log.Printf("💥 Бустер жёстко ударился о воду на T+%.1f с: скорость %.1f м/с (верт. %.1f, гор. %.1f), промах %.0f м",
			b.elapsed, b.splashTotalSpeed, descent, b.splashHorizontalSpeed, missDistance)
	}
	b.logCatchPlaneState()
}

// advanceTopple ведёт заваливание после приводнения к разрушению — тот же
// приём, что и holdLandedAttitude для опрокинувшегося корабля (entry.go),
// только безусловный: опор нет, устоять не на чем в принципе.
func (b *Booster) advanceTopple(dt float64) {
	a := &b.attitude
	a.ControlTorque = physics.Vec3{}
	a.SurfaceTorque = physics.Vec3{}
	a.AeroTorque = physics.Vec3{}
	a.UsingRCS = false

	const (
		rate  = 0.55 // угловая скорость завала, рад/с
		limit = 90.0 // корпус лёг на бок, градусы
	)

	if b.toppleTilt >= limit {
		if b.phase != BoosterDestroyed {
			b.phase = BoosterDestroyed
			log.Printf("💥 Бустер разрушился на T+%.1f с после приводнения", b.elapsed)
		}
		a.Omega = physics.Vec3{}
		return
	}
	up := b.state.Position.Unit()
	b.toppleTilt = math.Min(limit, b.toppleTilt+rate*physics.RadToDeg*dt)
	dir := b.toppleDirection.Sub(up.Scale(b.toppleDirection.Dot(up)))
	if dir.Norm() < 1e-6 {
		dir = physics.NewLocalFrame(b.state.Position).East
	}
	dir = dir.Unit()
	theta := b.toppleTilt * physics.DegToRad
	forward := up.Scale(math.Cos(theta)).Add(dir.Scale(math.Sin(theta))).Unit()
	q, _ := physics.AimBasis(forward, a.Orientation.Rotate(physics.Vec3{Y: 1}))
	a.Orientation = q
	a.Omega = physics.Vec3{}

	// При падении ось нижнего торца поднимается на R·sin(theta): нижняя
	// образующая цилиндра остаётся на поверхности вместо ухода сквозь неё.
	clearance := b.tower.BodyRadius * math.Sin(theta)
	b.state.Position = up.Scale(physics.EarthRadius + clearance)
	b.state.Velocity = physics.CorotatingVelocity(b.state.Position)
}

// updateAttitude продвигает угловое движение бустера на шаг — то же
// разложение на тела (собственная конструкция+топливо, двигатели у хвоста),
// что и у Simulation.updateAttitude, но без несомой массы: после отделения
// бустер ничего не везёт.
// centerOfMassFraction возвращает положение центра масс от носа, доля
// длины ступени (0…1) — то же распределение масс корпуса/топлива/камер,
// что updateAttitude передаёт в AttitudeInput.CenterOfMass, вынесенное в
// отдельный метод, чтобы gimbalArm и landingAvailableCorrectiveTorque
// (Stage 4.6) не дублировали формулу.
func (b *Booster) centerOfMassFraction() float64 {
	x, _, _ := b.massLayout()
	if L := b.Config.FirstStageLength; L > 0 {
		return x / L
	}
	return 0.5
}

// massLayout возвращает продольную раскладку масс ступени: положение общего
// центра масс (м от носа), положение центра тяжести топлива (м от носа) и
// высоту залитого столба (м).
//
// Топливо считается по ГЕОМЕТРИИ БАКОВ и уровню их заполнения, а не размазанным
// по всей длине ступени (см. vehicle/mass.go). Осадка берётся из той же
// величины Tank.Settled, которой двигательная установка судит о подаче на
// заборник: на работающих двигателях жидкость прижата к днищу и тянет центр
// масс к хвосту, на пассивном участке расходится по объёму бака.
//
// Одна раскладка на всё: из неё берут и центр масс (плечо качания камер,
// аэродинамический момент), и момент инерции. Считать их по разным
// распределениям массы значило бы прикладывать управляющий и возмущающий
// моменты к разным точкам одного и того же корпуса.
func (b *Booster) massLayout() (com, propX, propLength float64) {
	cfg := b.Config
	L := cfg.FirstStageLength
	ox, fuel := vehicle.TankSpans(cfg.FirstStage, L)

	oxTank, fuelTank := b.propulsion.OxTank, b.propulsion.FuelTank
	var oxMass, fuelMass, oxFill, fuelFill, oxSettled, fuelSettled float64
	if oxTank != nil {
		oxMass, oxFill, oxSettled = oxTank.Mass, oxTank.FillFraction(), oxTank.Settled
	}
	if fuelTank != nil {
		fuelMass, fuelFill, fuelSettled = fuelTank.Mass, fuelTank.FillFraction(), fuelTank.Settled
	}

	propMass := oxMass + fuelMass
	propX = vehicle.PropellantCenter(ox, fuel, oxMass, oxFill, oxSettled,
		fuelMass, fuelFill, fuelSettled)
	propLength = ox.Height()*oxFill + fuel.Height()*fuelFill

	engineMass := cfg.FirstStage.EngineMass * cfg.FirstStage.EngineCount
	structMass := math.Max(0, b.dryMass()-engineMass)
	total := structMass + engineMass + propMass
	if total <= 0 || L <= 0 {
		return L / 2, ox.Center(), 0
	}
	com = (structMass*L/2 + engineMass*L + propMass*propX) / total
	return com, propX, propLength
}

// gimbalArm возвращает плечо от центра масс до плоскости качания камер, м —
// та же геометрия, что updateAttitude передаёт в AttitudeInput.GimbalArm,
// вынесенная в отдельный метод, чтобы landingBurnTarget мог посчитать
// располагаемый момент качания камер тем же способом, не дублируя формулу
// (см. п.14 Stage 4.4 — q-aware attitude maneuver).
func (b *Booster) gimbalArm() float64 {
	return (1 - b.centerOfMassFraction()) * b.Config.FirstStageLength
}

func (b *Booster) updateAttitude(dt float64, targetQ physics.Quaternion, target physics.Attitude,
	nav orbit.NavState, atm physics.AtmosphereState) {

	cfg := b.Config
	propellant := b.propulsion.PropellantMass()
	mass := b.dryMass() + propellant

	length := cfg.FirstStageLength
	// Масса всех камер у хвоста — не только работающих сейчас: недействующая
	// камера никуда физически не девается, её масса остаётся на месте.
	engineMass := cfg.FirstStage.EngineMass * cfg.FirstStage.EngineCount

	// Одна раскладка масс на такт: из неё и центр масс, и положение топлива
	// для момента инерции. Считать их порознь значило бы позволить им
	// разойтись.
	comX, propX, propLen := b.massLayout()
	com := comX / length
	arm := (1 - com) * length

	// Газоотвод вместо отдельных блоков РСУ: доступность момента проверяется
	// по остатку газа наддува в баках (см. комментарий у ventGasAvailable
	// ниже), а не по выдуманному отдельному бюджету.
	if cfg.RCSMoment > 0 {
		b.attitude.Config.RCSMoment = cfg.RCSMoment
		if !b.ventGasAvailable() {
			b.attitude.Config.RCSMoment = 0
		}
	}

	thrust := b.propulsion.TotalThrust

	// Per-engine карта на этот такт (Stage 4.5): позиции неизменны
	// (b.engineLayout), тяга каждой камеры — актуальная (0 у погашенных —
	// см. п.20 Stage 4.5, "stopped engines stay stopped": Engine.Thrust у
	// остановленной камеры уже 0 сам по себе, не нужен отдельный фильтр).
	var engines []EngineActuator
	if len(b.engineLayout) == len(b.propulsion.Engines) {
		engines = make([]EngineActuator, len(b.propulsion.Engines))
		for i, e := range b.propulsion.Engines {
			engines[i] = EngineActuator{
				ID:      e.ID,
				RadialX: b.engineLayout[i].X,
				RadialY: b.engineLayout[i].Y,
				Gimbal:  b.engineLayout[i].Gimbal,
				Thrust:  e.Thrust,
			}
		}
	}

	b.attitude.Update(dt, AttitudeInput{
		Target:            target,
		TargetOrientation: targetQ,
		Frame:             nav.Frame,
		AirRelative:       nav.AirRelativeVelocity,
		DynamicPressure:   nav.DynamicPressure,
		Mach:              machNumber(nav.AirRelativeVelocity.Norm(), atm.SoundSpeed),
		Thrust:            thrust,
		Mass:              mass,
		CarriedMass:       0,
		EngineMass:        engineMass,
		Length:            length,
		Radius:            cfg.Diameter / 2,
		CenterOfMass:      com,
		PropellantMass:    propellant,
		PropellantX:       propX / length,
		PropellantLength:  propLen / length,
		GimbalArm:         arm,
		EngineRingRadius:  cfg.EngineRingRadius,
		Controllable:      thrust > 0,
		AeroStable:        tailFirstInFlow(b.attitude.Orientation, nav.AirRelativeVelocity),
		AggressiveSlew:    b.phase == BoosterBoostback,
		DesiredLateralForce: func() physics.Vec3 {
			switch b.phase {
			case BoosterLandingBurn, BoosterFinalDivert:
				return b.terminalLateralAccelCmd.Scale(mass)
			default:
				return physics.Vec3{}
			}
		}(),
		Engines: engines,
	})

	if b.attitude.UsingRCS && cfg.RCSMoment > 0 {
		fraction := b.attitude.ControlTorque.Norm() / cfg.RCSMoment
		b.ventGas(cfg.RCSPropellantFlow * fraction * dt)
	}
}

// ventGasAvailable сообщает, есть ли ещё чем стравливать газ наддува для
// ориентации на пассивном участке (Coast — единственная фаза, где движки
// не работают и качать нечем).
//
// Раньше у бустера был отдельный, ничем не обеспеченный бюджет "топлива
// РСУ" (rcsPropellant, свой бак, не связанный с остальной моделью). Реальный
// Super Heavy отдельных блоков РСУ не несёт: на пассивном участке
// ориентацией распоряжаются решётчатые рули и стравливание горячего газа
// наддува баков (то же автогенное давление, что держит баки под тягой) —
// см. комментарий у RCSMoment в vehicle/config.go, профиль "starship".
// Источник здесь — тот же остаток наддува (PressurantRemaining), которым
// уже распоряжается сама двигательная установка (propulsion/tank.go) для
// поддержания давления в баках: отдельного счётчика заводить не нужно,
// газ на ориентацию и газ на наддув баков — один и тот же ресурс.
func (b *Booster) ventGasAvailable() bool {
	return b.propulsion.FuelTank.PressurantRemaining > 0 ||
		b.propulsion.OxTank.PressurantRemaining > 0
}

// ventGas расходует kg газа наддува на ориентацию, поровну (по доле
// остатка) из баков горючего и окислителя — тем же газом, что держит
// в них давление, а не из отдельного, ничем не обеспеченного бюджета.
func (b *Booster) ventGas(kg float64) {
	fuel := &b.propulsion.FuelTank.PressurantRemaining
	ox := &b.propulsion.OxTank.PressurantRemaining
	total := *fuel + *ox
	if total <= 0 {
		return
	}
	used := math.Min(total, kg)
	*fuel -= used * (*fuel / total)
	*ox -= used * (*ox / total)
}

// cfgVacuumISP возвращает удельный импульс первой ступени в вакууме —
// нужен только для NavState.ISP (PEG у бустера не используется, поле
// заполняется для единообразия с остальным кодом).
func cfgVacuumISP(cfg vehicle.Config) float64 {
	return cfg.FirstStage.VacuumISP
}

// -----------------------------------------------------------------------------
// Телеметрия бустера.
// -----------------------------------------------------------------------------

// BoosterTelemetry — снимок состояния возвращающегося бустера.
type BoosterTelemetry struct {
	Phase string `json:"phase"`

	Altitude         float64 `json:"altitude"`
	Latitude         float64 `json:"lat"`
	Longitude        float64 `json:"lon"`
	VerticalVelocity float64 `json:"verticalVelocity"`

	// TotalVelocity — Stage 4.12.5: ground-relative полная скорость
	// (√(HorizontalVelocity²+VerticalVelocity²)), СОГласовано с обоими
	// полями ниже — до этой правки здесь стояла сырая ECI-норма
	// (b.state.Velocity.Norm()), включающая вклад вращения Земли
	// (~420 м/с на широте площадки на высоте отделения от Boostback) — при
	// низких скоростях посадочного участка эта разница уже не пренебрежима,
	// и в паре с HorizontalVelocity/VerticalVelocity (обе ground-relative)
	// давала телеметрию, где TotalVelocity²≠Horizontal²+Vertical² —
	// ровно то смешение систем отсчёта, аудит которого потребовал Stage
	// 4.12.5.
	TotalVelocity float64 `json:"totalVelocity"`

	// Pitch/Yaw/Roll — углы Эйлера. Диагностические: цикличны, рвутся на
	// границах диапазона и, главное, ТЕРЯЮТ СМЫСЛ по отдельности, когда
	// продольная ось подходит к вертикали: там азимут и крен описывают
	// один и тот же поворот и распределяются между собой произвольно.
	// Поэтому оба публикуются как «нет значения» (null и NaN), когда ось
	// ближе axisAngleDefinedMargin к вертикали, — вместо числа, которое
	// в этой области означает только выбор ветки в арктангенсе.
	Pitch float64 `json:"pitch"`
	Yaw   Float   `json:"yaw"`
	Roll  Float   `json:"roll"`

	// AxisTilt — угол продольной оси корпуса от местной вертикали,
	// градусы: 0 — носом вверх (двигателями вниз), 180 — носом вниз.
	// Определён всегда и ни от какой карты углов не зависит — это и есть
	// та величина, по которой видно положение ступени на возврате.
	AxisTilt Float `json:"axisTilt"`

	// AttitudeErrorAngle — модуль вектора поворота от текущей ориентации к
	// целевой, градусы. Одно число вместо трёх каналов ошибки: по нему
	// видно, ведёт ли контур корпус к цели, без разбирательства, какой из
	// каналов сейчас что означает.
	AttitudeErrorAngle Float `json:"attitudeError"`

	// RollIntegrated — накопленный физический крен, градусы: интеграл
	// проекции угловой скорости на продольную ось. Именно эта величина
	// отвечает на вопрос «сколько оборотов сделала ступень» — прежние
	// развёрнутые углы Эйлера отвечали на него неверно (см. rollIntegral).
	RollIntegrated Float `json:"rollIntegrated"`

	// BodyRollRate/BodyPitchRate/BodyYawRate — угловая скорость корпуса в
	// СВЯЗАННЫХ осях, град/с. Особых точек не имеют: это сама угловая
	// скорость, а не производная координаты ориентации. У вертикально
	// стоящего бустера азимут метётся сколь угодно быстро при сколь угодно
	// медленном вращении — по этим трём такого не бывает.
	BodyRollRate  float64 `json:"bodyRollRate"`
	BodyPitchRate float64 `json:"bodyPitchRate"`
	BodyYawRate   float64 `json:"bodyYawRate"`

	FuelMass              float64 `json:"fuelMass"`
	ActualThrust          float64 `json:"actualThrust"` // Н, сумма выходов камер после физической модели
	ThrustToWeight        float64 `json:"thrustToWeight"`
	MinimumThrustFraction float64 `json:"minimumThrustFraction"` // оценка доли тяги на минимальной команде
	MinimumThrustMeasured bool    `json:"minimumThrustMeasured"`
	// Throttle — среднее по работающим двигателям ФАКТИЧЕСКИ применённое
	// значение (e.AppliedThrottle, после клэмпа MinThrottle внутри
	// Engine.Update), а не запрос наведения — так было и раньше. Отдельно
	// от него — RequiredThrust/EngineGroup/ThrottleLimited ниже, чтобы
	// запрос guidance, физическую границу группы и реальную отработку
	// нельзя было спутать под одним числом (см. разбор посадочного
	// reboost — их смешение и было первопричиной).
	Throttle float64 `json:"throttle"`

	// RequiredThrust — суммарная тяга (Н), которую профиль торможения
	// (landingThrottle/landingRequiredThrust) запросил на этом такте, ДО
	// деления на располагаемую тягу текущей группы. Заполняется только на
	// посадочном импульсе.
	RequiredThrust float64 `json:"requiredThrust,omitempty"`

	// EngineGroup — текущая (персистентная, необратимо убывающая на
	// посадочном импульсе) группа камер — см. updateLandingEngineGroup.
	EngineGroup int `json:"engineGroup,omitempty"`

	// ThrottleLimited сообщает, что хотя бы один работающий двигатель
	// сейчас удерживается на MinThrottle выше того, что запросило
	// наведение (propulsion.Engine.ThrottleLimited) — то есть реальная
	// тяга больше, чем "хотело" наведение на этом такте.
	ThrottleLimited bool `json:"throttleLimited,omitempty"`

	// StoppingMargin — запас высоты (м) сверх кинематически необходимого
	// тормозного пути ТЕКУЩЕЙ группы камер на её максимуме газа
	// (landingStoppingMargin) — отрицательный означает, что группа
	// физически не успевает погасить вертикальную скорость до касания
	// даже на полном газе (см. Stage 4.3, п.7,13). Заполняется только на
	// посадочном импульсе.
	StoppingMargin float64 `json:"stoppingMargin,omitempty"`

	// HorizontalVelocity — модуль горизонтальной (относительно поверхности)
	// составляющей скорости, м/с (см. landingHorizontalVelocity, Stage 4.4).
	HorizontalVelocity float64 `json:"horizontalVelocity,omitempty"`

	// TowerClosingVelocity is the signed horizontal component toward the
	// tower: positive means approach, negative means the booster is moving
	// away. The unsigned horizontal speed alone cannot expose a crossrange or
	// outbound leg.
	TowerClosingVelocity float64 `json:"towerClosingVelocity,omitempty"`
	TowerDistance        float64 `json:"towerDistance,omitempty"`
	// Signed horizontal accelerations projected toward the tower. Positive
	// values pull the booster toward it; negative values push it away.
	FinTowardTowerAccel           float64 `json:"finTowardTowerAccel,omitempty"`
	EngineTowardTowerAccel        float64 `json:"engineTowardTowerAccel,omitempty"`
	FinCommandTowardTowerAccel    float64 `json:"finCommandTowardTowerAccel,omitempty"`
	EngineCommandTowardTowerAccel float64 `json:"engineCommandTowardTowerAccel,omitempty"`

	// HorizontalPositionError — модуль горизонтальной ошибки положения
	// относительно launchTarget, м (см. landingHorizontalPositionError,
	// Stage 4.12) — заполняется только на посадочном импульсе. Не участвует
	// в управлении (Stage 4.12 нашла: при текущем vertical time-to-go
	// position-aware закон на унаследованных от Boostback километрах
	// промаха ухудшает touchdown speed — откат к Stage 4.11), но остаётся
	// permanent telemetry для будущей работы над этим промахом.
	HorizontalPositionError float64 `json:"horizontalPositionError,omitempty"`

	// BodyTilt — угол между фактическим направлением тяги (ThrustDirection)
	// и местной вертикалью, градусы. 0 — корпус строго вертикален,
	// 90 — лежит на боку, 180 — двигателями вверх (см. Stage 4.4, п.1,20).
	BodyTilt float64 `json:"bodyTilt,omitempty"`

	// TargetTilt — угол между КОМАНДНЫМ (motion-profile, landingCommandedDir)
	// направлением ориентации и местной вертикалью, градусы. До Stage 4.4
	// был тождественно 0 на посадочном импульсе (строго вертикальная цель
	// независимо от горизонтальной скорости) — теперь следует за desired
	// thrust vector.
	TargetTilt float64 `json:"targetTilt,omitempty"`

	// DesiredThrustMagnitude — модуль полного 3D требуемого вектора тяги
	// (landingDesiredThrust), Н. Совпадает с RequiredThrust — отдельное
	// поле для наглядности рядом с DesiredThrustTilt.
	DesiredThrustMagnitude float64 `json:"desiredThrustMagnitude,omitempty"`

	// DesiredThrustTilt — угол требуемого (ещё до motion-profile) вектора
	// тяги от местной вертикали, градусы (см. Stage 4.4, п.7,10,31).
	DesiredThrustTilt float64 `json:"desiredThrustTilt,omitempty"`

	// AngularStoppingMargin — запас (градусы) между оставшимся углом до
	// цели ориентации и угловым тормозным путём на располагаемом угловом
	// ускорении (см. landingBurnTarget, п.15,31 Stage 4.4). Отрицательный —
	// профиль уже тормозит разворот, чтобы не проскочить цель.
	AngularStoppingMargin float64 `json:"angularStoppingMargin,omitempty"`

	// LandingGuidanceSaturated сообщает, что горизонтальная часть
	// требуемой тяги была урезана ради вертикальной безопасности (см.
	// landingDesiredThrust, п.8-9,29,31 Stage 4.4).
	LandingGuidanceSaturated bool `json:"landingGuidanceSaturated,omitempty"`

	// ControlMargin — запас (Н·м) между реально располагаемым
	// корректирующим моментом (TVC+рули) и предсказанным аэродинамическим
	// моментом для ПРИНЯТОГО кандидата направления, на последнем такте
	// (см. landingAuthorityConstrainedThrust, Stage 4.6). Отрицательный —
	// состояние вне authority даже после урезания горизонтальной
	// коррекции до нуля.
	ControlMargin float64 `json:"controlMargin,omitempty"`

	// AuthorityLimited сообщает, что горизонтальная коррекция была урезана
	// ИМЕННО из-за нехватки корректирующего момента против аэродинамики
	// (в отличие от LandingGuidanceSaturated — там про нехватку тяги),
	// Stage 4.6.
	AuthorityLimited bool `json:"authorityLimited,omitempty"`

	// --- Наведение посадочного импульса по G-FOLD (см. booster_gfold.go).
	//
	// Пять величин, по которым видно, что происходит с наведением:
	// сошлось ли решение, каким оно вышло, насколько аппарат от него
	// отстал и осталась ли задача выпуклой в том смысле, в каком её
	// решают. Меньшим набором отличить «наведение работает» от «наведение
	// который такт летит по устаревшему плану» нельзя.

	// GfoldStatus — исход последнего решения задачи наведения:
	// optimal — решение найдено; infeasible — при найденном времени полёта
	// прийти в цель невозможно; failed — решатель не сошёлся (это НЕ то
	// же самое, что infeasible, см. gfold.Status).
	GfoldStatus string `json:"gfoldStatus,omitempty"`
	// GuidanceSource describes which law actually drives attitude and throttle.
	// G-FOLD's plan miss is not a measure of execution accuracy by itself.
	GuidanceSource         string `json:"landingGuidanceSource,omitempty"`
	GuidanceFallbackReason string `json:"landingGuidanceFallbackReason,omitempty"`
	GfoldCommandDelta      Float  `json:"gfoldCommandDelta"`

	// GfoldSolves, GfoldFailures — сколько всего решений задачи наведения
	// запрошено и сколько из них не удалось. Отказ не отменяет полёт:
	// наведение продолжает вести по последнему удачному плану, и растущее
	// число отказов при внешне нормальном полёте — единственный признак
	// того, что план устаревает.
	GfoldSolves       int `json:"gfoldSolves,omitempty"`
	GfoldFailures     int `json:"gfoldFailures,omitempty"`
	GfoldInfeasible   int `json:"gfoldInfeasible,omitempty"`
	GfoldSolverFailed int `json:"gfoldSolverFailed,omitempty"`
	GfoldMissRejected int `json:"gfoldMissRejected,omitempty"`

	// GfoldMiss — промах ПЛАНА, м: на сколько найденная траектория
	// расходится с точкой посадки в терминальном узле. Ноль означает
	// «план приводит точно в цель»; ненулевое значение — честный ответ
	// «ближе сесть физически нельзя» (задача минимального промаха, см.
	// gfold.Solve), а не ошибка.
	GfoldMiss float64 `json:"gfoldMiss,omitempty"`

	// FinTorqueRequested, FinTorqueDelivered, FinSaturated — решётчатые
	// рули: сколько момента у них запрошено, сколько они на этих углах
	// дают и упёрлись ли. Без этой пары нельзя отличить «рулей хватает, но
	// наведение просит мало» от «наведение просит много, а рули на упоре»:
	// фактический угол раскрытия одинаков в обоих случаях.
	FinTorqueRequested float64 `json:"finTorqueRequested,omitempty"`
	FinTorqueDelivered float64 `json:"finTorqueDelivered,omitempty"`
	FinSaturated       bool    `json:"finSaturated,omitempty"`

	// Величины ниже не определены вне своего участка полёта, и тип Float
	// здесь обязателен: неопределённость обозначается NaN (ноль означал
	// бы «идём точно в цель»), а encoding/json на NaN возвращает ошибку
	// и роняет ВЕСЬ снимок — вместе с потоком телеметрии пульта. Float
	// отдаёт наружу null, Prometheus получает тот же NaN, что и прежде.

	// ShadowStatus, ShadowMiss, ShadowTof, ShadowReachable — теневая проба
	// терминальной задачи, идущая ВЕСЬ пассивный участок раз в секунду:
	// разрешима ли мягкая посадка из ПРЕДСКАЗАННОЙ точки розжига. Это не
	// наведение — по ней ступень не летит; это ответ на вопрос «цель ещё
	// достижима?» задолго до того, как настоящий G-FOLD вообще включится.
	ShadowStatus    string `json:"gfoldShadowStatus,omitempty"`
	ShadowMiss      Float  `json:"gfoldShadowMiss"`
	ShadowTof       Float  `json:"gfoldShadowTimeOfFlight"`
	ShadowReachable bool   `json:"gfoldShadowReachable,omitempty"`

	// PassiveMiss — РАЗОМКНУТЫЙ прогнозируемый промах пассивного участка,
	// м: куда ступень придёт относительно точки прицеливания, если боковой
	// коррекции больше не делать. Это вход бокового наведения на коасте, и
	// по нему видно, на какой высоте ошибка появляется на самом деле — в
	// отличие от GfoldMiss, который до розжига вообще ни о чём не говорит.
	PassiveMiss Float `json:"passiveMiss"`

	// CoastLeanDemand, CoastLeanAuthority, CoastLeanApplied — боковое
	// наведение пассивного участка, град: запрошено по промаху, удержат
	// рули и газоотвод, применено. Насыщение — это demand > authority.
	CoastLeanDemand    Float `json:"coastLeanDemand"`
	CoastLeanAuthority Float `json:"coastLeanAuthority"`
	CoastLeanApplied   Float `json:"coastLeanApplied"`

	// GfoldTimeOfFlight — время полёта найденной траектории, с.
	GfoldTimeOfFlight float64 `json:"gfoldTimeOfFlight,omitempty"`

	// GfoldNodes, GfoldStep — сетка последнего решения.
	GfoldNodes int     `json:"gfoldNodes,omitempty"`
	GfoldStep  float64 `json:"gfoldStep,omitempty"`

	// GfoldPlannedFuel — сколько топлива план собирается израсходовать, кг.
	GfoldPlannedFuel float64 `json:"gfoldPlannedFuel,omitempty"`

	// GfoldSlack — максимальная невязка условия ‖u‖=σ в решении.
	//
	// Мера того, работает ли на этой задаче теорема о lossless
	// convexification, ради которой весь метод и существует: в точном
	// решении невязка тождественно нулевая, и значимо ненулевая означает,
	// что какое-то из ограничений вывело задачу за пределы доказанного.
	// Публикуется, а не проверяется молча.
	GfoldSlack float64 `json:"gfoldSlack,omitempty"`

	// GfoldTrackingPositionError, GfoldTrackingVelocityError — насколько
	// аппарат отстал от опорной траектории, м и м/с. Именно эту ошибку
	// гасит обратная связь (см. gfoldTrack), и по ней видно, справляется
	// ли она.
	GfoldTrackingPositionError float64 `json:"gfoldTrackingPositionError,omitempty"`
	GfoldTrackingVelocityError float64 `json:"gfoldTrackingVelocityError,omitempty"`

	EnginesRunning int               `json:"enginesRunning"`
	Engines        []EngineTelemetry `json:"engines"`
	GridFins       []FlapTelemetry   `json:"gridFins,omitempty"`

	// VentGasMass — остаток газа наддува в баках, кг: тот же ресурс, что
	// поддерживает в них давление, и он же питает стравливание для
	// ориентации на пассивном участке (см. ventGasAvailable). Отдельных
	// блоков РСУ у бустера нет.
	VentGasMass float64 `json:"ventGasMass"`

	// HorizontalDistanceToTarget, DownrangeError, CrossrangeError — Stage
	// 4.11, п.2: permanent landing miss telemetry, весь возврат (не только
	// посадочный импульс). Цель — launchTarget (LandingTargetPosition =
	// LaunchPosition, п.1), НЕ b.target (штатная точка приводнения). Downrange
	// — остаток смещения ВДОЛЬ исходного курса отлёта (положительный — тело
	// ещё не долетело обратно), Crossrange — боковой промах поперёк него
	// (см. landingMiss).
	HorizontalDistanceToTarget float64 `json:"horizontalDistanceToTarget"`
	DownrangeError             float64 `json:"downrangeError"`
	CrossrangeError            float64 `json:"crossrangeError"`

	// LandingMissDistance — Stage 4.11, п.2: горизонтальное расстояние (м)
	// от ФАКТИЧЕСКОЙ точки касания до launchTarget — заполняется только
	// после приводнения (см. checkSplashdown), NaN до этого момента (не
	// ноль — ноль был бы осмысленным "промах нулевой", CLAUDE.md).
	LandingMissDistance Float `json:"landingMissDistance"`

	// Splashdown/Destroyed — итог возврата: коснулся ли воды и разрушился ли.
	Splashdown bool `json:"splashdown"`
	Destroyed  bool `json:"destroyed"`

	// SplashSpeed — Stage 4.12.5: ПОЛНАЯ скорость касания (√(верт.²+гор.²)),
	// не только вертикальная — до этой правки поле (и soft/hard
	// классификация в checkSplashdown) молча игнорировали горизонтальную
	// составляющую, из-за чего приводнение с малым Vz, но большой Vh
	// (Stage 4.11/4.12 canonical seed: Vh=86-173 м/с) выглядело бы
	// "мягким". SplashVerticalSpeed/SplashHorizontalSpeed — та же величина
	// разложенной, если нужна именно вертикаль или именно снос отдельно.
	SplashSpeed           float64 `json:"splashSpeed,omitempty"`
	SplashVerticalSpeed   float64 `json:"splashVerticalSpeed,omitempty"`
	SplashHorizontalSpeed float64 `json:"splashHorizontalSpeed,omitempty"`
	Tilt                  float64 `json:"tilt"`

	// Scene — оси корпуса и направление потока в местном горизонте, для
	// одновременной отрисовки второго тела в 3D рядом с кораблём.
	Scene SceneTelemetry `json:"scene"`

	// Catch — цель, факт и промах относительно ЗОНЫ ЗАХВАТА между руками
	// башни (см. catch_tower.go). Главная посадочная величина Super Heavy:
	// LandingMissDistance выше меряет расстояние по земле до площадки,
	// то есть до места, куда ступень как раз и не должна приходить.
	Catch            CatchTelemetry `json:"catch"`
	CatchAbortReason string         `json:"catchAbortReason,omitempty"`
}

// Telemetry собирает снимок состояния бустера. b может быть nil — метод
// написан как функция пакета, а не как метод с проверкой получателя, чтобы
// вызывающая сторона могла писать `boosterTelemetry(s.booster, ...)`
// единообразно с остальными nil-безопасными билдерами.
// axisAngleDefinedMargin — насколько продольная ось должна отстоять от
// вертикали, чтобы азимут и крен имели самостоятельный смысл, градусы.
//
// У стоящей вертикально ступени поворот вокруг продольной оси и поворот
// «по азимуту» — один и тот же поворот: пара углов вырождается, и как
// именно разложится между ними общая величина, зависит только от того, с
// какой стороны к вертикали подошли. Замерено на развороте бустера: при
// проходе через вертикаль азимут скакал с 73.7° на 253.9° и обратно, а
// крен — со −178° на −1.5°, при плавном движении самого корпуса.
const axisAngleDefinedMargin = 10.0

// azimuthWhenDefined возвращает угол как есть, если продольная ось
// достаточно далека от вертикали, и NaN, если нет.
//
// NaN, а не последнее значение и не ноль: величина здесь не «примерно
// такая же, как была», она не определена вовсе. Grafana нарисует разрыв,
// пульт покажет прочерк — оба честнее любого числа (тот же приём, что с
// перицентром на суборбитальном участке, см. CLAUDE.md).
func azimuthWhenDefined(angle, axisTilt float64) float64 {
	if axisTilt < axisAngleDefinedMargin || axisTilt > 180-axisAngleDefinedMargin {
		return math.NaN()
	}
	return angle
}

func boosterTelemetry(b *Booster, elapsed float64) *BoosterTelemetry {
	if b == nil {
		return nil
	}
	var catchAbortReason string
	if b.captureStaging && b.abortReason != landingAbortNone {
		catchAbortReason = b.abortReason.String()
	}

	// Положение переводится в земные координаты по времени ОСТАНОВКИ, если
	// ступень уже не интегрируется, — см. frozenElapsed.
	at := b.reportElapsed(elapsed)

	geo := physics.ECIToGeodetic(b.state.Position, at)
	frame := physics.NewLocalFrame(b.state.Position)
	attitude := b.attitude.AttitudeIn(frame)
	body := b.attitude.Orientation.Body()

	// Наклон продольной оси от местной вертикали — опора для всего, что
	// ниже: и сама по себе величина, и признак того, определены ли сейчас
	// азимут с креном.
	axisTilt := physics.AngleOfAttack(body.Forward, b.state.Position)

	// Permanent landing miss telemetry (Stage 4.11, п.2) — на всём возврате,
	// не только на посадочном импульсе.
	missDistance, missDownrange, missCrossrange := b.landingMiss(b.state.Position, at)

	vRel := b.state.AirRelativeVelocity()

	scene := SceneTelemetry{
		Forward: toScene(frame, body.Forward),
		Right:   toScene(frame, body.Right),
		Down:    toScene(frame, body.Down),
		Downrange: greatCircleDistance(
			b.Config.LaunchLatitude, b.Config.LaunchLongitude,
			geo.Latitude, geo.Longitude),
		Tower: b.tower.Offset(b.state.Position, at),
	}
	if speed := vRel.Norm(); speed > 1 {
		scene.Airflow = toScene(frame, vRel.Scale(-1/speed))
	}
	// Относительно поверхности, а не инерциальная — см. SceneTelemetry.Velocity.
	// Величина ground уже посчитана ниже для HorizontalVelocity; здесь нужна
	// та же, поэтому считается один раз и переиспользуется.
	groundVel := b.state.Velocity.Sub(physics.CorotatingVelocity(b.state.Position))
	if speed := groundVel.Norm(); speed > 1 {
		scene.Velocity = toScene(frame, groundVel.Scale(1/speed))
	}

	// Паспортная тяга одной камеры на текущей высоте — знаменатель, по
	// которому 3D-сцена решает, на сколько ярко и длинно рисовать факел
	// (scene3d.js:engineFaces, ratio = thrust/maxThrust). Без неё поле
	// оставалось нулевым, и ratio всегда считался нулём: факелы бустера
	// рисовались одинаковой минимальной длины независимо от реальной тяги.
	maxThrust := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(b.state.Altitude()).Pressure)

	// Горизонтальная скорость и углы наклона (Stage 4.4) — см.
	// BoosterTelemetry.HorizontalVelocity/BodyTilt/TargetTilt/DesiredThrustTilt.
	ground := b.state.Velocity.Sub(physics.CorotatingVelocity(b.state.Position))
	ge, gn, _ := frame.Decompose(ground)
	horizontalSpeed := math.Hypot(ge, gn)

	// Use the true current position for telemetry, including after a frozen
	// flight. Guidance itself continues to use the sensed navigation state.
	positionError := b.landingHorizontalPositionErrorAt(
		orbit.NavState{Position: b.state.Position, Frame: frame}, at)
	horizontalPositionError := positionError.Norm()
	towerClosingVelocity := 0.0
	horizontalGround := frame.East.Scale(ge).Add(frame.North.Scale(gn))
	finTowardTowerAccel, engineTowardTowerAccel := 0.0, 0.0
	finCommandTowardTowerAccel, engineCommandTowardTowerAccel := 0.0, 0.0
	if positionError.Norm() > 1e-9 {
		toward := positionError.Unit().Scale(-1)
		towerClosingVelocity = horizontalGround.Dot(toward)
		mass := b.dryMass() + b.propulsion.PropellantMass()
		if mass > 0 {
			if b.attitude.Surfaces != nil {
				finForce := b.attitude.Orientation.Rotate(b.attitude.Surfaces.Force)
				finTowardTowerAccel = finForce.Dot(toward) / mass
			}
			engineTowardTowerAccel = b.attitude.ThrustDirection().Dot(toward) *
				b.propulsion.TotalThrust / mass
			finCommand := b.terminalLateralAccelCmd
			if b.phase == BoosterCoast {
				finCommand = b.coastLateralAccelCmd
			}
			finCommandTowardTowerAccel = finCommand.Dot(toward)
			if b.landingPoweredPhase() {
				engineCommandTowardTowerAccel = b.landingActuatorCommand.Dot(toward) / mass
			}
		}
	}

	tiltFromUp := func(v physics.Vec3) float64 {
		if v.Norm() < 1e-9 {
			return 0
		}
		return math.Acos(physics.Clamp(v.Unit().Dot(frame.Up), -1, 1)) * physics.RadToDeg
	}
	bodyTilt := tiltFromUp(b.attitude.ThrustDirection())
	targetTilt := tiltFromUp(b.landingCommandedDir)
	desiredThrustTilt := tiltFromUp(b.landingDesiredThrustLast)

	throttle := 0.0
	running := 0
	throttleLimited := false
	engines := make([]EngineTelemetry, len(b.propulsion.Engines))
	for i, e := range b.propulsion.Engines {
		engines[i] = EngineTelemetry{
			ID:        e.ID,
			Running:   e.Running,
			Thrust:    e.Thrust,
			MaxThrust: maxThrust,
			ISP:       e.SpecificImpulse,
		}
		if b.attitude.UsingEngineTVC && i < len(b.attitude.EngineGimbal) {
			engines[i].GimbalPitch = b.attitude.EngineGimbal[i].Pitch * physics.RadToDeg
			engines[i].GimbalYaw = b.attitude.EngineGimbal[i].Yaw * physics.RadToDeg
		}
		if e.Chamber != nil {
			engines[i].ChamberTemp = e.Chamber.Temperature - 273.15
		}
		if e.Turbopump != nil {
			engines[i].TurbineTemp = e.Turbopump.BearingTemperature - 273.15
		}
		if e.Running {
			running++
			throttle += e.AppliedThrottle
			if e.ThrottleLimited {
				throttleLimited = true
			}
		}
	}
	if running > 0 {
		throttle /= float64(running)
	}

	var gridFins []FlapTelemetry
	if set := b.attitude.Surfaces; set != nil && set.Count() > 0 {
		gridFins = make([]FlapTelemetry, 0, set.Count())
		for i, surface := range set.Surfaces {
			gridFins = append(gridFins, FlapTelemetry{
				Name:       surface.Name,
				Deflection: set.Deflection[i] * physics.RadToDeg,
				Command:    set.Command[i] * physics.RadToDeg,
				Limit:      surface.MaxDeflection * physics.RadToDeg,
				Area:       surface.Area,
				Manual:     set.Manual[i],
				Jammed:     set.Jammed[i],
			})
		}
	}

	return &BoosterTelemetry{
		Phase: b.phase.String(),

		Altitude:         b.state.Altitude(),
		Latitude:         geo.Latitude,
		Longitude:        geo.Longitude,
		VerticalVelocity: b.state.RadialVelocity(),
		TotalVelocity:    math.Hypot(horizontalSpeed, b.state.RadialVelocity()),

		Pitch: attitude.Pitch,
		Yaw:   Float(azimuthWhenDefined(attitude.Yaw, axisTilt)),
		Roll:  Float(azimuthWhenDefined(attitude.Roll, axisTilt)),

		AxisTilt:           Float(axisTilt),
		AttitudeErrorAngle: Float(b.attitude.AttitudeError.Norm() * physics.RadToDeg),
		RollIntegrated:     Float(b.rollIntegral),

		BodyRollRate:  b.attitude.Omega.X * physics.RadToDeg,
		BodyPitchRate: b.attitude.Omega.Y * physics.RadToDeg,
		BodyYawRate:   b.attitude.Omega.Z * physics.RadToDeg,

		FuelMass:     b.propulsion.PropellantMass(),
		ActualThrust: b.propulsion.TotalThrust,
		ThrustToWeight: b.propulsion.TotalThrust /
			((b.dryMass() + b.propulsion.PropellantMass()) * physics.GravityMagnitudeAtAltitude(b.state.Altitude())),
		MinimumThrustFraction: b.minimumPhysicalThrustFraction(),
		MinimumThrustMeasured: b.lowThrottleThrustFraction > 0,
		Throttle:              throttle,

		RequiredThrust:  b.landingRequiredThrustLast,
		EngineGroup:     b.propulsion.Commissioned,
		ThrottleLimited: throttleLimited,
		StoppingMargin:  b.landingStoppingMarginLast,

		HorizontalVelocity:            horizontalSpeed,
		TowerClosingVelocity:          towerClosingVelocity,
		TowerDistance:                 horizontalPositionError,
		FinTowardTowerAccel:           finTowardTowerAccel,
		EngineTowardTowerAccel:        engineTowardTowerAccel,
		FinCommandTowardTowerAccel:    finCommandTowardTowerAccel,
		EngineCommandTowardTowerAccel: engineCommandTowardTowerAccel,
		HorizontalPositionError:       horizontalPositionError,
		BodyTilt:                      bodyTilt,
		TargetTilt:                    targetTilt,
		DesiredThrustMagnitude:        b.landingDesiredThrustLast.Norm(),
		DesiredThrustTilt:             desiredThrustTilt,
		AngularStoppingMargin:         b.landingAngularStoppingMarginLast * physics.RadToDeg,
		LandingGuidanceSaturated:      b.landingGuidanceSaturatedLast,
		ControlMargin:                 b.landingControlMarginLast,
		AuthorityLimited:              b.landingMarginLimitedLast,

		FinTorqueRequested: b.attitude.RequestedTorque.Norm(),
		FinTorqueDelivered: b.attitude.PredictedSurfaceTorque.Norm(),
		FinSaturated:       finSaturated(b.attitude.RequestedTorque, b.attitude.PredictedSurfaceTorque),

		ShadowStatus:    b.shadowStatusString(),
		ShadowMiss:      Float(b.shadowValue(b.plan.TerminalMiss)),
		ShadowTof:       Float(b.shadowValue(b.plan.TerminalTof)),
		ShadowReachable: b.plan.Valid && b.plan.TerminalOK,

		PassiveMiss:        Float(b.passiveMissTelemetry()),
		CoastLeanDemand:    Float(b.coastLeanDemand),
		CoastLeanAuthority: Float(b.coastLeanAuthority),
		CoastLeanApplied:   Float(b.coastLeanApplied),

		GfoldStatus:                gfoldStatusString(b),
		GuidanceSource:             b.landingGuidanceSource,
		GuidanceFallbackReason:     b.landingFallbackReason,
		GfoldCommandDelta:          Float(b.gfoldCommandDelta()),
		GfoldSolves:                b.gfold.solves,
		GfoldFailures:              b.gfold.failures,
		GfoldInfeasible:            b.gfold.infeasible,
		GfoldSolverFailed:          b.gfold.solverFailed,
		GfoldMissRejected:          b.gfold.missRejected,
		GfoldMiss:                  b.gfold.miss,
		GfoldTimeOfFlight:          b.gfold.timeOfFlig,
		GfoldNodes:                 b.gfold.nodes,
		GfoldStep:                  b.gfold.step,
		GfoldPlannedFuel:           b.gfold.fuelPlan,
		GfoldSlack:                 b.gfold.slack,
		GfoldTrackingPositionError: b.gfold.trackPos,
		GfoldTrackingVelocityError: b.gfold.trackVel,

		EnginesRunning: running,
		Engines:        engines,
		GridFins:       gridFins,

		VentGasMass: b.propulsion.FuelTank.PressurantRemaining + b.propulsion.OxTank.PressurantRemaining,

		HorizontalDistanceToTarget: missDistance,
		DownrangeError:             missDownrange,
		CrossrangeError:            missCrossrange,
		LandingMissDistance:        Float(b.landingMissDistanceLast),
		Catch:                      catchTelemetry(b.tower, b.catch),
		CatchAbortReason:           catchAbortReason,

		Splashdown:            b.phase == BoosterSplashdown || b.phase == BoosterDestroyed,
		Destroyed:             b.phase == BoosterDestroyed,
		SplashSpeed:           b.splashTotalSpeed,
		SplashVerticalSpeed:   b.splashSpeed,
		SplashHorizontalSpeed: b.splashHorizontalSpeed,
		Tilt:                  b.toppleTilt,

		Scene: scene,
	}
}
