package simulator

import (
	"log"
	"math"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
)

// -----------------------------------------------------------------------------
// Увод от площадки.
//
// Посадка на башню — не единственный допустимый исход возврата, и попытка
// довести её любой ценой хуже отказа от неё. Ступень, которой физически не
// хватает высоты, тяги или топлива, приходит к башне не «почти севшей», а
// неуправляемой — с башней рядом. Настоящие носители в этом случае уводят
// аппарат в воду и садятся туда: точка теряется, площадка цела.
//
// Решение принимается не по одному признаку, а по совокупности состояния —
// достижимости мягкого касания при ЛЮБОЙ высоте розжига, остатку топлива
// против потребного по прогнозу, собираемости группы камер и разрешимости
// задачи терминальным наведением. Ни один из них по отдельности не
// достаточен: прогноз огрублён, отказ камеры может быть единственным, а
// наведение не находит решения и на секунду.
// -----------------------------------------------------------------------------

// landingAbortReason — причина отказа от штатной посадки.
type landingAbortReason int

const (
	// landingAbortNone — посадка идёт штатно.
	landingAbortNone landingAbortReason = iota

	// landingAbortUnreachable — мягкое касание недостижимо: либо прогноз
	// даёт удар при любой высоте розжига, либо уже начатый импульс на
	// полном газе не успевает погасить снижение до земли.
	landingAbortUnreachable

	// landingAbortFuel — топлива меньше, чем требует прогноз посадки.
	landingAbortFuel

	// landingAbortEngines — не собрать даже терминальную группу камер.
	landingAbortEngines

	// landingAbortGuidance — терминальное наведение подряд не находит
	// решения: задача посадки в эту точку неразрешима.
	landingAbortGuidance

	landingAbortCaptureCorridor
	landingAbortCaptureTimeout
	landingAbortCaptureLink
)

func (r landingAbortReason) String() string {
	switch r {
	case landingAbortUnreachable:
		return "мягкое касание недостижимо при любой высоте розжига"
	case landingAbortFuel:
		return "топлива меньше потребного по прогнозу"
	case landingAbortEngines:
		return "не собрать терминальную группу камер"
	case landingAbortGuidance:
		return "терминальное наведение не находит решения"
	case landingAbortCaptureCorridor:
		return "выход из безопасного коридора захвата"
	case landingAbortCaptureTimeout:
		return "истекло время попытки захвата"
	case landingAbortCaptureLink:
		return "потеряна навигационная связь с башней"
	}
	return "штатно"
}

// landingAbortFuelMargin — во сколько раз остаток топлива должен превышать
// потребный по прогнозу, чтобы посадка считалась обеспеченной. Прогноз не
// видит ни бокового выноса наведения, ни ветра, ни разброса тяги; полтора
// раза — тот запас, на котором эти неучтённые статьи ещё помещаются.
const landingAbortFuelMargin = 1.5

// landingAbortGuidanceFailures — сколько ПОДРЯД неудачных решений
// терминального наведения считать отказом от задачи, а не разовым сбоем.
//
// Считать надо именно подряд идущие: общий счётчик отказов (g.failures)
// растёт за весь полёт и никогда не сбрасывается — по нему увод объявлялся
// бы у любой ступени, у которой наведение хоть раз не сошлось.
const landingAbortGuidanceFailures = 12

// landingAbortDivertRange — на сколько метров от площадки уводится точка
// приводнения. Порядок величины — безопасное удаление от стартового
// комплекса при разрушении ступени о воду.
const landingAbortDivertRange = 5000.0

// landingAbortMinAltitude — ниже этой высоты увод уже не объявляется:
// разворачивать задачу в последние секунды поздно, а начатое торможение к
// башне лучше довести, чем бросить.
const landingAbortMinAltitude = 2000.0

// landingAimPoint — точка, в которую целится терминальное наведение:
// площадка при штатной посадке, точка увода после отказа от неё.
//
// Метрика промаха (landingMiss) сознательно остаётся привязанной к
// площадке: увод — это и есть промах, и прятать его за подменой точки
// отсчёта нельзя.
func (b *Booster) landingAimPoint() physics.Geodetic {
	if b.abortReason != landingAbortNone {
		return b.abortTarget
	}
	// Центр зоны захвата: те же координаты площадки, но НА ВЫСОТЕ ЗАХВАТА.
	//
	// Этой точкой задаётся начало отсчёта выпуклой задачи (см.
	// newLandingFrame), а конечное состояние в ней — начало координат.
	// Поэтому одной высоты здесь достаточно, чтобы терминальная задача
	// целилась в просвет между руками, а не в грунт под башней: ни одно
	// из ограничений задачи не нужно переписывать, сдвигается сама
	// система отсчёта.
	target := b.launchTarget
	target.Altitude += b.tower.CatchHeight
	return target
}

// landingGroundAimPoint — та же точка прицеливания, но на уровне грунта.
//
// Нужна там, где сравнивается БАЛЛИСТИЧЕСКИЙ прогноз падения: он по
// построению заканчивается на поверхности, и мерить его промах до
// приподнятой на три десятка метров цели значило бы добавлять к промаху
// постоянную вертикальную составляющую, которой в горизонтальном
// прицеливании нет.
func (b *Booster) landingGroundAimPoint() physics.Geodetic {
	if b.abortReason != landingAbortNone {
		return b.abortTarget
	}
	return b.launchTarget
}

// updateLandingAbort проверяет, остаётся ли штатная посадка физически
// достижимой, и при необходимости объявляет увод.
func (b *Booster) updateLandingAbort(nav orbit.NavState) {
	if b.abortReason != landingAbortNone {
		return
	}
	if b.phase != BoosterCoast && !b.landingPoweredPhase() {
		return
	}
	if nav.Altitude <= landingAbortMinAltitude {
		// A long divert is no longer reachable. Inhibit closure on a
		// sustained loss of powered guidance rather than retargeting the pad.
		if b.landingPoweredPhase() && !b.captureStaging && b.gfold.consecutiveFailures >= landingAbortGuidanceFailures && !b.gfoldCommandUsable() {
			b.abandonCapture(nav, landingAbortGuidance)
		}
		return
	}
	if vz, _ := descentComponents(nav); vz <= 0 {
		return
	}

	reason := b.abortTick.confirm(b.elapsed, b.landingAbortReason(nav))
	if reason == landingAbortNone {
		return
	}
	b.declareLandingAbort(nav, reason)
}

// landingAbortConfirmTime — сколько секунд признак увода обязан держаться
// НЕПРЕРЫВНО, прежде чем увод объявлен, с.
//
// Подтверждение появилось не для мягкости, а потому что решение
// необратимо, а признак считается прогнозом, у которого есть участки, где
// он ничего не значит. Сразу за апогеем снижение ещё единицы метров в
// секунду: прогноз пассивного участка экстраполирует восемьдесят
// километров падения по скорости, которой ещё нет, лестница поиска розжига
// не находит ни одной высоты, расход выходит любым. Замерено: на одном
// зерне из шести увод объявлялся на 82 км при снижении 10 м/с и остатке
// 182 т — после чего розжиг уезжал на 29 км, а промах за полтора
// километра.
//
// Пять секунд — это два-три пересчёта плана (landingPlanInterval) и сотня
// тактов проверки: достаточно, чтобы переходный признак успел пропасть, и
// ничтожно против того, что остаётся до розжига.
const landingAbortConfirmTime = 5.0

// abortConfirm — выдержка одной причины увода по модельному времени.
//
// У каждого источника своя: признаки считают разные проверки с разной
// частотой (потактовая landingAbortReason и посекундная planAbortReason),
// и общая выдержка означала бы, что несогласие одного источника сбрасывает
// отсчёт другому — тогда устойчивый признак не дозрел бы никогда.
type abortConfirm struct {
	reason landingAbortReason
	since  float64
}

// confirm пропускает причину увода, только если она держится непрерывно
// достаточно долго. Потеря камер подтверждения не требует: это не прогноз,
// а свершившийся факт.
func (c *abortConfirm) confirm(now float64, reason landingAbortReason) landingAbortReason {
	if reason == landingAbortNone {
		c.reason = landingAbortNone
		return landingAbortNone
	}
	if reason == landingAbortEngines {
		return reason
	}
	if reason != c.reason {
		c.reason = reason
		c.since = now
		return landingAbortNone
	}
	if now-c.since < landingAbortConfirmTime {
		return landingAbortNone
	}
	return reason
}

// landingAbortReason возвращает первую сработавшую причину увода.
func (b *Booster) landingAbortReason(nav orbit.NavState) landingAbortReason {
	// Камеры. Терминальная группа — последняя в посадочной
	// последовательности; если живых камер меньше, гасить снижение у самой
	// воды будет нечем.
	terminal := b.terminalLandingEngineCount()

	if b.landingPoweredPhase() {
		if live := b.propulsion.Commissioned - b.propulsion.EnginesOut; live < terminal {
			return landingAbortEngines
		}
	}

	// Наведение. Отказы считаются только там, где G-FOLD и ведёт полёт, —
	// на терминальной группе камер (gfoldApplicable). Раньше по этому
	// участку: до розжига и на больших группах терминальная задача
	// неразрешима ПО ПОСТРОЕНИЮ, её решения никто и не ждёт, а счётчик
	// отказов при этом рос — и увод объявлялся ещё на пассивном участке,
	// у полностью исправной ступени. Измерено: увод в первую же секунду
	// посадочного импульса, точка перенесена на пять километров, ступень
	// весь спуск летела к ней и пришла к воде с горизонтальной скоростью
	// в сотню метров в секунду.
	if b.gfoldApplicable(nav) &&
		b.gfold.consecutiveFailures >= landingAbortGuidanceFailures {
		return landingAbortGuidance
	}

	// Кинематика уже начатого импульса. Даунселект необратим: если ТЕКУЩАЯ
	// группа на полном газе больше не успевает погасить снижение до земли,
	// добавить камер уже нельзя, и посадка на башню перестала быть
	// достижимой — независимо от того, что показывает прогноз розжига
	// (он считает импульс от группы 13, а летим мы уже не на ней).
	if b.landingPoweredPhase() && b.propulsion.Commissioned > 0 {
		_, aMax := b.groupAccelEnvelope(nav, b.propulsion.Commissioned)
		if b.landingStoppingMargin(nav, aMax) < 0 {
			return landingAbortUnreachable
		}
	}

	// Дальше — признаки, которые считает прогноз розжига. Он описывает
	// импульс от НАЧАЛЬНОЙ группы камер (landingIgnitionGroup) и потому
	// имеет смысл только до розжига: после него группа уже другая, и тот
	// же прогноз описывал бы не тот полёт, который идёт.
	if b.phase != BoosterCoast {
		return landingAbortNone
	}

	ignition, feasible := b.landingBurnIgnitionAltitude(nav)
	if !feasible {
		return landingAbortUnreachable
	}

	// Топливо. Прогноз считает расход посадочного импульса от той самой
	// высоты розжига, которую сам же и назначил. Пока она не определена
	// (нулевая — ступень ещё не снижается), считать нечего.
	if ignition <= 0 {
		return landingAbortNone
	}
	p := b.predictLanding(nav, ignition, b.coastAngleOfAttack(nav), b.ignitionAlignDelay(nav))
	if p.Dry {
		return landingAbortFuel
	}
	if p.Ran && p.FuelUsed*landingAbortFuelMargin > b.sensedFuelMass {
		return landingAbortFuel
	}
	return landingAbortNone
}

// declareLandingAbort переносит точку посадки в воду и фиксирует причину.
//
// Направление увода — от площадки в сторону, откуда ступень идёт, то есть
// «не долететь». Это и самый дешёвый по топливу увод (гасить горизонтальную
// скорость приходится меньше, а не больше), и самый безопасный: траектория
// после отказа от посадки не проходит над стартовым комплексом.
func (b *Booster) declareLandingAbort(nav orbit.NavState, reason landingAbortReason) {
	if b.phase == BoosterFinalDivert && b.captureStaging {
		b.abandonCapture(nav, reason)
		return
	}
	b.abortReason = reason
	b.plan.Decision = landingAborted
	b.plan.Reason = reason
	b.abortAt = b.elapsed

	pad := physics.GeodeticToECEF(b.launchTarget)

	// Точка увода — та, куда ступень и так летит, а не назначенная в
	// стороне. Гнаться за точкой после того, как погоня объявлена
	// невозможной, — противоречие: именно эта погоня и съедает тягу,
	// которой не хватает на вертикаль. Увод означает «принять, где
	// окажусь», и единственное требование к этому месту — быть не ближе
	// разрешённого удаления от площадки.
	here := physics.ECIToECEF(nav.Position, b.elapsed)
	if impact, ft, ok := predictImpact(nav.Position, nav.Velocity,
		b.dryMass()+b.state.FuelMass, b.aeroFrontalArea(2.0),
		b.aeroSideArea(),
		b.coastAngleOfAttack(nav)); ok {
		here = physics.ECIToECEF(impact, b.elapsed+ft)
	}

	up := pad.Unit()
	away := here.Sub(pad)
	away = away.Sub(up.Scale(away.Dot(up)))
	// Keep the target offshore (positive launch azimuth) even if the
	// predicted impact lies behind the tower. Preserve crossrange.
	offshore := b.tower.along
	if offshore.Norm() < 0.9 {
		offshore = physics.NewLocalFrame(pad).East
	}
	away = away.Add(offshore.Scale(math.Max(0, landingAbortDivertRange-away.Dot(offshore))))
	divert := pad.Add(away)

	b.abortTarget = physics.ECEFToGeodetic(divert)
	b.abortTarget.Altitude = b.launchTarget.Altitude

	b.gfold.valid = false

	log.Printf("🛟 Бустер уходит от площадки на T+%.1f с: %s "+
		"(высота %.0f м, снижение %.0f м/с, остаток %.1f т) — "+
		"точка приводнения перенесена на %.0f м от площадки",
		b.elapsed, reason, nav.Altitude, -nav.RadialVelocity,
		b.propulsion.PropellantMass()/1000,
		away.Norm())
}

// abandonCapture ends a low-altitude approach. The remaining impulse controls
// descent to the surface without position feedback to the tower.
func (b *Booster) abandonCapture(nav orbit.NavState, reason landingAbortReason) {
	along, _, _ := b.tower.decompose(nav.Position, b.elapsed)
	alongSpeed := physics.ECIToECEF(nav.GroundRelativeVelocity, b.elapsed).Dot(b.tower.along)
	b.missedCaptureOverflight = along > -b.towerClearanceEdge() && alongSpeed < -b.tower.MaxHorizontal
	b.phase = BoosterCatchMissed
	b.abortReason = reason
	b.abortAt = b.elapsed
	b.abortTarget = physics.ECIToGeodetic(nav.Position, b.elapsed)
	b.abortTarget.Altitude = b.launchTarget.Altitude
	b.plan.Decision = landingAborted
	b.plan.Reason = reason
	b.gfold.valid = false
	b.terminalLateralAccelCmd = physics.Vec3{}
	log.Printf("🚫 Захват отменён на T+%.1f с: %s. Высота %.0f м, горизонтальная скорость %.1f м/с",
		b.elapsed, reason, nav.Altitude, landingHorizontalVelocity(nav).Norm())
}

// towerClearanceEdge includes the hull radius on either side of the tower.
func (b *Booster) towerClearanceEdge() float64 {
	return b.tower.TowerWidth/2 + b.tower.BodyRadius
}

func (b *Booster) towerOverflightHeight() float64 {
	return b.tower.TowerHeight + b.tower.BodyRadius + 3
}

func (b *Booster) missedCaptureVerticalAccel(nav orbit.NavState, descent, weightAccel float64) float64 {
	const responseTime = 0.5
	const contactSpeed = 2.0

	if b.missedCaptureOverflight {
		// Carry the existing horizontal motion past the tower above its top.
		target := physics.Clamp(0.7*(nav.Altitude-b.towerOverflightHeight()), -10, captureDescentMaxSpeed)
		return math.Max(weightAccel+(descent-target)*1.4, 0)
	}

	_, available := b.groupAccelEnvelope(nav, b.propulsion.Commissioned)
	braking := physics.Clamp(0.65*available, 0, 2.4)
	height := math.Max(nav.Altitude-math.Max(descent, 0)*responseTime, 0)
	brakingSpeed := math.Sqrt(contactSpeed*contactSpeed + 2*braking*height)
	target := math.Min(captureDescentMaxSpeed, brakingSpeed)
	feedforward := 0.0
	if brakingSpeed <= target && descent > 0 {
		feedforward = braking * descent / brakingSpeed
	}
	return math.Max(weightAccel+(descent-target)*1.2+feedforward, 0)
}

func (b *Booster) updateMissedCaptureEngines(nav orbit.NavState, dt float64) {
	if b.missedCaptureOverflight {
		const maxOverflightTime = 12.0
		along, _, _ := b.tower.decompose(nav.Position, b.elapsed)
		if along > -b.towerClearanceEdge() && b.elapsed-b.abortAt < maxOverflightTime {
			// Hold the larger group while acquiring clearance. Once above
			// the tower and rising, reduce thrust to avoid climbing on its floor.
			if nav.Altitude >= b.towerOverflightHeight() && nav.RadialVelocity > 0 {
				b.updateLandingEngineGroup(nav, dt)
			}
			return
		}
		b.missedCaptureOverflight = false
	}
	b.updateLandingEngineGroup(nav, dt)
	if nav.RadialVelocity <= 0 || b.propulsion.Commissioned <= 0 {
		return
	}
	// If the lowest throttle is still making the stage climb, end the
	// powered descent. This is a terminal state with no relight.
	minimum, _ := b.groupAccelEnvelope(nav, b.propulsion.Commissioned)
	if minimum > 0 {
		b.setEngineGroup(0)
		log.Printf("Двигатели выключены на T+%.1f с: минимальная тяга не позволяет снижаться после отмены захвата", b.elapsed)
	}
}

// checkReturnClearance is the long-range decision at engine cutoff. No
// short-range laser observations are assumed here. A later tower reply
// is independently required before closing the arms.
func (b *Booster) checkReturnClearance(nav orbit.NavState) {
	if b.returnChecked || b.abortReason != landingAbortNone {
		return
	}
	b.returnChecked = true
	t := b.tower
	if len(b.landingGroupIndices) == 0 || b.dryMass() <= 0 || b.sensedFuelMass <= 0 {
		b.declareLandingAbort(nav, landingAbortUnreachable)
		return
	}
	reason := landingAbortNone
	mass := b.dryMass() + b.sensedFuelMass
	thrust := b.attitude.ResultantThrust(b.propulsion.TotalThrust)
	forecast := boostbackRundownState(nav, b.sensedThrustDirection().Scale(thrust/mass), 0)
	miss, flight, ok := b.boostbackHandoverForecast(forecast, forecast.Time, b.ignitionAlignDelay(forecast))
	b.returnMiss = miss.Norm()
	// Propellant-limited velocity budget after atmospheric braking. Reserve
	// the terminal impulse before allowing an along/cross correction.
	isp := b.Config.FirstStage.SeaLevelISP
	dv := isp * physics.G0 * math.Log(mass/b.dryMass()) / landingPlanFuelMargin
	intercept, found := b.predictCoastIntercept(forecast, boostbackHandoverAltitude, 0, b.ignitionAlignDelay(forecast))
	descent := math.Max(0, -intercept.Velocity.Dot(intercept.Position.Unit()))
	brakeTime := 2 * boostbackHandoverAltitude / math.Max(descent, 1)
	available := dv - descent - physics.G0*brakeTime
	healthy := 0
	for _, i := range b.landingGroupIndices[0] {
		if !b.propulsion.Engines[i].BurnedThrough() {
			healthy++
		}
	}
	switch {
	case t.ArmCloseSpeed <= 0 || t.ArmTrackAccel <= 0 || t.ArmTrackSpeed <= 0 || t.ArmLength < t.ArmReach-t.TowerWidth/2 || t.ArmGap/2 >= t.BodyRadius+t.LugProjection:
		reason = landingAbortCaptureLink
	case healthy < b.terminalLandingEngineCount():
		reason = landingAbortEngines
	case !found || !ok || flight <= 0 || !miss.IsFinite():
		reason = landingAbortUnreachable
	case available <= 0:
		reason = landingAbortFuel
	case b.returnMiss > available*flight:
		reason = landingAbortUnreachable
	}
	if reason != landingAbortNone {
		b.declareLandingAbort(nav, reason)
		return
	}
	b.plan.Decision = landingCommitted
	log.Printf("Return clearance T+%.2f: predicted miss %.0f m, remaining correction budget %.1f m/s", b.elapsed, b.returnMiss, available)
}
