package simulator

import (
	"math"
	"testing"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
)

func coastTrimFixture(t *testing.T, mach float64) (*Booster, orbit.NavState) {
	t.Helper()
	const altitude = 15000.0
	position := physics.Vec3{X: physics.EarthRadius + altitude}
	speed := mach * physics.Atmosphere(altitude).SoundSpeed
	velocity := physics.CorotatingVelocity(position).Sub(position.Unit().Scale(speed))
	b := newTestBooster(t, position, velocity, 300)
	b.phase = BoosterCoast
	b.sensedFuelMass = b.propulsion.PropellantMass()
	b.attitude.Surfaces = b.gridFins
	b.gridFins.Deployed = true
	nav := orbit.NewNavState(position, velocity, physics.Vec3{}, b.dryMass()+b.sensedFuelMass, 0, 0, b.elapsed, orbit.PhaseEntry)
	return b, nav
}

// Диагностический V1 при 10° использует геометрические площади корпуса.
// Для этой модели боковая сила должна уменьшать промах.
func TestCoastLeanOpposesMiss(t *testing.T) {
	b, nav := coastTrimFixture(t, 2.5)
	// Косой поток требует спроецировать промах на плоскость поперёк скорости.
	speed := nav.AirRelativeVelocity.Norm()
	nav.AirRelativeVelocity = nav.AirRelativeVelocity.Add(nav.Frame.East.Scale(80)).Sub(nav.Frame.North.Scale(60)).Unit().Scale(speed)
	retro := nav.AirRelativeVelocity.Unit().Scale(-1)

	for _, c := range []struct {
		name       string
		east, nrth float64
	}{
		{"восток", 800, 0},
		{"север", 0, 800},
		{"юго-запад", -500, -500},
	} {
		miss := nav.Frame.East.Scale(c.east).Add(nav.Frame.North.Scale(c.nrth))
		lean := landingEntryLeanDir(miss, retro)
		if lean == (physics.Vec3{}) {
			t.Fatalf("промах на %s не дал направления отклонения", c.name)
		}

		if lean.Dot(miss) <= 0 {
			t.Errorf("промах на %s: нос отклонён не в сторону промаха (%.3f)",
				c.name, lean.Dot(miss.Unit()))
		}
		if d := math.Abs(lean.Dot(retro)); d > 1e-9 {
			t.Errorf("промах на %s: отклонение не перпендикулярно потоку (%.9f)", c.name, d)
		}

		// Сила по той же модели, что летает корпус. Сравнивается ПРИРОСТ
		// от отклонения, а не полная сила: полная — это прежде всего
		// осевое торможение вдоль потока, и его проекция на горизонталь
		// определяется наклоном траектории, а не работой наведения.
		radius := b.Config.Diameter / 2
		force := func(axis physics.Vec3) physics.Vec3 {
			return physics.BodyAeroForce(nav.DynamicPressure, 2.5,
				math.Pi*radius*radius, b.Config.FirstStageLength*b.Config.Diameter,
				nav.AirRelativeVelocity.Unit(), axis)
		}
		angle := 10 * physics.DegToRad
		leaned := retro.Scale(math.Cos(angle)).Add(lean.Scale(math.Sin(angle))).Unit()
		gain := force(leaned).Sub(force(retro))
		if gain.Dot(miss) >= 0 {
			t.Errorf("промах на %s: отклонение добавляет силу ПО промаху, а не против (%.1f Н)",
				c.name, gain.Dot(miss.Unit()))
		}
	}
}

// Отклонять корпус на шум прогноза нельзя: у самого минимума промах гуляет
// на метры, а отклонение стоит устойчивости и ресурса рулей.
func TestCoastLeanHasDeadband(t *testing.T) {
	retro := physics.Vec3{X: 1}
	for _, miss := range []physics.Vec3{{Y: 0.2, Z: 0.2}, {Y: math.NaN(), Z: math.NaN()}, {X: 100}} {
		if lean := landingEntryLeanDir(miss, retro); lean != (physics.Vec3{}) {
			t.Errorf("промах %v дал ложную команду %v", miss, lean)
		}
	}
}

// Independently trim the hull moment with the symmetric pair of fins.
// Balance their actual forces instead of repeating the small-angle inverse.
func TestCoastTrimAngleBalancedFins(t *testing.T) {
	for _, mach := range []float64{0.8, 2.5, 3.5} {
		for _, sign := range []float64{-1, 1} {
			b, nav := coastTrimFixture(t, mach)
			shape := physics.AeroShape{Length: b.Config.FirstStageLength, Radius: b.Config.Diameter / 2, CenterOfMass: b.centerOfMassFraction()}
			com := shape.CenterOfMass * shape.Length
			direction := nav.Frame.East.Scale(sign)
			// Keep the command below the force maximum even in thin subsonic air.
			demand := 3 * nav.DynamicPressure / nav.Mass
			b.coastLateralAccelCmd = direction.Scale(demand)
			angle := b.coastTrimAngle(nav, mach)
			if !(angle > 0 && angle < 5) {
				t.Fatalf("Mach %.1f small correction gave %.4f deg", mach, angle)
			}
			target, _ := b.boosterCoastTarget(nav, 0.05)
			axis := target.Rotate(physics.Vec3{X: 1})
			if math.Abs(axis.Dot(direction)-math.Sin(angle*physics.DegToRad)) > 1e-8 {
				t.Fatalf("Mach %.1f target does not lean into correction %+v", mach, direction)
			}

			// Orient the symmetric pair in the plane of the command.
			q, _ := physics.AimBasis(axis, nav.Frame.East)
			air := q.Conjugate().Rotate(nav.AirRelativeVelocity)
			bodyMoment := shape.AerodynamicTorque(nav.DynamicPressure, air, physics.Vec3{}, mach)
			fins := b.gridFins.Surfaces
			balance := func(deflection float64) (physics.Vec3, physics.Vec3) {
				f1, m1 := fins[0].ForceAndTorque(deflection, air, nav.DynamicPressure, mach, com)
				f2, m2 := fins[2].ForceAndTorque(-deflection, air, nav.DynamicPressure, mach, com)
				return q.Rotate(f1.Add(f2)), bodyMoment.Add(m1).Add(m2)
			}
			lo, hi := fins[0].MinDeflection, fins[0].MaxDeflection
			_, initial := balance(lo)
			for i := 0; i < 48; i++ {
				mid := (lo + hi) / 2
				_, residual := balance(mid)
				if initial.Z*residual.Z > 0 {
					lo = mid
				} else {
					hi = mid
				}
			}
			finForce, moment := balance((lo + hi) / 2)
			if !(moment.Norm() < 1e-5 && bodyMoment.Norm() > 1) {
				t.Fatalf("Mach %.1f missing trim, residual %+v hull %+v", mach, moment, bodyMoment)
			}
			hull := physics.BodyAeroForce(nav.DynamicPressure, mach, b.aeroFrontalArea(mach), b.aeroSideArea(), nav.AirRelativeVelocity.Unit(), axis)
			accel := hull.Add(finForce).Dot(direction) / nav.Mass
			t.Logf("Mach %.1f sign %.0f: angle %.3f, body %.6f, trimmed %.6f m/s²", mach, sign, angle, hull.Dot(direction)/nav.Mass, accel)
			if !(math.Abs(accel-demand) < 0.01*demand) {
				t.Fatalf("Mach %.1f got %.6f m/s² along command, want %.6f", mach, accel, demand)
			}
		}
	}
}

func TestCoastTrimAngleLimits(t *testing.T) {
	const mach = 2.5
	b, nav := coastTrimFixture(t, mach)
	if angle := b.coastTrimAngle(nav, mach); angle != 0 {
		t.Errorf("zero command gave %.4f deg", angle)
	}
	last := 0.0
	for _, a := range []float64{0.05, 0.1, 0.2, 0.4} {
		b.coastLateralAccelCmd = nav.Frame.East.Scale(a)
		if angle := b.coastTrimAngle(nav, mach); angle > last {
			last = angle
		} else {
			t.Fatalf("non-increasing trim %.4f after %.4f deg", angle, last)
		}
	}
	b.coastLateralAccelCmd = nav.Frame.East.Scale(100)
	saturated := b.coastTrimAngle(nav, mach)
	b.coastLateralAccelCmd = nav.Frame.East.Scale(200)
	if !(saturated > last && saturated < boosterCoastMaxOffset && saturated == b.coastTrimAngle(nav, mach)) {
		t.Fatalf("demand beyond peak gave %.4f deg", saturated)
	}
	nav.DynamicPressure = 0
	if angle := b.coastTrimAngle(nav, mach); angle != 0 {
		t.Errorf("zero dynamic pressure gave %.4f deg", angle)
	}
}

// Разомкнутость: прогнозируемый промах не должен зависеть от того, какое
// отклонение управление командует прямо сейчас. Иначе регулятор двигает
// собственную цель — довернул корпус, и прогноз показывает, что править
// больше нечего.
func TestPredictedMissIsOpenLoop(t *testing.T) {
	b, nav := boosterInCoast(t, 1)

	e1, n1, m1, t1 := b.planMissVector(nav)

	// Команда отклонения меняется на весь режимный диапазон...
	b.plan.Valid = true
	b.plan.MissEast, b.plan.MissNorth = 5000, 5000
	b.plan.PredictedMiss = math.Hypot(5000, 5000)

	e2, n2, m2, t2 := b.planMissVector(nav)
	if e1 != e2 || n1 != n2 || m1 != m2 || t1 != t2 {
		t.Errorf("прогноз промаха поехал за командой: %.3f/%.3f/%.3f/%.3f против %.3f/%.3f/%.3f/%.3f",
			e2, n2, m2, t2, e1, n1, m1, t1)
	}
}
