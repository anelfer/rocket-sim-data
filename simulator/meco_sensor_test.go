package simulator

import (
	"testing"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/vehicle"
)

// -----------------------------------------------------------------------------
// MECO по остатку топлива — на показании датчика.
//
// Настоящего прямого измерения массы в баке не существует физически
// (см. propulsion.DefaultPropellantSensor): решение о выключении двигателей
// по резерву топлива обязано опираться на показание датчика, а не на
// истинную массу, которую в реальности борт не знает. Задержка датчика
// может сдвинуть момент срабатывания, но она обязана оставаться в разумных,
// явно заданных пределах, а не быть непредсказуемо большой.
// -----------------------------------------------------------------------------

func TestMECOFiresWithinSensorTolerance(t *testing.T) {
	sim := NewSimulationWithSeed(vehicle.StarshipConfig(), DefaultTimeConfig(), 1)

	// Порог резерва искусственно поднят почти к полной заправке: так порог
	// по остатку заведомо срабатывает первым (раньше цели по скорости и
	// высоте), и тест не зависит от того, какой профиль полёта выбран
	// по умолчанию и на каком запасе топлива тот в норме завершается.
	sim.Config.FirstStage.FuelReserve = sim.state.FuelMass * 0.98
	step := sim.Time.Step

	trueCrossingTime, sensedCrossingTime := -1.0, -1.0

	for i := 0; i < 20000; i++ {
		// Резерв задан на момент отделения. До выключения основной группы
		// к нему добавляются расход за время задержки датчика и горячего
		// разделения. Порог надо снять до изменения состава работающих камер.
		threshold := sim.mecoReserveThreshold()
		trueFuel := sim.state.FuelMass
		elapsed := sim.elapsed
		sim.step(step)

		if trueCrossingTime < 0 && trueFuel <= threshold {
			trueCrossingTime = elapsed
		}
		// Датчик снимает показание в начале шага, до обновления фазы.
		if sim.sensedFuelMass <= threshold {
			sensedCrossingTime = elapsed
			if sim.phase != orbit.PhaseCoast1 || sim.mecoTime != elapsed {
				t.Fatalf("показание пересекло порог на T+%.2f с, фаза %s, MECO T+%.2f с",
					elapsed, sim.phase, sim.mecoTime)
			}
			if threshold <= sim.Config.FirstStage.FuelReserve {
				t.Fatal("MECO не учёл запаздывание датчика и расход при горячем разделении")
			}
			break
		}
		if sim.phase != orbit.PhaseFirstStage {
			t.Fatalf("первая ступень выключилась раньше порога на T+%.2f с", elapsed)
		}
	}

	if trueCrossingTime < 0 || sensedCrossingTime < 0 {
		t.Fatal("порог резерва топлива не был достигнут за время теста")
	}

	// Допуск ориентирован на постоянную времени датчика (1.5 с в
	// DefaultPropellantSensor) — задержка порядка нескольких постоянных
	// времени ожидаема и не является отказом, а вот расхождение на порядок
	// больше сигнализировало бы о выборе неверной сенсорной модели.
	const tolerance = 4.0
	diff := sensedCrossingTime - trueCrossingTime
	if diff < -tolerance || diff > tolerance {
		t.Errorf("порог резерва по датчику пройден на T+%.2f с, по истинному "+
			"остатку — на T+%.2f с; расхождение %.2f с вне допуска ±%.1f с",
			sensedCrossingTime, trueCrossingTime, diff, tolerance)
	}
	t.Logf("порог резерва: истинный T+%.2f с, по датчику T+%.2f с (расхождение %.2f с)",
		trueCrossingTime, sensedCrossingTime, diff)
}
