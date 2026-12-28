package simulator

import (
	"encoding/json"
	"maps"
	"testing"

	"rocketTelemetrySim/simulator/vehicle"
)

// Прогоняем только двигательную установку. Для проверки опроса приборов
// не требуется ни полный полёт, ни наведение на башню.
func advancePanelTestBooster(s *Simulation, publish bool) {
	s.mu.Lock()
	defer s.mu.Unlock()
	s.elapsed += s.Time.Step
	s.booster.elapsed = s.elapsed
	s.booster.propulsion.Update(s.Time.Step, 0.8, PropulsionEnvironment{
		Gravity: 9.8, AxialAcceleration: 10, StructureTemperature: 280,
	})
	if publish {
		s.telemetry = s.buildTelemetryLocked()
	}
}

func TestBoosterPanelSnapshot(t *testing.T) {
	newSim := func() *Simulation {
		s := NewSimulationWithSeed(vehicle.StarshipConfig(), DefaultTimeConfig(), 1)
		if s.BoosterControlSample() != nil {
			t.Fatal("пульт доступен до отделения")
		}
		s.ForceStageSeparation()
		s.runState = RunPaused
		return s
	}
	s, reference := newSim(), newSim()
	advancePanelTestBooster(s, true)
	advancePanelTestBooster(reference, false)
	e := s.booster.propulsion.PrimaryEngine()
	before := *e.Sensors.FuelPumpOutlet
	sample := s.BoosterControlSample()
	if _, ok := sample["turbopump.fuelPumpOutlet"]; !ok || !before.Fresh() {
		t.Fatal("нет нового отсчёта после такта модели")
	}
	for range 3 {
		s.mu.Lock()
		s.telemetry = s.buildTelemetryLocked() // публикация на паузе
		s.mu.Unlock()
		snap := s.ControlSnapshot()
		if !snap.BoosterAvailable || !maps.Equal(sample, snap.BoosterSample) || !maps.Equal(sample, s.BoosterControlSample()) {
			t.Fatal("показания на паузе зависят от чтения пульта")
		}
		if *e.Sensors.FuelPumpOutlet != before {
			t.Fatal("повторная публикация продвинула датчик")
		}
		delete(snap.BoosterSample, "turbopump.fuelPumpOutlet")
	}
	advancePanelTestBooster(s, true)
	advancePanelTestBooster(reference, false)
	if *e.Sensors.FuelPumpOutlet == before {
		t.Fatal("датчик не обновился при пошаговом выполнении")
	}
	if *e.Sensors.ShaftSpeed != *reference.booster.propulsion.PrimaryEngine().Sensors.ShaftSpeed {
		t.Fatal("сбор телеметрии изменил поток шума регулятора оборотов")
	}
	s.ResetRun()
	if s.BoosterControlSample() != nil || s.ControlSnapshot().BoosterAvailable {
		t.Fatal("показания предыдущего бустера пережили сброс")
	}
}

func TestBoosterPanelConcurrentRead(t *testing.T) {
	s := NewSimulationWithSeed(vehicle.StarshipConfig(), DefaultTimeConfig(), 1)
	s.ForceStageSeparation()
	done := make(chan struct{})
	go func() {
		defer close(done)
		for range 12 {
			advancePanelTestBooster(s, true)
		}
	}()
	for range 6 {
		snap := s.ControlSnapshot()
		if _, err := json.Marshal(snap); err != nil {
			t.Error(err)
		}
		if s.BoosterBoard() == nil || s.BoosterControlSample() == nil {
			t.Error("потерян пульт отделившегося бустера")
		}
	}
	<-done
}
