package simulator

import (
	"math/rand"
	"testing"

	"rocketTelemetrySim/control"
	"rocketTelemetrySim/simulator/propulsion"
	"rocketTelemetrySim/simulator/vehicle"
)

func TestManualEngineSettingsForAllGroups(t *testing.T) {
	props := StageProps{
		PropellantMass: 100000,
		EngineCount:    2,
		EngineConfig:   propulsion.RaptorConfig(),
		EngineGroups: []vehicle.EngineGroup{
			{Suffix: "V", Count: 1, Config: propulsion.RaptorVacuumConfig()},
		},
	}
	build := func(seed int64) *PropulsionSystem {
		return NewPropulsionSystem(props, rand.New(rand.NewSource(seed)), rand.New(rand.NewSource(seed+1)), 288)
	}
	for _, seed := range []int64{1, 983} {
		for i, e := range build(seed).Engines {
			cfg := props.EngineConfig
			if i >= props.EngineCount {
				cfg = props.EngineGroups[0].Config
			}
			if e.Turbopump.Config != cfg.Turbopump || e.Chamber.Config != cfg.Chamber {
				t.Fatalf("seed %d altered nominal engine %s", seed, e.ID)
			}
		}
	}
	m := vehicle.DefaultManualSettings()
	m.Combustion, m.FuelPump, m.OxPump = 0.96, 0.91, 1.02
	m.RotorImbalance, m.GasGenerator = 0, 0.95
	m.ChamberNoise, m.EngineSensors = 0, 0
	props.Manual = m
	for i, e := range build(1).Engines {
		cfg := props.EngineConfig
		if i >= props.EngineCount {
			cfg = props.EngineGroups[0].Config
		}
		tp := e.Turbopump
		if tp.FuelPump.Config.Efficiency != cfg.Turbopump.FuelPump.Efficiency*m.FuelPump ||
			tp.OxPump.Config.Efficiency != cfg.Turbopump.OxPump.Efficiency*m.OxPump ||
			tp.Config.RotorImbalance != 0 ||
			tp.Config.GasGeneratorFlow != cfg.Turbopump.GasGeneratorFlow*m.GasGenerator ||
			e.Chamber.CStarEfficiency != cfg.Chamber.BaselineCStarEfficiency*m.Combustion {
			t.Errorf("%s did not get the requested engine parameters", e.ID)
		}
		e.Chamber.MeanPressure = cfg.Chamber.NominalPressure
		e.Chamber.UpdateOscillations(0.002, control.ChamberOverrides{})
		if e.Chamber.Pressure != e.Chamber.MeanPressure {
			t.Errorf("noise disabled but pressure changed on %s", e.ID)
		}
		want := propulsion.DefaultSpeedSensor(4000).WithErrorScale(0)
		if e.Sensors.ShaftSpeed.Config != want {
			t.Errorf("%s did not get the requested sensor settings", e.ID)
		}
	}
}
