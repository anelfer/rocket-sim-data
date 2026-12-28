package propulsion

import (
	"math"
	"testing"

	"rocketTelemetrySim/control"
)

func TestManualSensorScaleRetainsLagAndSampling(t *testing.T) {
	suite := NewSensorSuite(1e7)
	nominal := suite.WallTemp.Config
	suite.ScaleErrors(0)
	for _, sensor := range suite.channels() {
		cfg := sensor.Config
		if cfg.NoiseFloor != 0 || cfg.NoiseFraction != 0 || cfg.DriftRate != 0 ||
			cfg.DropoutRate != 0 || cfg.OutlierRate != 0 {
			t.Fatalf("random errors enabled in %+v", cfg)
		}
	}
	v, ok := suite.WallTemp.Update(400, 0.05, nil)
	if !ok || !suite.WallTemp.Fresh() || math.Abs(v-400*(1-math.Exp(-0.05/nominal.TimeConstant))) > 1e-10 {
		t.Fatalf("incorrect sensor lag: got %g", v)
	}
	if next, ok := suite.WallTemp.Update(500, 0.05, nil); !ok || suite.WallTemp.Fresh() || next != v {
		t.Fatal("sensor did not hold reading between sampling instants")
	}
	if next, ok := suite.WallTemp.Update(500, 0.05, nil); !ok || !suite.WallTemp.Fresh() || next == v {
		t.Fatal("sensor did not publish the new sample")
	}
	suite.Reset()
	if suite.WallTemp.Fresh() {
		t.Fatal("stale reading after reset")
	}
	doubled := nominal.WithErrorScale(2)
	if doubled.NoiseFloor != 2*nominal.NoiseFloor || doubled.NoiseFraction != 2*nominal.NoiseFraction ||
		doubled.DriftRate != 2*nominal.DriftRate || doubled.OutlierScale != nominal.OutlierScale {
		t.Fatalf("unexpected sensor error scale: %+v", doubled)
	}
}

func TestManualChamberNoiseComposesWithOverride(t *testing.T) {
	pressure := func(scale float64, ov control.ChamberOverrides) float64 {
		c := newNominalEngine().Chamber
		c.NoiseScale = scale
		c.MeanPressure = c.Config.NominalPressure
		c.UpdateOscillations(0.002, ov)
		return c.Pressure - c.MeanPressure
	}
	nominal := pressure(1, control.ChamberOverrides{})
	if nominal == 0 || pressure(2, control.ChamberOverrides{OscillationFactor: control.Set(0.5)}) != nominal {
		t.Fatal("oscillation override should multiply the configured chamber noise")
	}
}

func TestPropellantSamplingPeriods(t *testing.T) {
	cfg := DefaultPropellantSensor(1e5).WithErrorScale(0)
	for _, stepMS := range []int{50, 70, 250, 510} {
		s := NewSensorAt(cfg, 1e5)
		for ms := stepMS; ms <= 5000; ms += stepMS {
			s.Update(1e5, float64(stepMS)/1000, nil)
			want := ms/500 != (ms-stepMS)/500
			if s.Fresh() != want {
				t.Fatalf("step %d ms at %d ms: fresh = %v, want %v", stepMS, ms, s.Fresh(), want)
			}
		}
	}
}
