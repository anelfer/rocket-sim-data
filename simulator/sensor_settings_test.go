package simulator

import (
	"math"
	"testing"

	"rocketTelemetrySim/control"
	"rocketTelemetrySim/simulator/orbit/sensing"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/propulsion"
	"rocketTelemetrySim/simulator/vehicle"
)

func TestBoosterPropellantEstimateTracksChangingFlow(t *testing.T) {
	cfg := vehicle.StarshipConfig()
	cfg.Manual = vehicle.DefaultManualSettings()
	cfg.Manual.Propellant = 0 // keep the real lag and sample period
	b := NewSimulationWithSeed(cfg, DefaultTimeConfig(), 7).booster
	p := b.propulsion
	dt := 0.1
	b.updateSensors(dt)
	for _, step := range []struct {
		flow, nextDt float64
		count        int
	}{
		{0, 0.1, 4},
		{9000, 0.05, 61},
		{3300, 0.05, 13},
		{1400, 0.05, 37},
		{0, 0.1, 20},
	} {
		for i := 0; i < step.count; i++ {
			p.TotalFuelFlow, p.TotalOxFlow = 0.2*step.flow, 0.8*step.flow
			p.FuelTank.Mass -= p.TotalFuelFlow * dt
			p.OxTank.Mass -= p.TotalOxFlow * dt
			dt = step.nextDt
			b.updateSensors(dt)
			if err := b.sensedFuelMass - p.PropellantMass(); math.Abs(err) > 1e-5 {
				t.Fatalf("flow %.0f kg/s, update %d: unexpected mass error %g kg", step.flow, i, err)
			}
		}
	}
	// A loss that bypasses the flow meters is not immediately observable.
	before := b.sensedFuelMass
	p.OxTank.Mass -= 100
	b.updateSensors(dt)
	if b.sensedFuelMass < before-10 {
		t.Fatal("fuel estimate read the unfiltered tank mass")
	}
}

func TestNavigationSettingsAcrossSeparation(t *testing.T) {
	cfg := vehicle.StarshipConfig()
	m := vehicle.DefaultManualSettings()
	m.GNSS, m.Gyro, m.Attitude = 2, 0.5, 3
	m.Accelerometer, m.Tower, m.Propellant = 4, 0.25, 0
	cfg.Manual = m
	s := NewSimulationWithSeed(cfg, DefaultTimeConfig(), 10)
	b := s.booster
	check := func(name string, got *propulsion.Sensor, base propulsion.SensorConfig, scale float64) {
		t.Helper()
		if got.Config != base.WithErrorScale(scale) {
			t.Errorf("%s: wrong error profile: %+v", name, got.Config)
		}
	}
	for _, v := range []*sensing.VectorSensor{s.positionSensor, b.positionSensor} {
		check("GNSS position", v.X, sensing.DefaultPositionSensor(), m.GNSS)
	}
	for _, v := range []*sensing.VectorSensor{s.velocitySensor, b.velocitySensor} {
		check("GNSS velocity", v.Y, sensing.DefaultVelocitySensor(), m.GNSS)
	}
	for _, v := range []*sensing.VectorSensor{s.rateSensor, b.rateSensor} {
		check("gyro", v.Z, sensing.DefaultRateGyroSensor(), m.Gyro)
	}
	for _, v := range []*sensing.AttitudeSensor{s.attitudeSensor, b.attitudeSensor} {
		check("attitude", v.Error.X, sensing.DefaultAttitudeSensor(), m.Attitude)
	}
	check("accelerometer", b.accelSensor.Y, sensing.DefaultAccelerometerSensor(), m.Accelerometer)
	check("stack fuel", s.fuelSensor, propulsion.DefaultPropellantSensor(s.state.FuelMass), 0)
	check("booster fuel", b.fuelSensor, propulsion.DefaultPropellantSensor(b.state.FuelMass), 0)
	s.performStageSeparation()
	check("ship fuel", s.fuelSensor, propulsion.DefaultPropellantSensor(s.state.FuelMass), 0)
	b.state.Position = b.state.Position.Unit().Scale(physics.EarthRadius + 100)
	b.updateTowerLink()
	if !b.towerLink {
		t.Fatal("tower link did not connect")
	}
	check("tower position", b.towerPositionSensor.X, sensing.TowerLinkPositionSensor(), m.Tower)
	check("tower velocity", b.towerVelocitySensor.Y, sensing.TowerLinkVelocitySensor(), m.Tower)
}

func TestZeroIMUErrorsRemoveTurnOnBias(t *testing.T) {
	cfg := vehicle.StarshipConfig()
	cfg.Manual = vehicle.DefaultManualSettings()
	cfg.Manual.Accelerometer, cfg.Manual.Gyro = 0, 0
	s := NewSimulationWithSeed(cfg, DefaultTimeConfig(), 42)
	for _, sensor := range []*sensing.VectorSensor{s.rateSensor, s.booster.rateSensor, s.booster.accelSensor} {
		m := sensor.UpdateWith(physics.Vec3{}, 0.05, s.sensorRng, control.SensorOverrides{})
		if !m.Valid || m.Value != (physics.Vec3{}) {
			t.Errorf("unexpected IMU error at rest: %+v", m)
		}
	}
}

func TestWeatherSeedDoesNotResampleNavigationSensors(t *testing.T) {
	cfg := vehicle.StarshipConfig()
	a := NewSimulationWithSeed(cfg, DefaultTimeConfig(), 1)
	b := NewSimulationWithSeed(cfg, DefaultTimeConfig(), 2)
	// Feed both sets the same truth, without integrating the different winds.
	for i := 0; i < 10; i++ {
		for _, s := range []*Simulation{a, b} {
			s.booster.updateSensors(0.05)
		}
		x, y := a.booster, b.booster
		if x.sensedPosition != y.sensedPosition || x.sensedVelocity != y.sensedVelocity ||
			x.sensedOmega != y.sensedOmega || x.sensedOrientation != y.sensedOrientation ||
			x.sensedApparentAccel != y.sensedApparentAccel || x.sensedFuelMass != y.sensedFuelMass {
			t.Fatalf("booster sensor sample %d depends on weather seed", i)
		}
		va := a.positionSensor.UpdateWith(a.state.Position, 0.05, a.sensorRng, control.SensorOverrides{})
		vb := b.positionSensor.UpdateWith(b.state.Position, 0.05, b.sensorRng, control.SensorOverrides{})
		if va != vb {
			t.Fatalf("ship GNSS sample %d depends on weather seed", i)
		}
	}
}

func TestWeatherSeedPreservesVehicleOnReset(t *testing.T) {
	cfg := vehicle.StarshipConfig()
	cfg.FirstStage.FuelMass *= 0.96
	cfg.SecondStage.DryMass *= 1.01
	cfg.Manual = vehicle.DefaultManualSettings()
	cfg.Manual.Combustion = 0.98
	a := NewSimulationWithSeed(cfg, DefaultTimeConfig(), 0)
	b := NewSimulationWithSeed(cfg, DefaultTimeConfig(), 1234)
	for round := 0; round < 2; round++ {
		if a.dispersion == b.dispersion || a.windVelocity(a.state.Position, 400) == b.windVelocity(b.state.Position, 400) {
			t.Fatal("weather did not change")
		}
		for _, s := range []*Simulation{a, b} {
			for i, p := range []*PropulsionSystem{s.booster.propulsion, s.ship.propulsion} {
				fuel := [2]float64{cfg.FirstStage.FuelMass, cfg.SecondStage.FuelMass}
				dry := [2]float64{cfg.FirstStage.DryMass, cfg.SecondStage.DryMass + cfg.FairingMass}
				if math.Abs(p.PropellantMass()-fuel[i]) > 1e-6 || p.StructureMass != dry[i] {
					t.Fatalf("stage %d mass resampled on seed %d", i+1, s.Seed())
				}
			}
		}
		if a.rng.Int63() != b.rng.Int63() || a.eventRng.Int63() != b.eventRng.Int63() {
			t.Fatal("weather changed engine or event stream")
		}
		a.Reset()
		b.Reset()
	}
}
