package main

import (
	"encoding/json"
	"fmt"
	"io"
	"net/http"
	"time"

	"rocketTelemetrySim/simulator/vehicle"
)

// Snapshot all preflight inputs together. A running simulation owns a copy.
type vehicleSetup struct {
	FuelLoad  [2]float64             `json:"fuelLoad"`
	DryMassKg [2]float64             `json:"dryMassKg"`
	Manual    vehicle.ManualSettings `json:"manual"`
}
type launchSettings struct {
	Profile          string     `json:"profile"`
	WeatherSeed      *int64     `json:"weatherSeed"`
	NominalDryMassKg [2]float64 `json:"nominalDryMassKg"`
	vehicleSetup
}

func nominalLaunch(p vehicle.Profile) launchSettings {
	c := p.Config()
	mass := [2]float64{c.FirstStage.DryMass, c.SecondStage.DryMass}
	return launchSettings{Profile: p.ID, NominalDryMassKg: mass,
		vehicleSetup: vehicleSetup{FuelLoad: [2]float64{1, 1}, DryMassKg: mass, Manual: vehicle.DefaultManualSettings()}}
}

func (l launchSettings) config(mission vehicle.Mission) vehicle.Config {
	p, _ := vehicle.ProfileByID(l.Profile)
	c := mission.Apply(p.Config())
	c.ProfileID, c.MissionID = p.ID, mission.ID
	c.FirstStage.DryMass, c.SecondStage.DryMass = l.DryMassKg[0], l.DryMassKg[1]
	c.FirstStage.FuelMass *= l.FuelLoad[0]
	c.SecondStage.FuelMass *= l.FuelLoad[1]
	c.FirstStage.FuelReserve = min(c.FirstStage.FuelReserve, 0.9*c.FirstStage.FuelMass)
	c.Manual = l.Manual
	return c
}

func (l launchSettings) seed() int64 {
	if l.WeatherSeed != nil {
		return *l.WeatherSeed
	}
	// The live seed must be exactly representable in a browser and reusable.
	return 1 + time.Now().UnixNano()%2147483646
}

func (l launchSettings) validate() error {
	const safe = 1<<53 - 1
	if l.WeatherSeed != nil && (*l.WeatherSeed < -safe || *l.WeatherSeed > safe) {
		return fmt.Errorf("сид за пределами точности пульта")
	}
	for i, nominal := range l.NominalDryMassKg {
		if l.FuelLoad[i] < 0 || l.FuelLoad[i] > 1.2 || l.DryMassKg[i] < nominal*0.5 || l.DryMassKg[i] > nominal*1.5 {
			return fmt.Errorf("проверьте массу и заправку ступени %d", i+1)
		}
	}
	m := l.Manual
	if m.Combustion < 0.7 || m.Combustion > 1 || m.FuelPump < 0.5 || m.FuelPump > 1.3 || m.OxPump < 0.5 || m.OxPump > 1.3 || m.GasGenerator < 0.5 || m.GasGenerator > 1.5 {
		return fmt.Errorf("КПД или расход вне диапазона")
	}
	for _, v := range []float64{m.RotorImbalance, m.ChamberNoise, m.EngineSensors, m.GNSS, m.Gyro, m.Attitude, m.Accelerometer, m.Tower, m.Propellant} {
		if v < 0 || v > 5 {
			return fmt.Errorf("множитель дисбаланса или ошибок вне диапазона 0–5")
		}
	}
	return nil
}

func nextLaunch() (launchSettings, vehicle.Mission) {
	profileMu.RLock()
	defer profileMu.RUnlock()
	m, _ := vehicle.MissionByID(missionID)
	return launch, m
}

func settingsHandler(w http.ResponseWriter, r *http.Request) {
	if r.Method == http.MethodOptions {
		return
	}
	w.Header().Set("Cache-Control", "no-store")
	if r.Method == http.MethodGet {
		l, _ := nextLaunch()
		writeJSON(w, l)
		return
	}
	// encoding/json silently pads short arrays with zero and drops extra
	// items. A missing tank setting must never empty a stage.
	var body struct {
		launchSettings
		Loads  []*float64 `json:"fuelLoad"`
		Masses []*float64 `json:"dryMassKg"`
	}
	body.Manual = vehicle.DefaultManualSettings()
	dec := json.NewDecoder(http.MaxBytesReader(w, r.Body, 8192))
	dec.DisallowUnknownFields()
	if err := dec.Decode(&body); err != nil || dec.Decode(new(any)) != io.EOF {
		http.Error(w, "некорректный формат условий пуска", http.StatusBadRequest)
		return
	}
	input := body.launchSettings
	for i := range input.FuelLoad {
		if len(body.Loads) != 2 || len(body.Masses) != 2 || body.Loads[i] == nil || body.Masses[i] == nil {
			http.Error(w, "укажите массу и заправку обеих ступеней", http.StatusBadRequest)
			return
		}
		input.FuelLoad[i], input.DryMassKg[i] = *body.Loads[i], *body.Masses[i]
	}
	p, ok := vehicle.ProfileByID(input.Profile)
	if !ok {
		http.Error(w, "неизвестный носитель", http.StatusBadRequest)
		return
	}
	input.NominalDryMassKg = nominalLaunch(p).NominalDryMassKg
	if err := input.validate(); err != nil {
		http.Error(w, err.Error(), http.StatusUnprocessableEntity)
		return
	}
	profileMu.Lock()
	if input.Profile != launch.Profile {
		profileMu.Unlock()
		http.Error(w, "носитель сменился, откройте настройки заново", http.StatusConflict)
		return
	}
	launch = input
	profileMu.Unlock()
	writeJSON(w, input)
}
