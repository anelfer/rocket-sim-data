package main

import (
	"bytes"
	"encoding/json"
	"net/http"
	"net/http/httptest"
	"reflect"
	"testing"

	"github.com/gorilla/mux"

	"rocketTelemetrySim/simulator"
	"rocketTelemetrySim/simulator/vehicle"
)

func launchTestRouter(t *testing.T) http.Handler {
	t.Helper()
	p, _ := vehicle.ProfileByID("starship")
	profileMu.Lock()
	old, mission := launch, missionID
	launch, missionID = nominalLaunch(p), "orbital"
	profileMu.Unlock()
	trajectoryMu.Lock()
	cache, clock := trajectoryCache, trajectoryClock
	trajectoryCache, trajectoryClock = make(map[trajectoryKey]*trajectoryCacheEntry), 0
	trajectoryMu.Unlock()
	t.Cleanup(func() {
		profileMu.Lock()
		launch, missionID = old, mission
		profileMu.Unlock()
		trajectoryMu.Lock()
		trajectoryCache, trajectoryClock = cache, clock
		trajectoryMu.Unlock()
	})
	r := mux.NewRouter()
	registerControlRoutes(r)
	registerTrajectoryRoutes(r)
	return r
}

func launchRequest(t *testing.T, h http.Handler, path string, input any, status int, output any) {
	t.Helper()
	method := http.MethodGet
	var body bytes.Buffer
	if input != nil {
		method = http.MethodPost
		if err := json.NewEncoder(&body).Encode(input); err != nil {
			t.Fatal(err)
		}
	}
	r := httptest.NewRequest(method, path, &body)
	r.Header.Set("Content-Type", "application/json")
	w := httptest.NewRecorder()
	h.ServeHTTP(w, r)
	if w.Code != status {
		t.Fatalf("%s %s: got %d, want %d: %s", method, path, w.Code, status, w.Body)
	}
	if output != nil {
		if err := json.NewDecoder(w.Body).Decode(output); err != nil {
			t.Fatal(err)
		}
	}
}

const settingsPath = "/api/vehicle/settings"

func TestLaunchSettingsRoundTrip(t *testing.T) {
	h := launchTestRouter(t)
	var initial, saved, got launchSettings
	launchRequest(t, h, settingsPath, nil, http.StatusOK, &initial)
	p, _ := vehicle.ProfileByID("starship")
	if initial != nominalLaunch(p) || initial.seed() <= 0 {
		t.Fatalf("unexpected defaults: %+v", initial)
	}
	want := initial
	want.WeatherSeed = new(int64) // An explicit zero must not select automatic weather.
	want.Manual.Gyro, want.Manual.Combustion = 0, 0.91
	want.Manual.RandomFailures = true
	want.FuelLoad = [2]float64{0.95, 1.05}
	want.DryMassKg = [2]float64{274500, 101000}
	launchRequest(t, h, settingsPath, want, http.StatusOK, &saved)
	launchRequest(t, h, settingsPath, nil, http.StatusOK, &got)
	if !reflect.DeepEqual(saved, want) || !reflect.DeepEqual(got, want) {
		t.Fatalf("POST %+v, GET %+v, want %+v", saved, got, want)
	}
	snapshot, mission := nextLaunch()
	cfg := snapshot.config(mission)
	live := simulator.NewSimulationWithSeed(cfg, simulator.DefaultTimeConfig(), snapshot.seed())
	base := p.Config()
	if snapshot.seed() != 0 || cfg.Manual != want.Manual ||
		cfg.FirstStage.FuelMass != base.FirstStage.FuelMass*0.95 ||
		cfg.SecondStage.FuelMass != base.SecondStage.FuelMass*1.05 ||
		cfg.FirstStage.DryMass != want.DryMassKg[0] || cfg.SecondStage.DryMass != want.DryMassKg[1] {
		t.Fatal("launch did not apply saved parameters")
	}
	// A later edit through the existing cutaway controls affects the next start only.
	launchRequest(t, h, "/api/vehicle/load", map[string]any{"stage": 1, "fraction": 0.8}, http.StatusOK, nil)
	launchRequest(t, h, settingsPath, nil, http.StatusOK, &got)
	want.FuelLoad[0] = 0.8
	if !reflect.DeepEqual(got, want) || !reflect.DeepEqual(snapshot, saved) {
		t.Fatalf("fuel slider changed unrelated data: next %+v, snapshot %+v", got, snapshot)
	}
	launchRequest(t, h, settingsPath, initial, http.StatusOK, nil)
	if currentConfig().Manual != initial.Manual || live.ControlSnapshot().Seed != 0 || live.Config.Manual != saved.Manual {
		t.Fatal("restoring defaults changed the earlier launch snapshot")
	}
}

func TestLaunchSettingsRejectInvalidWithoutMutation(t *testing.T) {
	h := launchTestRouter(t)
	baseline, _ := nextLaunch()
	baseline.Manual.GNSS = 0.25
	launchRequest(t, h, settingsPath, baseline, http.StatusOK, nil)
	for name, modify := range map[string]func(*launchSettings){
		"seed precision": func(s *launchSettings) { seed := int64(1 << 53); s.WeatherSeed = &seed },
		"fill":           func(s *launchSettings) { s.FuelLoad[1] = 1.21 },
		"dry mass": func(s *launchSettings) {
			s.DryMassKg[0] *= 2
			s.NominalDryMassKg[0] *= 2 // The client must not set the validation baseline.
		},
		"pump":   func(s *launchSettings) { s.Manual.FuelPump = 0 },
		"sensor": func(s *launchSettings) { s.Manual.Gyro = -1 },
	} {
		t.Run(name, func(t *testing.T) {
			input := baseline
			modify(&input)
			launchRequest(t, h, settingsPath, input, http.StatusUnprocessableEntity, nil)
			if got, _ := nextLaunch(); got != baseline {
				t.Fatalf("rejected settings changed next launch: %+v", got)
			}
		})
	}
	launchRequest(t, h, settingsPath, map[string]any{"unknown": true}, http.StatusBadRequest, nil)
	setProfile("falcon9")
	launchRequest(t, h, settingsPath, baseline, http.StatusConflict, nil)
	p, _ := vehicle.ProfileByID("falcon9")
	if got, _ := nextLaunch(); got != nominalLaunch(p) {
		t.Fatalf("previous profile leaked into Falcon 9: %+v", got)
	}
}

func TestLaunchSettingsReplayCache(t *testing.T) {
	h := launchTestRouter(t)
	s, mission := nextLaunch()
	s.WeatherSeed = new(int64)
	s.FuelLoad[0] = 0.89
	s.Manual.Tower = 0
	launchRequest(t, h, settingsPath, s, http.StatusOK, nil)
	var runs struct {
		Current struct {
			WeatherSeed *int64 `json:"weatherSeed"`
		} `json:"current"`
	}
	launchRequest(t, h, "/api/trajectory/runs", nil, http.StatusOK, &runs)
	if runs.Current.WeatherSeed == nil || *runs.Current.WeatherSeed != 0 {
		t.Fatal("trajectory page lost the explicit zero weather seed")
	}
	const path = "/api/trajectory?duration=2"
	var first, second simulator.TrajectoryRun
	launchRequest(t, h, path, nil, http.StatusOK, &first)
	key := trajectoryKey{profile: s.Profile, mission: mission.ID, setup: s.vehicleSetup, duration: 2, seed: 0}
	if first.Seed != 0 || first.Profile != s.Profile || len(first.Ship) == 0 || trajectoryFromCache(key) == nil {
		t.Fatal("replay did not use configured seed and vehicle")
	}
	s.Manual.Tower = 1
	launchRequest(t, h, settingsPath, s, http.StatusOK, nil)
	launchRequest(t, h, path, nil, http.StatusOK, &second)
	key.setup = s.vehicleSetup
	if trajectoryFromCache(key) == nil {
		t.Fatal("changing sensor settings reused stale cache entry")
	}
	s.DryMassKg[0] *= 0.9
	launchRequest(t, h, settingsPath, s, http.StatusOK, nil)
	launchRequest(t, h, path, nil, http.StatusOK, &second)
	key.setup = s.vehicleSetup
	if trajectoryFromCache(key) == nil || reflect.DeepEqual(first.Ship, second.Ship) {
		t.Fatal("changing dry mass did not change replay")
	}
	launchRequest(t, h, path+"&seed=4&profile=falcon9", nil, http.StatusOK, &second)
	falcon, _ := vehicle.ProfileByID("falcon9")
	key.profile, key.seed, key.setup = falcon.ID, 4, nominalLaunch(falcon).vehicleSetup
	if second.Seed != 4 || trajectoryFromCache(key) == nil {
		t.Fatal("explicit replay seed or nominal alternate profile was ignored")
	}
}

func TestLaunchRequiresBothStages(t *testing.T) {
	h := launchTestRouter(t)
	initial, _ := nextLaunch()
	for _, key := range []string{"fuelLoad", "dryMassKg"} {
		for _, invalid := range []any{nil, []float64{}, []float64{1}, []float64{1, 1, 1}, []any{1, nil}} {
			v := map[string]any{"profile": initial.Profile, "manual": initial.Manual, "fuelLoad": initial.FuelLoad, "dryMassKg": initial.DryMassKg}
			v[key] = invalid
			launchRequest(t, h, settingsPath, v, http.StatusBadRequest, nil)
			if got, _ := nextLaunch(); got != initial {
				t.Fatalf("malformed %s changed launch settings", key)
			}
		}
	}
}

func TestLiveRunKeepsOriginalLabels(t *testing.T) {
	h := launchTestRouter(t)
	start, mission := nextLaunch()
	prev := simulator.GetCurrentSimulation()
	t.Cleanup(func() { simulator.SetCurrentSimulation(prev) })
	simulator.SetCurrentSimulation(simulator.NewSimulationWithSeed(start.config(mission), simulator.DefaultTimeConfig(), 14))
	if !setProfile("falcon9") || !setMission("transatmospheric") {
		t.Fatal("could not select next flight")
	}
	var run simulator.TrajectoryRun
	launchRequest(t, h, "/api/trajectory/live", nil, http.StatusOK, &run)
	if run.Seed != 14 || run.Mission != mission.ID || run.Profile != start.Profile {
		t.Fatalf("next flight changed current trajectory: seed %d, mission %s, profile %s", run.Seed, run.Mission, run.Profile)
	}
}
