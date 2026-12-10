package simulator

import (
	"math"
	"testing"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

// TestBoosterGuidanceConvergesAtCatchPlane requires the physical tower model
// to capture the booster and terminate propulsion during a full return.
func TestBoosterGuidanceConvergesAtCatchPlane(t *testing.T) {
	if testing.Short() {
		t.Skip("full booster return")
	}

	m, _ := vehicle.MissionByID("transatmospheric")
	p, _ := vehicle.ProfileByID("starship")
	sim := NewSimulationWithSeed(m.Apply(p.Config()), DefaultTimeConfig(), 1)

	dt := sim.Time.Step
	var b *Booster
	var burnStart, initialFuel float64
	var finalDescentStart float64
	var previousAlong, closingDistance float64
	for step := 0; step < int(800/dt); step++ {
		sim.step(dt)
		b = sim.detachedBooster()
		if b == nil {
			continue
		}
		if b.phase == BoosterLandingBurn && burnStart == 0 {
			burnStart, initialFuel = b.elapsed, b.state.FuelMass
		}
		along, _, up := b.tower.decompose(b.state.Position, b.elapsed)
		if finalDescentStart == 0 && b.captureApproachActive() &&
			up-b.tower.CatchHeight < 70 && b.state.RadialVelocity() < -2 {
			finalDescentStart = b.elapsed
		}
		if b.captureApproachActive() && up < b.tower.ArmHeight &&
			along > b.tower.ArmReach && b.state.RadialVelocity() < -2 {
			closingDistance += math.Max(previousAlong-along, 0)
		}
		previousAlong = along
		if b.catch.Crossed || b.phase == BoosterDestroyed ||
			b.phase == BoosterCaught || b.phase == BoosterSplashdown {
			break
		}
	}
	if b == nil {
		t.Fatal("flight never separated")
	}
	if !b.towerLink {
		t.Fatal("tower-relative terminal navigation never acquired")
	}
	targetAlong, targetAcross := b.tower.trackedTarget(b.catch.ArmAcross)
	if b.phase != BoosterCaught || !b.catch.Crossed || !b.catch.Success ||
		!b.catch.Contact || b.catch.Impact || b.propulsion.RunningEngines() != 0 {
		t.Fatalf("catch failed at T+%.2f: phase=%s, along=%.2f m, across=%.2f m, "+
			"vertical=%.2f m/s, horizontal=%.2f m/s, tilt=%.2f deg, rate=%.2f deg/s",
			b.elapsed, b.phase, b.catch.Along-targetAlong, b.catch.Across-targetAcross,
			b.catch.Vertical, b.catch.Horizontal, b.catch.Tilt, b.catch.AngularRate)
	}
	if closingDistance < 5 {
		t.Fatalf("stage only closed %.2f m along the arms during descent below arm height", closingDistance)
	}
	burnDuration := b.elapsed - burnStart
	if burnStart == 0 || burnDuration > 30 {
		t.Fatalf("landing ignition to capture took %.2f s, want at most 30 s in the nominal return", burnDuration)
	}
	finalDescentTime := b.elapsed - finalDescentStart
	if finalDescentStart == 0 || finalDescentTime > 12 {
		t.Fatalf("descent through the last 70 m took %.2f s, want at most 12 s in the nominal return", finalDescentTime)
	}
	t.Logf("clean catch at T+%.2f s after %.2f s of powered landing, last 70 m in %.2f s, %.1f t consumed, %.1f m closed along the arms",
		b.elapsed, burnDuration, finalDescentTime, (initialFuel-b.state.FuelMass)/1000, closingDistance)
}

func TestCapturePairDistinguishesShutdownFromEngineLoss(t *testing.T) {
	position := physics.Vec3{X: physics.EarthRadius + 130}
	b := newTestBooster(t, position, physics.Vec3{}, 380)
	b.phase = BoosterFinalDivert
	b.capturePairSelected = true
	b.propulsion.Commissioned = captureApproachEngineCount

	check := func(want landingAbortReason) {
		t.Helper()
		if got := b.planAbortReason(orbit.NavState{}, landingPrediction{}, false); got != want {
			t.Fatalf("landing abort reason = %v, want %v", got, want)
		}
	}
	check(landingAbortNone)
	b.propulsion.EnginesOut = 1
	check(landingAbortEngines)
}
