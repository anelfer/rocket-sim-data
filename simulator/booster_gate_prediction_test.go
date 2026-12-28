package simulator

import (
	"math"
	"testing"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
)

func TestGateBudgetReservesBrakingAndClearance(t *testing.T) {
	b := newTestBooster(t, physics.Vec3{X: physics.EarthRadius + 200}, physics.Vec3{}, 375)
	b.phase = BoosterLandingBurn
	budget := b.gfoldAcceptanceTolerance()
	clearance := b.tower.ArmOpenGap/2 - b.tower.BodyRadius - b.tower.LugProjection
	if budget <= gfoldTouchdownTolerance || budget > clearance {
		t.Fatalf("gate budget %.2f outside clearance %.2f", budget, clearance)
	}
	b.tower.MaxTilt /= 2
	if limited := b.gfoldAcceptanceTolerance(); limited >= budget {
		t.Fatalf("reduced lateral authority left %.2f m of %.2f m", limited, budget)
	}
	b.captureStaging = true
	if b.gfoldAcceptanceTolerance() != gfoldTouchdownTolerance {
		t.Fatal("gate tolerance applied to final contact")
	}
}

func TestLandingResponsePreservesImpulseAcrossReplan(t *testing.T) {
	const command = 50.0
	mean, end := landingResponseStep(0, command, boosterIgnitionLeadTime)
	a, mid := landingResponseStep(0, command, boosterIgnitionLeadTime/2)
	b, last := landingResponseStep(mid, command, boosterIgnitionLeadTime/2)
	if !(0 < a && a < b && b < command) || math.Abs(last-end) > 1e-10 || math.Abs((a+b)/2-mean) > 1e-10 {
		t.Fatalf("divided response (%g, %g, %g) disagrees with (%g, %g)", a, b, last, mean, end)
	}
}

func TestLateralIgnitionThresholdContinuousAtForecastEntry(t *testing.T) {
	pos := physics.Vec3{X: physics.EarthRadius + 8000}
	vel := physics.CorotatingVelocity(pos).Sub(pos.Unit().Scale(400))
	b := newTestBooster(t, pos, vel, 345)
	b.coastPredTgo = 8
	b.coastPredPosErr = physics.Vec3{Y: 4000}
	nav := orbit.NewNavState(pos, vel, physics.Vec3{}, 500000, 0, 0, 345, orbit.PhaseEntry)
	nav.Altitude = 8000
	above := b.lateralIgnitionAltitude(nav, 500)
	nav.Altitude -= 0.01
	below := b.lateralIgnitionAltitude(nav, 500)
	if math.Abs(above-below) > 0.1 || below < 500 {
		t.Fatalf("threshold jumps from %.3f to %.3f", above, below)
	}
}

func TestCaptureCorrectionTimeAccountsForDrift(t *testing.T) {
	tower := CatchTower{CorridorAlong: 6, CorridorAcross: 1.15}
	if captureCorrectionTime(0, 0, 0, 0, 1, tower) != 0 {
		t.Fatal("unnecessary delay inside the window")
	}
	if got := captureCorrectionTime(10, 0, 0, 0, 1, tower); math.Abs(got-4) > 1e-6 {
		t.Fatalf("time for four metres at 1 m/s²: %g", got)
	}
	closing := captureCorrectionTime(10, 0, -1, 0, 1, tower)
	opening := captureCorrectionTime(10, 0, 1, 0, 1, tower)
	if closing >= 4 || opening <= 4 || captureCorrectionTime(0, 0, 0, 2, 1, tower) <= 0 {
		t.Fatal("ignored drift or overshoot")
	}
}
