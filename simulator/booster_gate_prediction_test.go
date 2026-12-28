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

func TestGateSpeedTransition(t *testing.T) {
	if gateDescentSpeed(4*captureBrakingHeight) != captureHandoverDescentSpeed || gateDescentSpeed(captureBrakingHeight) != fastGateDescent {
		t.Fatal("wrong endpoint of the gate descent profile")
	}
	prev := gateDescentSpeed(4 * captureBrakingHeight)
	for h := 4 * captureBrakingHeight; h >= 0; h -= 0.5 {
		v := gateDescentSpeed(h)
		if v < prev || v-prev > 0.01 || math.IsNaN(v) {
			t.Fatalf("discontinuous velocity at %.1f m: %.3f -> %.3f", h, prev, v)
		}
		prev = v
	}
}

func TestTranslationTimeMaintainsVelocityAndSharesThrust(t *testing.T) {
	pos := physics.Vec3{X: 100}
	up := physics.Vec3{Z: 1}
	zero := physics.Vec3{}
	// From rest with a 4 m/s² limit, two symmetric five second
	// intervals cover exactly 100 m and end at rest.
	tt := translationTime(pos, zero, zero, up, 4)
	if math.Abs(tt-10) > 0.01 {
		t.Fatalf("rest to rest took %f seconds", tt)
	}
	closing := physics.Vec3{X: -5}
	arriving := translationTime(pos, zero, closing, up, 4)
	leaving := translationTime(pos, closing, zero, up, 4)
	if arriving >= tt || math.Abs(arriving-leaving) > 0.01 {
		t.Fatalf("fixed point transfer: arrival %.3f, departure %.3f", arriving, leaving)
	}
	across := physics.Vec3{Y: 6}
	if translationTime(pos, across, zero, up, 4) <= tt {
		t.Fatal("cross-track correction cost no acceleration")
	}
}

func TestDescentTransferSwitch(t *testing.T) {
	const perMass, gravity = 6.0, 9.8
	a3, a5 := landingGroupBrake(perMass, 3, gravity), landingGroupBrake(perMass, 5, gravity)
	const high, low = 3.0, 7.0
	const end = 14.0
	mid := end + low*a3
	start := mid + high*a5
	want := (start+mid)*high/2 + (mid+end)*low/2
	if got := descentTransferDistance(start, end, high+low, perMass, gravity); math.Abs(got-want) > 1e-8 {
		t.Fatalf("distance %.6f, want %.6f", got, want)
	}
	if got := descentTransferDistance(mid, end, low, perMass, gravity); math.Abs(got-(mid+end)*low/2) > 1e-8 {
		t.Fatalf("unnecessary five engine leg: %.4f", got)
	}
}

func TestPredictLandingUsesPhysicalRestart(t *testing.T) {
	const elapsed = 350.0
	pos := physics.Vec3{X: physics.EarthRadius + 1500}
	vel := physics.CorotatingVelocity(pos).Sub(pos.Unit().Scale(150))
	b := newTestBooster(t, pos, vel, elapsed)
	b.phase = BoosterCoast
	nav := orbit.NewNavState(pos, vel, physics.Vec3{}, b.dryMass()+b.sensedFuelMass, 0, 0, elapsed, orbit.PhaseEntry)
	p := b.predictLanding(nav, nav.Altitude, 180, 0)
	if want := landingEngineSequence[b.landingIgnitionGroup(nav)]; !p.Reached || p.ArrivalGroup != want {
		t.Fatalf("predicted restart %d, controller %d", p.ArrivalGroup, want)
	}
	b.phase = BoosterLandingBurn
	b.landingGroupIndex = 1
	b.setEngineGroup(landingEngineSequence[b.landingGroupIndex])
	p = b.predictLanding(nav, nav.Altitude/2, 180, 0)
	if !p.Reached || p.ArrivalAltitude != nav.Altitude || p.ArrivalGroup != landingEngineSequence[1] {
		t.Fatalf("powered replan injected coast or restarted engines: %.1f m, %d engines", p.ArrivalAltitude, p.ArrivalGroup)
	}
}
