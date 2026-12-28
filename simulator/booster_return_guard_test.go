package simulator

import (
	"math"
	"testing"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
)

func TestApproachTrussInterlock(t *testing.T) {
	const at = 360.
	tower := newCatchTower(testBoosterConfig(t))
	makeState := func(offset, altitude, closing float64) (*Booster, orbit.NavState) {
		p := physics.ECEFToECI(tower.base.Add(tower.along.Scale(tower.ArmReach+offset)).Add(tower.up.Scale(altitude)), at)
		v := physics.CorotatingVelocity(p).Sub(physics.ECEFToECI(tower.along.Scale(closing).Add(tower.up.Scale(25)), at))
		b := newTestBooster(t, p, v, at)
		b.returnChecked = true
		b.plan.Decision = landingCommitted
		b.plan.Valid, b.plan.UpdatedAt = true, at
		b.phase = BoosterLandingBurn
		b.setEngineGroup(boosterLandingLow)
		return b, orbit.NewNavState(p, v, physics.Vec3{}, b.dryMass()+b.sensedFuelMass, 0, 0, at, orbit.PhaseEntry)
	}

	t.Run("brake before an abort becomes necessary", func(t *testing.T) {
		b, nav := makeState(60, 200, 19)
		b.towerLink = true
		outward := b.towerLateralVector(1, 0)
		across := b.towerLateralVector(0, 1)
		mass := b.dryMass() + b.sensedFuelMass
		original := outward.Scale(-mass).Add(across.Scale(2 * mass)).Add(physics.ECEFToECI(tower.up, at).Scale(12 * mass))
		limited := b.limitClosingSpeed(nav, original)
		if limited.Dot(outward) <= 0 || limited.Sub(original).Cross(outward).Norm() > 1e-6 {
			t.Fatalf("expected outward braking only, got %v from %v", limited, original)
		}
		stronger := original.Add(outward.Scale(10 * mass))
		if b.limitClosingSpeed(nav, stronger) != stronger {
			t.Fatal("weakened an existing braking command")
		}
		b.captureStaging = true
		if b.limitClosingSpeed(nav, original) != original {
			t.Fatal("approach command persisted into capture")
		}
	})
	t.Run("release braking smoothly before handover", func(t *testing.T) {
		// With the same closing state, the approach limiter must not leave
		// a step in the requested pitch at the start of capture.
		braking := func(height float64) float64 {
			b, nav := makeState(60, tower.CatchHeight+height, 19)
			b.towerLink = true
			nav.Altitude = tower.CatchHeight + height
			outward := b.towerLateralVector(1, 0)
			mass := b.dryMass() + b.sensedFuelMass
			cmd := outward.Scale(-mass)
			return b.limitClosingSpeed(nav, cmd).Sub(cmd).Dot(outward) / mass
		}
		upper := braking(2*captureBrakingHeight + 5)
		middle := braking((captureGateTop + 2*captureBrakingHeight + 5) / 2)
		lower := braking(captureGateTop)
		if !(upper > middle && middle > 0) || math.Abs(lower) > 1e-8 ||
			braking(captureGateTop+0.1) > 0.001*upper {
			t.Fatalf("abrupt handover, braking corrections %.6f, %.6f, %.6f m/s²", upper, middle, lower)
		}
	})
	t.Run("past station still clear of truss", func(t *testing.T) {
		b, nav := makeState(-3, 250, 1)
		b.updateLandingPlan(nav)
		if b.abortReason != landingAbortNone {
			t.Fatal("minor station overshoot incorrectly cancelled return")
		}
	})
	t.Run("behind tower before transfer", func(t *testing.T) {
		b, nav := makeState(-tower.ArmReach-20, 700, -8)
		b.updateLandingPlan(nav)
		if b.abortReason != landingAbortCaptureCorridor || b.phase != BoosterCatchMissed || b.plan.Decision != landingAborted {
			t.Fatal("re-entry from behind tower was permitted")
		}
	})
	t.Run("closing too fast", func(t *testing.T) {
		b, nav := makeState(10, 250, 45)
		b.updateLandingPlan(nav)
		if b.abortReason != landingAbortCaptureCorridor || b.towerGo() {
			t.Fatal("insufficient braking distance was ignored")
		}
	})
	t.Run("coast forecast, then irreversible crossing", func(t *testing.T) {
		b, nav := makeState(80, 3100, 42)
		b.phase = BoosterCoast
		b.setEngineGroup(0)
		a := tower.ArmAzimuth * physics.DegToRad
		b.coastPredPosErr = nav.Frame.East.Scale(-60 * math.Sin(a)).Add(nav.Frame.North.Scale(-60 * math.Cos(a)))
		b.coastPredTgo = 4
		b.updateLandingPlan(nav)
		if b.abortReason != landingAbortNone {
			t.Fatal("a single forecast should not cancel return")
		}
		b.plan.overflightSince -= landingGroupDwellTime + 0.01
		b.updateLandingPlan(nav)
		if b.abortReason != landingAbortCaptureCorridor || b.phase != BoosterCoast {
			t.Fatal("coast return not revoked or ignition sequencing lost")
		}
		if physics.GeodeticToECEF(b.abortTarget).Sub(tower.base).Dot(tower.along) < landingAbortDivertRange {
			t.Fatal("high-altitude divert does not aim offshore")
		}
		_, behind := makeState(-tower.ArmReach-20, 1700, 12)
		b.updateLandingPlan(behind)
		b.phase = BoosterLandingBurn
		b.updateLandingPlan(behind)
		if !b.plan.noRecross || b.phase != BoosterCatchMissed || b.towerGo() {
			t.Fatal("aborted stage would have doubled back through the tower")
		}
	})
}

func TestBeamEscapeBeforeHullEntry(t *testing.T) {
	const at = 370.
	tower := newCatchTower(testBoosterConfig(t))
	edge := tower.ArmOpenGap/2 - tower.BodyRadius + tower.ArmTrackRange
	for _, tc := range []struct {
		name                            string
		offset, across, drift, altitude float64
		wantAbort                       bool
	}{
		{"outward beyond braking reach", 0, edge - 1, 8, tower.TowerHeight, true},
		{"opposite arm", 0, 1 - edge, -8, tower.TowerHeight, true},
		{"converging", 0, edge - 1, -8, tower.TowerHeight, false},
		{"centred", 0, 1, 1, tower.TowerHeight, false},
		{"above braking decision", 0, edge - 1, 8, tower.TowerHeight + 300, false},
		{"outside arm reach", 200, edge - 1, 8, tower.TowerHeight, false},
	} {
		t.Run(tc.name, func(t *testing.T) {
			p := physics.ECEFToECI(tower.TargetECEF().Add(tower.along.Scale(tc.offset)).Add(tower.across.Scale(tc.across)).Add(tower.up.Scale(tc.altitude-tower.CatchHeight)), at)
			ground := tower.along.Scale(-8).Add(tower.across.Scale(tc.drift)).Sub(tower.up.Scale(18))
			v := physics.CorotatingVelocity(p).Add(physics.ECEFToECI(ground, at))
			b := newTestBooster(t, p, v, at)
			// A standalone booster starts with the full boostback reserve.
			// Set the remaining propellant to a terminal three-engine load.
			scale := 80000.0 / b.propulsion.PropellantMass()
			b.propulsion.FuelTank.Mass *= scale
			b.propulsion.OxTank.Mass *= scale
			b.state.FuelMass = b.propulsion.PropellantMass()
			b.sensedFuelMass = b.state.FuelMass
			b.phase = BoosterLandingBurn
			b.returnChecked = true
			b.plan.Decision = landingCommitted
			b.setEngineGroup(boosterLandingLow)
			nav := orbit.NewNavState(p, v, physics.Vec3{}, b.dryMass()+b.sensedFuelMass, 0, 0, at, orbit.PhaseEntry)
			if b.catchAltitude(nav.Altitude) <= b.captureBeamClearance() {
				t.Fatal("setup already at beams")
			}
			b.monitorReturnCorridor(nav)
			if got := b.abortReason == landingAbortCaptureCorridor; got != tc.wantAbort {
				t.Fatalf("escape=%t, want %t; alt=%.1f, engines=%d", got, tc.wantAbort, nav.Altitude, b.propulsion.RunningEngines())
			}
			if tc.wantAbort && (!b.missedCaptureOverflight || b.towerGo() || b.phase != BoosterCatchMissed) {
				t.Fatal("abort did not inhibit capture and request clearance")
			}
		})
	}
}
