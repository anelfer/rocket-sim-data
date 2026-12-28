package simulator

import (
	"testing"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/orbit/gfold"
	"rocketTelemetrySim/simulator/physics"
)

func TestLandingPlanRejectedAfterEqualSizeSwap(t *testing.T) {
	b := newTestBooster(t, physics.Vec3{X: physics.EarthRadius + 120}, physics.Vec3{}, 380)
	b.phase = BoosterLandingBurn
	b.setEngineGroupIndices(b.landingGroupIndices[1])
	b.gfold.traj = &gfold.Trajectory{Status: gfold.StatusOptimal}
	b.gfold.valid, b.gfold.command = true, physics.Vec3{X: 1}
	b.gfold.group, b.gfold.planMask = b.propulsion.Commissioned, b.landingEngineMask()
	b.gfold.miss = 0
	if !b.gfoldCommandUsable() {
		t.Fatal("matching plan rejected")
	}
	b.setEngineGroupIndices(b.engineIndicesByNumbers([]int{1, 2, 4, 6, 12}))
	if b.gfoldCommandUsable() {
		t.Fatal("stale plan survived an equal-size engine swap")
	}
}

func TestLandingCoreOutSelection(t *testing.T) {
	for failed := 1; failed <= 3; failed++ {
		b := newTestBooster(t, physics.Vec3{X: physics.EarthRadius + 120}, physics.Vec3{}, 380)
		b.phase = BoosterLandingBurn
		b.setEngineGroupIndices(b.landingGroupIndices[0])
		lost := b.engineIndexByNumber(failed)
		b.propulsion.Engines[lost].Stop()
		for level, size := range []int{5, 3} {
			indices := b.landingSubset(level + 1)
			core := 0
			for _, i := range indices {
				if !b.propulsion.Engines[i].Running || !b.engineLayout[i].Gimbal {
					t.Fatalf("failed #%d, selected unavailable engine %d", failed, i)
				}
				if b.engineLayout[i].Ring == 0 {
					core++
				}
			}
			if len(indices) != size || core != 2 {
				t.Fatalf("failed #%d, got %v with %d core engines", failed, indices, core)
			}
			b.landingGroupIndices[level+1] = indices
			b.setEngineGroupIndices(indices)
			if b.propulsion.RunningEngines() != size || b.propulsion.Engines[lost].Running {
				t.Fatal("incorrect live set after shutdown")
			}
		}
		b.phase, b.captureStaging = BoosterFinalDivert, true
		b.towerLink, b.towerObsFresh = true, true
		b.returnChecked = true
		b.plan.Decision = landingCommitted
		b.exchangeTowerStatus()
		b.sensedFuelMass = 25000
		b.attitude.Config.MaxGimbal = 10 * physics.DegToRad
		nav := orbit.NavState{Altitude: b.tower.CatchHeight + 20, RadialVelocity: -6,
			Frame: physics.NewLocalFrame(b.state.Position)}
		if b.tryCapturePair(nav, nav.Frame.Up.Scale(6e6), 0) {
			t.Fatal("selected a pair with insufficient thrust")
		}
		if !b.tryCapturePair(nav, nav.Frame.Up.Scale(3.2e6), 0) || !b.towerGo() {
			t.Fatal("safe core pair was not accepted")
		}
		b.propulsion.Engines[b.runningEngineIndices()[0]].Stop()
		if b.towerGo() {
			t.Fatal("lost pair member did not revoke clearance")
		}
	}
}

func TestTowerPermissionExpiresAndReopensArms(t *testing.T) {
	b := newTestBooster(t, physics.Vec3{X: physics.EarthRadius + 120}, physics.Vec3{}, 380)
	b.phase, b.towerLink, b.towerObsFresh = BoosterLandingBurn, true, true
	b.towerArmGap = b.tower.ArmGap
	b.exchangeTowerStatus()
	if b.towerGo() {
		t.Fatal("local link bypassed long-range clearance")
	}
	b.returnChecked = true
	b.plan.Decision = landingCommitted
	b.exchangeTowerStatus()
	if !b.towerGo() {
		t.Fatal("healthy tower refused the request")
	}
	b.towerObsFresh = false
	b.elapsed += towerReplyLifetime + 0.01
	b.exchangeTowerStatus()
	b.updateTowerArms(b.state, b.elapsed-0.05, 0.05)
	if b.towerGo() || b.towerArmGap <= b.tower.ArmGap || b.towerArmGap >= b.tower.ArmOpenGap {
		t.Fatal("stale clearance must start a rate-limited opening")
	}
}

type rotatingTestWind struct{ east physics.Vec3 }

func (w rotatingTestWind) Velocity(_ physics.Vec3, _, at float64) physics.Vec3 {
	return physics.ECEFToECI(w.east.Scale(12), at)
}

func TestLandingWindIsSubtractedInLocalFrame(t *testing.T) {
	b := newTestBooster(t, physics.Vec3{X: physics.EarthRadius + 120}, physics.Vec3{}, 380)
	f := b.newLandingFrame()
	b.predictionWind = rotatingTestWind{f.east}
	ground := []physics.Vec3{{X: 12}, {X: 12}}
	for _, v := range b.gfoldAirVelocity(f, make([]physics.Vec3, 2), ground, 5) {
		if v.Norm() > 1e-8 {
			t.Fatalf("drifting with the air should give zero airspeed, got %v", v)
		}
	}
}
