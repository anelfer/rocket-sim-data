package simulator

import (
	"fmt"
	"io"
	"log"
	"math"
	"os"
	"strconv"
	"strings"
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

func TestBoosterCatchAcrossMissionsAndSeeds(t *testing.T) {
	checkBoosterSeeds(t, []int64{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16})
}

// Replay the random sample from the previous comparison.
func TestBoosterCatchAcrossMissionsAndRandomSeeds(t *testing.T) {
	checkBoosterSeeds(t, []int64{896989432, 1147026353, 1467026297, 1441258931, 81715716, 1646768689, 1487242, 1866404494, 509433549, 13037638, 428547495, 1588228635, 317043887, 771801273, 5717164, 1857091319})
}

// TestBoosterLandingReplay accepts any recorded weather sample. Keeping
// the list outside of production code prevents a benchmark from changing
// the controller or adding another long sweep to each ordinary test run.
func TestBoosterLandingReplay(t *testing.T) {
	fields := strings.Fields(os.Getenv("ROCKET_LANDING_SEEDS"))
	if len(fields) == 0 {
		t.Skip("set ROCKET_LANDING_SEEDS to replay a weather sample")
	}
	seeds := make([]int64, 0, len(fields))
	seen := make(map[int64]bool)
	for _, field := range fields {
		seed, err := strconv.ParseInt(field, 10, 64)
		if err != nil || seen[seed] {
			t.Fatalf("invalid or duplicate weather seed %q", field)
		}
		seen[seed] = true
		seeds = append(seeds, seed)
	}
	checkBoosterMissions(t, seeds, []string{"orbital"})
}

func checkBoosterSeeds(t *testing.T, seeds []int64) {
	checkBoosterMissions(t, seeds, []string{"orbital", "transatmospheric"})
}

func checkBoosterMissions(t *testing.T, seeds []int64, missions []string) {
	if testing.Short() {
		t.Skip("multi-seed booster catch across missions")
	}
	log.SetOutput(io.Discard)
	t.Cleanup(func() { log.SetOutput(os.Stderr) })

	p, _ := vehicle.ProfileByID("starship")
	for _, missionID := range missions {
		m, ok := vehicle.MissionByID(missionID)
		if !ok {
			t.Fatalf("unknown mission %q", missionID)
		}
		for _, seed := range seeds {
			missionID, seed := missionID, seed
			t.Run(fmt.Sprintf("%s_seed_%d", missionID, seed), func(t *testing.T) {
				t.Parallel()
				sim := NewSimulationWithSeed(m.Apply(p.Config()), DefaultTimeConfig(), seed)
				dt := sim.Time.Step
				var b *Booster
				var mecoAlt, sep, sepAlt, cutAlt, cutVz float64
				var terminalPlans, preCaptureLosses, fallbackTicks int
				var fiveAt, threeAt, captureAt, rangeAtThree float64
				var earlyRejections, loggedRejections int
				var wasUsable bool
				var ignAlt, ignXErr, apex, ignitionTime, cutoff, burn, apexTime, exitRate float64
				var trace []string
				lastTraceSec := -1
				for step := 0; step < int(800/dt); step++ {
					sim.step(dt)
					if sim.mecoTime > 0 && mecoAlt == 0 {
						mecoAlt = sim.state.Altitude()
					}

					b = sim.detachedBooster()
					if b == nil {
						continue
					}
					if sep == 0 {
						sep = b.boostbackStartElapsed
						sepAlt = b.state.Altitude()
					}
					if b.landingPoweredPhase() {
						group := b.propulsion.Commissioned
						if group == boosterLandingMid && fiveAt == 0 {
							fiveAt = b.elapsed
						}
						if group == boosterLandingLow && threeAt == 0 {
							threeAt = b.elapsed
							x, y, _ := b.tower.decompose(b.state.Position, b.elapsed)
							tx, ty := b.tower.trackedTarget(b.towerArmAcross)
							rangeAtThree = math.Hypot(x-tx, y-ty)
						}
						if threeAt == 0 {
							earlyRejections = b.gfold.failures
						}
						if b.captureApproachActive() && captureAt == 0 {
							captureAt = b.elapsed
						}
						usable := b.gfoldCommandUsable()
						if b.gfold.failures > loggedRejections {
							t.Logf("REJECT %s %d at=%.2f aboveCatch=%.2f engines=%d capture=%t stage=%s status=%s previousUsable=%t",
								missionID, seed, b.elapsed, b.catchAltitude(b.state.Altitude()), b.propulsion.RunningEngines(),
								b.captureApproachActive(), b.gfold.solveStage, b.gfold.solverStatus, usable)
							loggedRejections = b.gfold.failures
						}
						if b.captureApproachActive() {
							if usable {
								terminalPlans++
							}
						} else if wasUsable && !usable {
							preCaptureLosses++
						}
						if b.landingGuidanceSource == "fallback" {
							fallbackTicks++
						}
						wasUsable = usable
					}
					if b.state.Altitude() > apex {
						apex = b.state.Altitude()
						apexTime = b.elapsed
					}
					if cutoff == 0 && b.phase == BoosterCoast {
						cutoff = b.elapsed
						cutAlt = b.state.Altitude()
						cutVz = b.state.RadialVelocity()
						burn = cutoff - b.boostbackBurnStart
						exitRate = b.attitude.Omega.Norm() * physics.RadToDeg
					}
					if ignAlt == 0 && b.phase == BoosterLandingBurn {
						ignitionTime = b.elapsed
						ignAlt = b.state.Altitude()
						along, across, _ := b.tower.decompose(b.state.Position, b.elapsed)
						targetX, targetY := b.tower.trackedTarget(b.towerArmAcross)
						ignXErr = math.Hypot(along-targetX, across-targetY)
					}
					if sec := int(b.elapsed); sec != lastTraceSec && b.state.Altitude() < 2500 &&
						(b.phase == BoosterCoast || b.landingPoweredPhase() || b.phase == BoosterCatchMissed) {
						lastTraceSec = sec
						along, across, _ := b.tower.decompose(b.state.Position, b.elapsed)
						gECEF := physics.ECIToECEF(b.state.Velocity.Sub(physics.CorotatingVelocity(b.state.Position)), b.elapsed)
						vAlong := gECEF.Dot(b.tower.along)
						vAcross := gECEF.Dot(b.tower.across)
						tAlong, tAcross := b.tower.trackedTarget(b.towerArmAcross)
						src := "fallback"
						if b.captureApproachActive() {
							src = "capture"
						} else if b.gfoldCommandUsable() {
							src = "gfold"
						}
						bodyECEF := physics.ECIToECEF(b.attitude.Orientation.Rotate(physics.Vec3{X: 1}), b.elapsed)
						cmdECEF := physics.ECIToECEF(b.landingCommandedDir, b.elapsed)
						desECEF := physics.ECIToECEF(b.landingActuatorCommand, b.elapsed)
						massNow := b.dryMass() + b.state.FuelMass
						var finWorld physics.Vec3
						if b.attitude.Surfaces != nil {
							finWorld = physics.ECIToECEF(b.attitude.Orientation.Rotate(b.attitude.Surfaces.Force), b.elapsed)
						}
						trace = append(trace, fmt.Sprintf("T+%.1f %s src=%s(%s) eng=%d/%d h=%.1f al=%+.1f ac=%+.1f vz=%.1f val=%+.1f vac=%+.1f bodyAl=%+.1f° cmdAl=%+.1f° desAl=%+.2f finAl=%+.2f mLim=%v fuel=%.1ft",
							b.elapsed, b.phase, src, b.gfold.lastFailureReason, b.propulsion.RunningEngines(), b.propulsion.Commissioned,
							b.state.Altitude()-b.tower.CatchHeight, along-tAlong, across-tAcross,
							-b.state.RadialVelocity(), vAlong, vAcross,
							math.Asin(physics.Clamp(bodyECEF.Dot(b.tower.along), -1, 1))*physics.RadToDeg,
							math.Asin(physics.Clamp(cmdECEF.Dot(b.tower.along), -1, 1))*physics.RadToDeg,
							desECEF.Dot(b.tower.along)/math.Max(massNow, 1),
							finWorld.Dot(b.tower.along)/math.Max(massNow, 1),
							b.landingActuatorMarginLimited, b.state.FuelMass/1000))
					}
					if b.catch.Crossed || b.phase == BoosterDestroyed ||
						b.phase == BoosterCaught || b.phase == BoosterSplashdown {
						break
					}
				}
				if b == nil {
					t.Fatalf("%s seed=%d: booster never separated", missionID, seed)
				}
				caught := b.phase == BoosterCaught && b.catch.Success &&
					b.catch.LugSupport[0] && b.catch.LugSupport[1] &&
					!b.catch.Impact && b.propulsion.RunningEngines() == 0
				t.Logf("LANDING %s %d caught=%t elapsedSinceIgnition=%.2f solves=%d rejected=%d "+
					"solverFailed=%d infeasible=%d terminalMiss=%d lossesBeforeCapture=%d fallbackSeconds=%.2f",
					missionID, seed, caught, b.elapsed-ignitionTime, b.gfold.solves, b.gfold.failures,
					b.gfold.solverFailed, b.gfold.infeasible, b.gfold.missRejected, preCaptureLosses, dt*float64(fallbackTicks))
				t.Logf("APPROACH %s %d fiveAt=%.2f threeAt=%.2f captureAt=%.2f rangeAtThree=%.2f rejectedBeforeThree=%d",
					missionID, seed, fiveAt, threeAt, captureAt, rangeAtThree, earlyRejections)
				t.Logf("EVENTS %s %d meco=%.2f mecoAlt=%.0f sep=%.2f sepAlt=%.0f full=%.2f cutAlt=%.0f cutVz=%.2f center=%t left=%t right=%t lugA=%.3f lugB=%.3f terminalTicks=%d returnMiss=%.1f abortAt=%.2f", missionID, seed, sim.mecoTime, mecoAlt, sep, sepAlt, b.boostbackBurnStart, cutAlt, cutVz, b.catch.CenterAccepted, b.catch.LugSupport[0], b.catch.LugSupport[1], b.lugContacts[0].at, b.lugContacts[1].at, terminalPlans, b.returnMiss, b.abortAt)
				t.Logf("PROFILE %s %d apex=%.1f ignition=%.2f apexTime=%.2f cutoff=%.2f burn=%.2f exitRate=%.2f", missionID, seed, apex, ignitionTime, apexTime, cutoff, burn, exitRate)
				targetAlong, targetAcross := b.tower.trackedTarget(b.catch.ArmAcross)
				if !caught {
					for _, line := range trace {
						t.Log(line)
					}
					t.Fatalf("%s seed=%d: catch failed at T+%.2f (ignAlt=%.0f m, ignXErr=%.0f m, gfoldFail=%q, abort=%v, fuel=%.1f t): phase=%s, along=%.2f m, across=%.2f m, "+
						"vertical=%.2f m/s, horizontal=%.2f m/s, tilt=%.2f deg, rate=%.2f deg/s",
						missionID, seed, b.elapsed, ignAlt, ignXErr, b.gfold.lastFailureReason, b.abortReason, b.state.FuelMass/1000,
						b.phase, b.catch.Along-targetAlong, b.catch.Across-targetAcross,
						b.catch.Vertical, b.catch.Horizontal, b.catch.Tilt, b.catch.AngularRate)
				}
				t.Logf("%s seed=%d: caught at T+%.2f s (ignAlt=%.0f m, ignXErr=%.0f m, fuel=%.1f t, along=%+.2f m, across=%+.2f m, Vz=%.2f m/s, Vh=%.2f m/s, tilt=%.2f deg, rate=%.2f deg/s)",
					missionID, seed, b.elapsed, ignAlt, ignXErr, b.state.FuelMass/1000, b.catch.Along-targetAlong, b.catch.Across-targetAcross,
					b.catch.Vertical, b.catch.Horizontal, b.catch.Tilt, b.catch.AngularRate)
			})
		}
	}
}
