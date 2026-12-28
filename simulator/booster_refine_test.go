package simulator

import (
	"math"
	"testing"

	"rocketTelemetrySim/simulator/orbit/gfold"
	"rocketTelemetrySim/simulator/physics"
)

func TestRefineLandingTimeChecksBothNeighbours(t *testing.T) {
	for _, tc := range []struct{ first, want, max int }{{4, 6, 6}, {6, 4, 6}, {7, 8, 9}, {7, 6, 9}} {
		seen := map[int]bool{}
		at := func(obj gfold.Objective, n int) gfold.Trajectory {
			if obj != gfold.ObjectiveReachTarget || n < 4 || n > tc.max || seen[n] {
				t.Fatalf("unexpected or repeated candidate: objective %v, nodes %d", obj, n)
			}
			seen[n] = true
			return gfold.Trajectory{Status: gfold.StatusOptimal, Nodes: n}
		}
		refine := func(base gfold.Trajectory, obj gfold.Objective) gfold.Trajectory {
			if obj != gfold.ObjectiveReachTarget || !seen[base.Nodes] {
				t.Fatal("refinement changed objective or skipped the base solve")
			}
			if base.Nodes == tc.want {
				return gfold.Trajectory{Status: gfold.StatusOptimal, Nodes: base.Nodes, Miss: 0.25}
			}
			return gfold.Trajectory{Status: gfold.StatusInfeasible}
		}
		first := at(gfold.ObjectiveReachTarget, tc.first)
		got := refineLandingTime(first, gfold.ObjectiveReachTarget, tc.max, 0.5, at, refine)
		if got.Status != gfold.StatusOptimal || got.Nodes != tc.want || got.Miss != 0.25 {
			t.Fatalf("from %d wanted refined %d, got %d (%v)", tc.first, tc.want, got.Nodes, got.Status)
		}
	}
}

func TestRefineLandingTimeNeverExecutesBase(t *testing.T) {
	first := gfold.Trajectory{Status: gfold.StatusOptimal, Nodes: 8}
	for _, miss := range []float64{0.5, 0.51} {
		at := func(_ gfold.Objective, n int) gfold.Trajectory {
			if n < 6 || n > 10 {
				t.Fatalf("unbounded retry at %d nodes", n)
			}
			return gfold.Trajectory{Status: gfold.StatusFailed}
		}
		refine := func(base gfold.Trajectory, obj gfold.Objective) gfold.Trajectory {
			if base.Status != gfold.StatusOptimal || base.Nodes != first.Nodes {
				t.Fatal("refinement used failed candidate")
			}
			switch obj {
			case gfold.ObjectiveReachTarget:
				return gfold.Trajectory{Status: gfold.StatusFailed, SolverStatus: "numerical"}
			case gfold.ObjectiveWithinTolerance:
				base.Miss = miss
				return base
			default:
				t.Fatal("removed the horizontal constraint")
				return gfold.Trajectory{}
			}
		}
		got := refineLandingTime(first, gfold.ObjectiveReachTarget, 20, 0.5, at, refine)
		if miss == 0.5 && (got.Status != gfold.StatusOptimal || got.Miss != miss) {
			t.Fatal("discarded a refined solution on the boundary")
		}
		if miss > 0.5 && (got.Status != gfold.StatusFailed || got.SolverStatus != "numerical") {
			t.Fatal("returned an unchecked plan or lost the original failure")
		}
	}
}

func TestTerminalGridPreservesCrossingTime(t *testing.T) {
	st := gfold.State{Position: physics.Vec3{Z: 26.4}, Velocity: physics.Vec3{Z: -17}}
	target := physics.Vec3{X: -2, Z: -13}
	const left = 2.13
	for _, tc := range []struct {
		grid landingGrid
		want float64
	}{
		{brakingGrid, 1.76}, // 26.4 m at 15 m/s average
		{continuationGrid, left},
	} {
		duration, dt := tc.grid.timing(st, target, left)
		n := math.Round(duration / dt)
		if math.Abs(duration-tc.want) > 1e-10 || math.Abs(n*dt-tc.want) > 1e-10 || n < 4 || n > gfoldNodes {
			t.Fatalf("grid %d rounded crossing %.3f to %g x %g", tc.grid, tc.want, n, dt)
		}
	}
	for _, grid := range []landingGrid{nominalGrid, delayedGrid} {
		if duration, dt := grid.timing(st, target, left); duration != left || dt != gfoldMinStep {
			t.Fatal("terminal retry changed nominal engine schedule")
		}
	}
	st.Velocity.Z = 2.19
	if duration, dt := brakingGrid.timing(st, physics.Vec3{Z: -2.2}, left); duration != left || dt > gfoldMaxStep {
		t.Fatalf("applied descent estimate during climb: %g, %g", duration, dt)
	}
	st.Position.Z = 0
	if duration, dt := brakingGrid.timing(st, target, left); duration != left || dt <= 0 {
		t.Fatalf("invalid time at crossing: %g, %g", duration, dt)
	}
}

func TestGateSteeringDoesNotAddThrottle(t *testing.T) {
	b := newTestBooster(t, physics.Vec3{X: physics.EarthRadius + 200}, physics.Vec3{}, 370)
	b.phase = BoosterLandingBurn
	b.setEngineGroup(boosterLandingLow)
	b.sensedOrientation = physics.IdentityQuaternion()
	b.attitude.Inertia.Iyy = 3e8
	b.gfold.tilt = landingPoweredMaxTilt
	f := b.newLandingFrame()
	if _, ok := b.landingResponse(f); !ok {
		t.Fatal("missing attitude response")
	}
	st := gfold.State{Position: physics.Vec3{X: 15, Z: 30}, Velocity: physics.Vec3{Z: -15}}
	up := physics.Vec3{Z: 12}
	traj := gfold.Trajectory{Nodes: 1, Step: 2, Accel: []physics.Vec3{up, up},
		Position: []physics.Vec3{st.Position, {X: 15}}, Velocity: []physics.Vec3{st.Velocity, st.Velocity}}
	got := b.gfoldTrack(f, &traj, st, 0)
	if math.Hypot(got.X, got.Y) < 0.01 || math.Abs(got.Norm()-up.Norm()) > 1e-8 {
		t.Fatalf("wanted steering at the scheduled thrust, got %v", got)
	}
	st.Velocity.Z -= 1
	if boosted := b.gfoldTrack(f, &traj, st, 0); boosted.Norm() <= up.Norm() {
		t.Fatal("lost vertical speed feedback")
	}
}
