package gfold

import (
	"math"
	"testing"

	"rocketTelemetrySim/simulator/physics"
)

func TestSearchCachesByHorizonAndObjective(t *testing.T) {
	s := superHeavyLanding(physics.Vec3{Z: 100}, physics.Vec3{Z: -20}, 12)
	q := NewSearch(s)
	const n = 10
	first := q.At(ObjectiveReachTarget, n)
	if first.Status != StatusOptimal {
		t.Fatalf("reference solve: %v", first.Status)
	}
	again := q.Plan(ObjectiveReachTarget, DefaultPlanOptions(n, n))
	if again.Status != StatusOptimal || &again.Accel[0] != &first.Accel[0] {
		t.Fatal("overlapping search did not reuse the fixed-time solution")
	}
	// With no tolerance this objective must fail even at a feasible time.
	bounded := q.At(ObjectiveWithinTolerance, n)
	if bounded.Status != StatusFailed || bounded.SolverStatus != "invalid-tolerance" {
		t.Fatalf("reused exact solution for a different objective: %v", bounded.Status)
	}
	if q.At(ObjectiveReachTarget, n+1).Nodes != n+1 || len(q.solutions) != 3 {
		t.Fatal("different horizons or objectives shared a cache entry")
	}
}

func TestSearchRequiresCompleteSlewReference(t *testing.T) {
	s := superHeavyLanding(physics.Vec3{Z: 100}, physics.Vec3{Z: -20}, 11)
	s.SlewRate = 0.1
	s.SlewReference = make([]physics.Vec3, 11)
	for i := range s.SlewReference {
		s.SlewReference[i].Z = 10
	}
	q := NewSearch(s)
	if got := q.At(ObjectiveReachTarget, 10); got.Status != StatusOptimal {
		t.Fatalf("complete reference failed: %v", got.SolverStatus)
	}
	if got := q.Plan(ObjectiveReachTarget, DefaultPlanOptions(11, 11)); got.Status != StatusFailed || got.SolverStatus != "invalid-setup" {
		t.Fatalf("short reference silently disabled slew: %v (%s)", got.Status, got.SolverStatus)
	}
}

func TestSearchWithinToleranceEnforcesBound(t *testing.T) {
	s := superHeavyLanding(physics.Vec3{X: 5, Z: 100}, physics.Vec3{Z: -20}, 10)
	s.Nodes, s.Objective = 10, ObjectiveWithinTolerance
	for _, invalid := range []float64{-1, 0, math.NaN(), math.Inf(1)} {
		s.MissTolerance = invalid
		if got := Solve(s); got.Status != StatusFailed || got.SolverStatus != "invalid-tolerance" {
			t.Fatalf("accepted tolerance %g", invalid)
		}
	}
	s.MissTolerance = 0.5
	if got := Solve(s); got.Status != StatusOptimal || !(got.Miss <= s.MissTolerance+1e-5) {
		t.Fatalf("bounded landing: %v, miss %g m", got.Status, got.Miss)
	}
	// Relaxing the terminal position must not permit an instantaneous
	// reversal of the thrust direction between consecutive nodes.
	s.SlewRate = 0.01
	s.SlewReference = make([]physics.Vec3, s.Nodes+1)
	for i := range s.SlewReference {
		s.SlewReference[i].X = 10 - 20*float64(i%2)
	}
	if got := Solve(s); got.Status == StatusOptimal {
		t.Fatal("bounded objective ignored the slew constraint")
	}
}
