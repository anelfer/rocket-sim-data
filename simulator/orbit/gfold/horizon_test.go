package gfold

import (
	"testing"

	"rocketTelemetrySim/simulator/physics"
)

func TestCommandInterpolatesIntegratedFOH(t *testing.T) {
	const dt = 1.6
	p0 := physics.Vec3{X: 120, Y: -14, Z: 835}
	v0 := physics.Vec3{X: -17, Y: 22, Z: -250}
	u0 := physics.Vec3{X: 6, Y: -10, Z: 60}
	jerk := physics.Vec3{X: 3, Y: 0.1, Z: -7}
	a0 := u0.Add(physics.Vec3{Z: -9.81})
	state := func(s float64) (physics.Vec3, physics.Vec3, physics.Vec3) {
		p := p0.Add(v0.Scale(s)).Add(a0.Scale(s * s / 2)).Add(jerk.Scale(s * s * s / 6))
		v := v0.Add(a0.Scale(s)).Add(jerk.Scale(s * s / 2))
		return u0.Add(jerk.Scale(s)), p, v
	}
	u1, p1, v1 := state(dt)
	traj := Trajectory{Step: dt, Nodes: 1, Accel: []physics.Vec3{u0, u1},
		Position: []physics.Vec3{p0, p1}, Velocity: []physics.Vec3{v0, v1}}
	for _, s := range []float64{0, 0.21, dt / 2, 1.39, dt} {
		gotU, gotP, gotV := traj.Command(s)
		u, p, v := state(s)
		if gotU.Sub(u).Norm() > 1e-10 || gotP.Sub(p).Norm() > 1e-10 || gotV.Sub(v).Norm() > 1e-10 {
			t.Fatalf("t=%g got %v %v %v, want %v %v %v", s, gotU, gotP, gotV, u, p, v)
		}
	}
}

func TestPlanPrioritizesAcceptanceBeforeFuel(t *testing.T) {
	candidates := []Trajectory{
		{Status: StatusOptimal, Miss: 0.8, FuelUsed: 1},
		{Status: StatusOptimal, Miss: 0.1, FuelUsed: 3},
		{Status: StatusOptimal, Miss: 0.5, FuelUsed: 2},
	}
	opt := PlanOptions{MinNodes: 2, MaxNodes: 4, Coarse: 3, AcceptanceTolerance: 0.5}
	got := planHorizons(opt, func(n int) Trajectory { return candidates[n-2] })
	if got.Miss != 0.5 || got.FuelUsed != 2 {
		t.Fatalf("expected cheapest accepted plan, got miss=%g fuel=%g", got.Miss, got.FuelUsed)
	}
}

func TestPlanRetriesMissedNarrowHorizon(t *testing.T) {
	opt := PlanOptions{MinNodes: 10, MaxNodes: 15, Coarse: 3, AcceptanceTolerance: 0.5}
	calls := map[int]int{}
	got := planHorizons(opt, func(n int) Trajectory {
		calls[n]++
		if n == 11 {
			return Trajectory{Status: StatusOptimal, Nodes: n}
		}
		return Trajectory{Status: StatusInfeasible}
	})
	if got.Status != StatusOptimal || got.Nodes != 11 {
		t.Fatalf("skipped feasible horizon: %v", calls)
	}
	for n, count := range calls {
		if count != 1 {
			t.Fatalf("solved %d intervals %d times", n, count)
		}
	}
}

func TestPlanPreservesSolverFailureAndWideSearchBudget(t *testing.T) {
	opt := PlanOptions{MinNodes: 10, MaxNodes: 16, Coarse: 3}
	for _, status := range []Status{StatusFailed, StatusInfeasible} {
		calls := 0
		got := planHorizons(opt, func(n int) Trajectory {
			calls++
			if n == opt.MinNodes {
				return Trajectory{Status: status}
			}
			return Trajectory{Status: StatusInfeasible}
		})
		if got.Status != status || calls != opt.Coarse {
			t.Fatalf("status %v, calls %d; want %v, %d", got.Status, calls, status, opt.Coarse)
		}
	}
}

func TestTrajectoryFixedPrefix(t *testing.T) {
	z := func(v float64) physics.Vec3 { return physics.Vec3{Z: v} }
	rise := &Trajectory{Nodes: 2, Step: 0.25, Accel: []physics.Vec3{z(0), z(1), z(2)},
		Position: []physics.Vec3{z(10), z(9), z(8)}, Velocity: []physics.Vec3{z(-4), z(-4), z(-4)}, Mass: []float64{12, 11, 10}}
	plan := Trajectory{Prefix: rise, Nodes: 1, Step: 1, Accel: []physics.Vec3{z(3), z(4)},
		Position: []physics.Vec3{z(8), z(4)}, Velocity: []physics.Vec3{z(-4), z(-4)}, Mass: []float64{10, 8}}
	if plan.TimeOfFlight() != 1.5 {
		t.Fatalf("combined duration %v", plan.TimeOfFlight())
	}
	for _, tc := range []struct{ at, acc, pos, mass float64 }{{-1, 0, 10, 12}, {.25, 1, 9, 11}, {.5, 3, 8, 10}, {1, 3.5, 6, 9}, {2, 4, 4, 8}} {
		a, p, v := plan.Command(tc.at)
		if a != z(tc.acc) || p != z(tc.pos) || v != z(-4) || plan.MassAt(tc.at) != tc.mass {
			t.Fatalf("at %v got a=%v p=%v v=%v m=%v", tc.at, a, p, v, plan.MassAt(tc.at))
		}
	}
}
