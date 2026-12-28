package simulator

import (
	"testing"

	"rocketTelemetrySim/simulator/orbit/gfold"
	"rocketTelemetrySim/simulator/physics"
)

func TestGateTrackingAccountsForAngularMomentum(t *testing.T) {
	st := gfold.State{Position: physics.Vec3{Z: 30}, Velocity: physics.Vec3{Z: -15}}
	cmd := physics.Vec3{X: 2, Y: 3, Z: 14}
	gate := physics.Vec3{X: -2}
	r := landingResponse{axis: physics.Vec3{Z: 1}, lever: 20}
	steady := r.trackCaptureGate(st, gate, cmd)
	r.rate.Y = 0.08
	turn := r.trackCaptureGate(st, gate, cmd)
	if turn.Y >= steady.Y || turn.X != steady.X || turn.Z != cmd.Z {
		t.Fatalf("roll-free pitch correction changed independent axes: steady %v turning %v", steady, turn)
	}
	st.Velocity.Y = -r.lever * r.rate.Y
	if got := r.trackCaptureGate(st, gate, cmd); got != steady {
		t.Fatalf("same centre-of-percussion velocity produced %v, want %v", got, steady)
	}
	st.Position.Z = 1000
	if got := r.trackCaptureGate(st, gate, cmd); got != cmd {
		t.Fatalf("gate feedback began too early: %v", got)
	}
}

func TestLandingResponseNozzleAndBody(t *testing.T) {
	r := landingResponse{axis: physics.Vec3{Z: 1}, lever: 10, bandwidth: 1, damping: 1, maxAlpha: 0.4, maxGimbal: 0.2, gimbalRate: 0.1}
	heavy := r
	heavy.lever *= 2
	command := physics.Vec3{X: 1, Z: 1}
	a := r.advance(command, 15, 0.05)
	heavy.advance(command, 15, 0.05)
	if a.X >= 0 || r.rate.X <= 0 || r.axis.X <= 0 {
		t.Fatalf("first thrust and body must turn in opposite directions: %+v %+v", a, r)
	}
	if r.nozzle.Norm() > 0.005001 || heavy.rate.X <= 0 || heavy.rate.X >= r.rate.X {
		t.Fatalf("slew or inertia ignored: %+v %+v", r, heavy)
	}
	for i := 0; i < 100; i++ {
		a = r.advance(command, 15, 0.05)
	}
	if a.X <= 0 || r.nozzle.Norm() > 0.2 {
		t.Fatalf("failed to turn: %+v %+v", a, r)
	}
}

func TestCaptureDriftReachable(t *testing.T) {
	// Same position and speed, opposite directions. A pass moving toward
	// the tower can brake at 2 m/s², an outward pass cannot return in time.
	if !captureDriftReachable(16, 0, -8, 0, 4, 2, 0, 0) || captureDriftReachable(16, 0, 8, 0, 4, 2, 0, 0) {
		t.Fatal("incorrect approach direction or stopping distance")
	}
	if captureDriftReachable(0, 0, 0, 10, 2, 2, 2, 5) {
		t.Fatal("insufficient braking authority")
	}
}
