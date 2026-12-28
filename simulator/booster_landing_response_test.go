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

func TestLandingRotationBrakingLead(t *testing.T) {
	r := landingResponse{lever: 10, maxGimbal: 0.2, bandwidth: 1, gimbalRate: 0.3}
	rate := physics.Vec3{Y: 0.06}
	// Stopping distance is omega²/(2 alpha); reversing rotation reverses lead.
	slow := r.stoppingLead(rate, 15, 0.2, 1)
	fast := r.stoppingLead(rate.Scale(-2), 15, 0.2, 1)
	if slow.Y <= 0 || fast != slow.Scale(-4) || slow.X != 0 || slow.Z != 0 {
		t.Fatalf("unexpected leads %v and %v", slow, fast)
	}
	heavy := r
	heavy.lever *= 4
	if heavy.stoppingLead(rate, 15, 0.2, 1).Y <= slow.Y || heavy.slewLimit(15, 0.2) >= r.slewLimit(15, 0.2) {
		t.Fatal("larger inertia did not lengthen angular stopping or constrain the planner")
	}
	if r.stoppingLead(rate.Scale(100), 15, 0.2, 1).Norm() > r.maxGimbal || r.stoppingLead(rate, 15, 0.2, 0).Norm() != 0 {
		t.Fatal("braking correction ignored handoff or gimbal limit")
	}
}

func TestArmApproachDampsRotationInsideWindow(t *testing.T) {
	tower := CatchTower{MaxHorizontal: 2, CorridorAlong: 6, MaxTilt: 5}
	along := physics.Vec3{X: 1}
	r := landingResponse{lever: 12, bandwidth: 1.2, damping: 1, axis: physics.Vec3{Z: 1}}
	// Same centre-of-percussion speed. Only the direction of rotation differs.
	hold := func(rate float64) float64 {
		r.rate = along.Scale(rate)
		return r.brakeAlongArms(tower, along, 0, -r.lever*rate, 1, 2.5, 12, 0, -0.5)
	}
	if hold(0) != 0 || hold(0.01) >= 0 || hold(-0.01) <= 0 {
		t.Fatal("near contact the attitude command must oppose rotation")
	}
	r.rate = physics.Vec3{}
	const inward = -0.4
	if got := r.brakeAlongArms(tower, along, 4, -3, 12, 6, 12, 0, inward); got <= 0 {
		t.Fatalf("continued to accelerate inward despite braking room: %g", got)
	}
	if got := r.brakeAlongArms(tower, along, 18, -1, 12, 6, 12, 0, inward); got != inward {
		t.Fatalf("interrupted corridor guidance before the support was reachable: %g", got)
	}
	if got := r.brakeAlongArms(tower, along, -7, 0, 4.5, 4, 12, 0, 0.6); got != 0.6 {
		t.Fatalf("suppressed outward correction after passing the window: %g", got)
	}
	if got := r.brakeAlongArms(tower, along, 1.5, -3, 4.5, 4, 12, 0, 1.5); got < 1.5 {
		t.Fatalf("limited braking below the required acceleration: %g", got)
	}
	if got := r.brakeAlongArms(tower, along, 0, -4, 4, 4, 12, 0, 1.5); got < 1.5 {
		t.Fatalf("attitude hold suppressed urgent braking: %g", got)
	}
}
