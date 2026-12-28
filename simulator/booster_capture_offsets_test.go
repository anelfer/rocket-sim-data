package simulator

import (
	"math"
	"testing"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
)

func TestCaptureBearingCenterTracksCarriage(t *testing.T) {
	tw := newCatchTower(testBoosterConfig(t))
	for _, arc := range []float64{-tw.ArmTrackRange, 0, tw.ArmTrackRange} {
		along, across := tw.trackedTarget(arc)
		q, _ := physics.AimBasis(tw.up, tw.along.Scale(along).Add(tw.across.Scale(across)))
		center := tw.captureBearingCenter(q, 0, along, arc)
		poses := tw.lugPoses(physics.Vec3{X: along, Y: center}, q, 0)
		left, right := tw.supportSide(poses[0], arc, tw.ArmGap), tw.supportSide(poses[1], arc, tw.ArmGap)
		if left*right != -1 {
			t.Fatalf("arc=%v center=%v: bearing sides %d,%d", arc, center, left, right)
		}
	}
}

func TestCaptureOffsetUsesMassCenterToLugLever(t *testing.T) {
	tw := newCatchTower(testBoosterConfig(t))
	b := newTestBooster(t, tw.TargetECEF(), physics.Vec3{}, 0)
	angle := 2 * physics.DegToRad
	q, _ := physics.AimBasis(tw.up.Scale(math.Cos(angle)).Add(tw.across.Scale(math.Sin(angle))), tw.along)
	lever := tw.LugHeight - b.gimbalArm()
	b.sensedOmega = physics.Vec3{Y: 0.02}
	r, v := b.captureOffsets(q, lever)
	if math.Abs(r.Dot(tw.across)-lever*math.Sin(angle)) > 1e-6 || math.Abs(v.Dot(tw.across)+0.02*lever*math.Cos(angle)) > 0.01 {
		t.Fatalf("lever=%.2f offset=%.3f rate=%.3f", lever, r.Dot(tw.across), v.Dot(tw.across))
	}
}

func TestCrossDriftChecksBrakingBeforeContact(t *testing.T) {
	tw := newCatchTower(testBoosterConfig(t))
	p := tw.TargetECEF().Add(tw.up.Scale(40)).Add(tw.across.Scale(16))
	b := newTestBooster(t, p, physics.CorotatingVelocity(p), 0)
	b.sensedOrientation, _ = physics.AimBasis(tw.up, tw.along)
	b.setEngineGroup(3)
	for _, speed := range []float64{16, -16, 0} {
		v := physics.CorotatingVelocity(p).Add(tw.across.Scale(speed))
		nav := orbit.NewNavState(p, v, physics.Vec3{}, 330000, 0, 0, 0, orbit.PhaseEntry)
		if b.crossDriftUnsafe(nav) != (speed > 0) {
			t.Errorf("unexpected corridor decision at %.1f m/s", speed)
		}
	}
}
