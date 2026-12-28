package simulator

import (
	"math"

	"rocketTelemetrySim/simulator/physics"
)

// Each lug is a bearing segment parallel to body Y on a bracket along ±Z.
// The two contacts need not occur in the same integrator step. The first
// supported pad is treated as compliant until the second reaches the deck;
// this is a kinematic test, not a model of load transfer or rail deflection.
type lugContact struct {
	crossed, supported, safe bool
	at                       float64
	side                     int
}

type lugPose struct {
	center, half physics.Vec3
}

func (t CatchTower) lugPoses(center physics.Vec3, q physics.Quaternion, at float64) [2]lugPose {
	local := func(v physics.Vec3) physics.Vec3 {
		e := physics.ECIToECEF(q.Rotate(v), at)
		return physics.Vec3{X: e.Dot(t.along), Y: e.Dot(t.across), Z: e.Dot(t.up)}
	}
	span := local(physics.Vec3{Z: t.BodyRadius + t.LugProjection})
	half := local(physics.Vec3{Y: t.LugWidth / 2})
	return [2]lugPose{{center.Sub(span), half}, {center.Add(span), half}}
}

// Return the side of the finite beam supporting the full 20 cm bearing.
func (t CatchTower) supportSide(p lugPose, arc, gap float64) int {
	if t.LugProjection <= 0 || t.LugWidth <= 0 || p.half.Norm() < 1e-9 {
		return 0
	}
	for _, side := range []int{-1, 1} {
		arm := t.armGeometry(float64(side), arc, gap)
		d := p.center.Sub(arm.pivot)
		if math.Abs(d.Dot(arm.normal))+math.Abs(p.half.Dot(arm.normal)) <= t.ArmWidth/2 &&
			math.Abs(d.Dot(arm.direction)-t.ArmLength/2)+math.Abs(p.half.Dot(arm.direction)) <= t.ArmLength/2 {
			return side
		}
	}
	return 0
}

func (b *Booster) sampleLugs(prev VehicleState, prevQ physics.Quaternion, start, prevArc, prevGap float64) {
	t := b.tower
	dt := b.elapsed - start
	if dt <= 0 {
		return
	}
	poses := func(st VehicleState, q physics.Quaternion, at float64) [2]lugPose {
		point, _ := b.catchPointAt(st, q)
		x, y, z := t.decompose(point, at)
		return t.lugPoses(physics.Vec3{X: x, Y: y, Z: z}, q, at)
	}
	old := poses(prev, prevQ, start)
	now := poses(b.state, b.attitude.Orientation, b.elapsed)
	begin := towerSample{prev, prevQ, start, prevArc, prevGap}
	last := 0.0
	for i, p := range now {
		c := &b.lugContacts[i]
		a := old[i]
		if c.crossed || a.center.Z <= t.deckHeight() || p.center.Z > t.deckHeight() {
			continue
		}
		delta := p.center.Sub(a.center)
		f := (t.deckHeight() - a.center.Z) / delta.Z
		at := b.sampleTowerStep(begin, f)
		pad := poses(at.state, at.q, at.at)[i]
		side := t.supportSide(pad, at.arc, at.gap)
		*c = lugContact{crossed: true, supported: side != 0, side: side, at: at.at,
			safe: b.towerGo() && -delta.Z/dt <= t.MaxVertical && math.Hypot(delta.X, delta.Y)/dt <= t.MaxHorizontal}
		last = math.Max(last, f)
	}

	// Check the first bearing up to the instant the second reaches the deck.
	// Using the end of the integration tick can report a slip after capture.
	arc, gap := b.towerArmAcross, b.towerArmGap
	if b.lugContacts[0].crossed && b.lugContacts[1].crossed {
		if last == 0 {
			return
		}
		at := b.sampleTowerStep(begin, last)
		now = poses(at.state, at.q, at.at)
		arc, gap = at.arc, at.gap
	}
	for i, p := range now {
		c := &b.lugContacts[i]
		if c.supported && t.supportSide(p, arc, gap) != c.side {
			c.supported = false
		}
	}
}
