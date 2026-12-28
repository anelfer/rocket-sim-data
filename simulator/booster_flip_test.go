package simulator

import (
	"math"
	"slices"
	"testing"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

func TestBoosterPropellantSecondMoment(t *testing.T) {
	b := newTestBooster(t, physics.Vec3{X: physics.EarthRadius + 60000}, physics.Vec3{}, 140)
	ox, fuel := b.propulsion.OxTank, b.propulsion.FuelTank
	os, fs := vehicle.TankSpans(b.Config.FirstStage, b.Config.FirstStageLength)
	r := b.Config.Diameter / 2
	oxInitial, fuelInitial := ox.Mass, fuel.Mass
	for _, fractions := range [][2]float64{{0.15, 0.1}, {0, 0.5}, {0.6, 0}, {0, 0}} {
		ox.Mass = oxInitial * fractions[0]
		fuel.Mass = fuelInitial * fractions[1]
		com, x, length := b.massLayout()
		component := func(mass, h, center float64) float64 {
			return physics.CylinderInertia(mass, r, h).Iyy + mass*(center-com)*(center-com)
		}
		want := component(ox.Mass, os.Height()*ox.FillFraction(), vehicle.LiquidCenter(os, ox.FillFraction(), ox.Settled)) +
			component(fuel.Mass, fs.Height()*fuel.FillFraction(), vehicle.LiquidCenter(fs, fuel.FillFraction(), fuel.Settled))
		got := component(ox.Mass+fuel.Mass, length, x)
		if math.IsNaN(got) || math.Abs(got-want) > 1e-8*math.Max(1, want) {
			t.Fatalf("fractions %v: combined inertia %.3f, sum of tanks %.3f", fractions, got, want)
		}
	}
}

func TestBoostbackOuterRingValveLead(t *testing.T) {
	b := newTestBooster(t, physics.Vec3{X: physics.EarthRadius + 60000}, physics.Vec3{}, 140)
	for i, layout := range b.engineLayout {
		if layout.Ring != 2 {
			continue
		}
		e := b.propulsion.Engines[i]
		e.Turbopump.Config.ValveRate = 2
		e.Turbopump.OxValve, e.Turbopump.FuelValve = 0.1, 0.2
	}
	if got, want := b.outerRingValveLead(), (b.minThrottle()-0.1)/4; math.Abs(got-want) > 1e-9 {
		t.Fatalf("lead %.4f, expected half the remaining valve travel %.4f", got, want)
	}
	b.setBoostbackEngineGroup(boosterBoostbackFull)
	if b.outerRingValveLead() != 0 {
		t.Fatal("running engines must not require startup lead")
	}
}

func TestBoostbackSlewIsolation(t *testing.T) {
	pos := physics.Vec3{X: physics.EarthRadius + 60000}
	b := newTestBooster(t, pos, physics.Vec3{}, 140)
	b.boostbackBurnStart = b.elapsed
	b.setBoostbackEngineGroup(boosterBoostbackFull)
	b.sensedFuelMass = b.propulsion.PropellantMass()
	b.sensedOrientation = physics.Quaternion{W: 1}
	fins := b.attitude.Surfaces
	fins.Deflection[0], fins.Command[0] = 0.1, 0.2
	deflection, command := slices.Clone(fins.Deflection), slices.Clone(fins.Command)
	nav := orbit.NavState{Position: pos, Altitude: 60000, Frame: physics.NewLocalFrame(pos),
		AirRelativeVelocity: physics.Vec3{Y: 1000}, DynamicPressure: 200}
	_, checkpoints := b.predictPostSlewState(nav, physics.Vec3{X: 1}, slewPredictStep, []float64{slewPredictStep})
	if !slices.Equal(fins.Deflection, deflection) || !slices.Equal(fins.Command, command) {
		t.Fatal("predictor moved the real grid fins")
	}
	if len(checkpoints) != 1 || checkpoints[0].Throttle != boostbackThrottleLimit {
		t.Fatalf("expected aligned throttle limit, got %+v", checkpoints)
	}
}
