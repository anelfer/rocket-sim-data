package simulator

import (
	"math"
	"math/rand"
	"testing"

	"rocketTelemetrySim/simulator/orbit/gfold"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/propulsion"
	"rocketTelemetrySim/simulator/vehicle"
)

func TestLandingStartupAgainstPropulsion(t *testing.T) {
	b := newTestBooster(t, physics.Vec3{X: physics.EarthRadius + 1500}, physics.Vec3{}, 350)
	b.prevAxialAccel = 12
	b.lowThrottleThrustFraction = 0.425
	b.propulsion.FuelTank.Settled, b.propulsion.OxTank.Settled = 0, 0
	alt := b.state.Altitude()
	atm := physics.Atmosphere(alt)
	env := PropulsionEnvironment{AmbientPressure: atm.Pressure, AxialAcceleration: b.prevAxialAccel,
		Gravity: physics.GravityMagnitudeAtAltitude(alt), StructureTemperature: atm.Temperature}
	stage := b.Config.FirstStage
	thrust := vehicle.ThrustAtAltitude(stage, atm.Pressure)
	isp := stage.VacuumISP - (stage.VacuumISP-stage.SeaLevelISP)*atm.Pressure/physics.Atmosphere(0).Pressure
	flow := thrust / (isp * physics.G0)
	for _, dt := range []float64{0.05, 0.1} {
		if dt == 0.1 {
			// Check that the predictor reads the installed engine configuration.
			b.propulsion.Engines[0].Config.Turbopump.ValveRate *= 0.9
		}
		p := b.newLandingStartup(dt)
		if p == nil {
			t.Fatal("missing startup curve")
		}
		for _, fraction := range []float64{p.minimum, (p.minimum + 1) / 2, 1} {
			e := propulsion.NewEngine(b.propulsion.Engines[0].Config, rand.New(rand.NewSource(11)), nil, atm.Temperature)
			e.Sensors, e.Chamber.NoiseScale = nil, 0
			e.Start()
			s := *b.propulsion
			s.Engines, s.Commissioned = []*propulsion.Engine{e}, 1
			var impulse float64
			for i := 1; i <= int(math.Round(1/dt)); i++ {
				// Hold feed conditions fixed, as in the one-second engine test.
				fuel, ox := *b.propulsion.FuelTank, *b.propulsion.OxTank
				fuel.Settled, ox.Settled = 1, 1
				s.FuelTank, s.OxTank = &fuel, &ox
				s.Update(dt, b.throttleForPhysicalThrust(fraction), env)
				f, q := p.sample(float64(i)*dt, fraction)
				wantF, wantQ := s.TotalThrust/thrust, (s.TotalFuelFlow+s.TotalOxFlow)/flow
				if math.Abs(f-wantF) > 1e-10 || math.Abs(q-wantQ) > 1e-10 {
					t.Fatalf("dt=%g, fraction=%g, step=%d: got (%g,%g), want (%g,%g)", dt, fraction, i, f, q, wantF, wantQ)
				}
				impulse += wantF * dt
			}
			if got := p.delay(fraction); !(got > 0 && got < 1) || math.Abs(1-got-impulse/fraction) > 1e-10 {
				t.Fatalf("fraction %g: delay %g inconsistent with impulse %g", fraction, got, impulse)
			}
			t.Logf("step %.2f s, target %.3f, delay %.3f s", dt, fraction, p.delay(fraction))
		}
	}
}

func TestLandingStartupImpulseAcrossSteps(t *testing.T) {
	b := newTestBooster(t, physics.Vec3{X: physics.EarthRadius + 1500}, physics.Vec3{}, 350)
	for _, dt := range []float64{0.05, 0.07} {
		p := b.newLandingStartup(dt)
		if p == nil {
			t.Fatal("missing startup curve")
		}
		const target = 0.778
		var impulse, fuel float64
		for i := 0; i < 10; i++ {
			f, q, _ := p.mean(float64(i)/10, 0.1, target)
			impulse += f * 0.1
			fuel += q * 0.1
		}
		if math.Abs(impulse-target*(1-p.delay(target))) > 1e-10 {
			t.Fatalf("dt=%g: integrated thrust and delay disagree", dt)
		}
		_, total, _ := p.mean(0, 1, target)
		if math.Abs(fuel-total) > 1e-10 {
			t.Fatalf("dt=%g: fuel depends on prediction step", dt)
		}
	}
}

func TestLandingStartupIsolated(t *testing.T) {
	pos := physics.Vec3{X: physics.EarthRadius + 1500}
	b := newTestBooster(t, pos, physics.Vec3{}, 350)
	ref := newTestBooster(t, pos, physics.Vec3{}, 350)
	b.propulsion.FuelTank.Settled, b.propulsion.OxTank.Settled = 0.2, 0.3
	e := b.propulsion.Engines[0]
	before := *e.Turbopump
	p := b.newLandingStartup(0.05)
	if p == nil || b.rng.Int63() != ref.rng.Int63() || b.propulsion.FuelTank.Settled != 0.2 ||
		b.propulsion.OxTank.Settled != 0.3 || *e.Turbopump != before {
		t.Fatal("startup calculation failed or changed the flight engine, feed or RNG")
	}
	const target = 0.778
	if f, q := p.sample(0, target); f != 0 || q != 0 {
		t.Fatal("thrust or flow before the first tick")
	}
	if f, q := p.sample(1.05, target); f != target || q != target {
		t.Fatal("startup curve extended into the steady interval")
	}
	if b.newLandingStartup(0) != nil || (&Booster{}).newLandingStartup(0.05) != nil {
		t.Fatal("accepted invalid step or missing propulsion")
	}
}

func TestLandingStartupStepStraddlesThrottleChange(t *testing.T) {
	b := newTestBooster(t, physics.Vec3{X: physics.EarthRadius + 1500}, physics.Vec3{}, 350)
	p := b.newLandingStartup(.05)
	const full, want = 80., 40.
	f, q, last := p.mean(.95, .05, 1)
	mean, end := landingResponseStep(last*full, want, .05)
	a, m, e := p.advance(.95, .1, full, 0, want)
	if math.Abs(a-(full*f+mean)/2) > 1e-8 || math.Abs(m-(full*q+mean)/2) > 1e-8 || math.Abs(e-end) > 1e-8 {
		t.Fatalf("partial startup step a=%.3f flow=%.3f end=%.3f", a, m, e)
	}
	age := 0.
	for i := 0; i < 10; i++ {
		age += .1
	}
	a, m, e = p.advance(age, .1, full, full, want)
	mean, end = landingResponseStep(full, want, .1)
	if a != mean || m != mean || e != end {
		t.Fatalf("replayed startup after ten steps: %g %g %g", a, m, e)
	}
}

func TestLandingTransferVelocity(t *testing.T) {
	// At constant acceleration over the first two seconds and the last
	// four, a final velocity of zero calls for 8 m/s at the switch.
	pos := physics.Vec3{X: 18, Y: 24}
	v := pos.Unit().Scale(-6)
	target := physics.Vec3{}
	got := transferVelocity(pos, v, target, 2, 2, 2)
	if got.Sub(pos.Unit().Scale(-8)).Norm() > 1e-9 {
		t.Fatalf("wrong switch velocity %v", got)
	}
	if bounded := transferVelocity(pos, v, target, 2, .5, 2); math.Abs(bounded.Sub(v).Norm()-1) > 1e-9 {
		t.Fatalf("exceeded shared impulse budget: %v", bounded)
	}
	if transferVelocity(pos, v, target, 0, 2, 2) != v {
		t.Fatal("zero leg changed velocity")
	}
}

func TestLandingStartupReplanKeepsPumpAge(t *testing.T) {
	b := newTestBooster(t, physics.Vec3{X: physics.EarthRadius + 1500}, physics.Vec3{}, 350)
	b.phase, b.landingGroupIndex = BoosterLandingBurn, 0
	b.attitude.Inertia.Iyy = 3e8
	b.landingIgnitedAt = b.elapsed
	b.startup = b.newLandingStartup(0.05)
	f := b.newLandingFrame()
	st := gfold.State{Position: physics.Vec3{Z: 1400}, Velocity: physics.Vec3{Z: -280}}
	mass := b.dryMass() + b.sensedFuelMass
	start := b.startupTrajectory(f, st, mass, 13, f.gfoldGravity())
	if start == nil || start.Nodes != 20 || start.FuelUsed <= 0 {
		t.Fatal("expected a full ignition interval with propellant draw")
	}
	// Lose a chamber halfway through spin-up. A new plan must retain the
	// current mass and the developing thrust of the surviving engines.
	const k = 10
	b.elapsed += float64(k) * start.Step
	st = gfold.State{Position: start.Position[k], Velocity: start.Velocity[k]}
	next := b.startupTrajectory(f, st, start.Mass[k], 12, f.gfoldGravity())
	if next == nil || next.Nodes != start.Nodes-k || next.Mass[0] != start.Mass[k] {
		t.Fatal("restart over-counted time or fuel")
	}
	want := start.Accel[k+1].Norm() * 12 / 13
	if want <= 0 || math.Abs(next.Accel[1].Norm()-want) > 1e-8 {
		t.Fatalf("surviving engines restarted: got %g, want %g", next.Accel[1].Norm(), want)
	}
	b.elapsed += next.TimeOfFlight()
	if b.startupTrajectory(f, st, start.Mass[k], 12, f.gfoldGravity()) != nil {
		t.Fatal("a settled replan still has an ignition transient")
	}
}
