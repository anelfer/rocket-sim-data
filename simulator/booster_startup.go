package simulator

import (
	"math"
	"math/rand"

	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/propulsion"
	"rocketTelemetrySim/simulator/vehicle"
)

// Sample the first second at the flight step. The columns span the physical
// thrust range, including the measured lower limit and full thrust.
const startupIntervals = 12
const startupDuration = 1.0

type startupPoint struct{ thrust, flow float64 }

type landingStartup struct {
	dt, minimum float64
	rows        [][startupIntervals + 1]startupPoint
	impulse     [startupIntervals + 1]float64
}

func (b *Booster) newLandingStartup(dt float64) *landingStartup {
	if b == nil || b.flightBody == nil || b.propulsion == nil || !(dt > 0 && dt <= 1) {
		return nil
	}
	s := *b.propulsion
	if s.FuelTank == nil || s.OxTank == nil || len(s.Engines) == 0 || s.Engines[0] == nil {
		return nil
	}
	// The landing sequence settles both tanks before opening any valve.
	// Copy them first because settling also changes the pump inlet head.
	fuel, ox := *s.FuelTank, *s.OxTank
	fuel.Settled, ox.Settled = 1, 1
	s.FuelTank, s.OxTank = &fuel, &ox
	alt := b.state.Altitude()
	atm := physics.Atmosphere(alt)
	in := s.engineInput(0, PropulsionEnvironment{
		AmbientPressure: atm.Pressure, AxialAcceleration: b.prevAxialAccel,
		Gravity: physics.GravityMagnitudeAtAltitude(alt),
	})
	stage := b.Config.FirstStage
	thrust := vehicle.ThrustAtAltitude(stage, atm.Pressure)
	isp := stage.VacuumISP - (stage.VacuumISP-stage.SeaLevelISP)*physics.Clamp(atm.Pressure/physics.Atmosphere(0).Pressure, 0, 1)
	cfg := s.Engines[0].Config
	minimum := b.minimumPhysicalThrustFraction()
	if !in.FuelAvailable || !in.OxAvailable || !(minimum > 0 && minimum < 1 &&
		thrust > 0 && isp > 0 && cfg.NominalMassFlow() > 0) {
		return nil
	}
	flow := thrust / (isp * physics.G0)
	p := &landingStartup{dt: dt, minimum: minimum}
	p.rows = make([][startupIntervals + 1]startupPoint, 1+int(math.Ceil(startupDuration/dt)))
	rng := rand.New(rand.NewSource(1))
	for j := range p.impulse {
		fraction := minimum + (1-minimum)*float64(j)/startupIntervals
		in.Throttle = b.throttleForPhysicalThrust(fraction)
		e := propulsion.NewEngine(cfg, rng, nil, atm.Temperature)
		e.Sensors = nil
		e.Chamber.NoiseScale = 0
		e.Start()
		for i := 1; i < len(p.rows); i++ {
			e.Update(dt, in)
			point := startupPoint{e.Thrust / thrust, e.TotalFlow() / flow}
			if !(point.thrust >= 0 && point.flow >= 0) || math.IsInf(point.thrust+point.flow, 0) {
				return nil
			}
			p.rows[i][j] = point
			// RK4 holds the output from Engine.Update for this whole tick.
			p.impulse[j] += point.thrust * math.Min(dt, startupDuration-float64(i-1)*dt)
		}
	}
	if p.impulse[startupIntervals] <= 0 {
		return nil
	}
	return p
}

func (p *landingStartup) column(fraction float64) (int, float64) {
	x := (fraction - p.minimum) / (1 - p.minimum) * startupIntervals
	j := min(int(x), startupIntervals-1)
	return j, x - float64(j)
}

// sample returns fractions of nominal thrust and mass flow at the end of
// a tick. The zero row is the unlit engine at the command epoch.
func (p *landingStartup) sample(t, fraction float64) (thrust, flow float64) {
	if !(t > 0 && fraction > 0) {
		return 0, 0
	}
	fraction = physics.Clamp(fraction, p.minimum, 1)
	// If dt does not divide one second, the last output still applies
	// throughout the part of its tick inside the startup interval.
	if t > float64(len(p.rows)-1)*p.dt {
		return fraction, fraction
	}
	j, u := p.column(fraction)
	k := t / p.dt
	i := min(int(k), len(p.rows)-2)
	v := k - float64(i)
	a, b := p.rows[i][j], p.rows[i][j+1]
	c, d := p.rows[i+1][j], p.rows[i+1][j+1]
	return (1-v)*((1-u)*a.thrust+u*b.thrust) + v*((1-u)*c.thrust+u*d.thrust),
		(1-v)*((1-u)*a.flow+u*b.flow) + v*((1-u)*c.flow+u*d.flow)
}

// delay is the missing impulse divided by the requested steady thrust.
func (p *landingStartup) delay(fraction float64) float64 {
	if !(fraction > 0) {
		return 0
	}
	fraction = physics.Clamp(fraction, p.minimum, 1)
	j, u := p.column(fraction)
	return math.Max(0, startupDuration-((1-u)*p.impulse[j]+u*p.impulse[j+1])/fraction)
}
