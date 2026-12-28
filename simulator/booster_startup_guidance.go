package simulator

import (
	"math"

	"rocketTelemetrySim/simulator/orbit/gfold"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

// The physical integrator holds each chamber output from the end of
// the engine tick for that entire tick. A prediction step can span
// multiple such outputs, or start midway through an engine tick.
func (p *landingStartup) mean(start, duration, fraction float64) (thrust, flow, end float64) {
	stop := start + duration
	for i := int(math.Floor(start/p.dt)) + 1; start < stop; i++ {
		t := float64(i) * p.dt
		next := math.Min(t, stop)
		if next <= start {
			continue
		}
		f, m := p.sample(t, fraction)
		thrust += f * (next - start) / duration
		flow += m * (next - start) / duration
		end = f
		start = next
	}
	return
}

// Cross the end of startup only once. The rest of a prediction step
// follows the existing throttle response from the last chamber output.
func (p *landingStartup) advance(age, dt, full, applied, want float64) (accel, flowAccel, end float64) {
	rise := physics.Clamp(startupDuration-age, 0, dt)
	if rise < 1e-9 {
		rise = 0
	}
	if dt-rise < 1e-9 {
		rise = dt
	}
	if rise > 0 {
		f, m, last := p.mean(age, rise, 1)
		accel, flowAccel, applied = full*f*rise/dt, full*m*rise/dt, full*last
	}
	mean, end := landingResponseStep(applied, want, dt-rise)
	remainder := mean * ((dt - rise) / dt)
	return accel + remainder, flowAccel + remainder, end
}

func (b *Booster) landingSpoolDelay() float64 {
	if b.startup == nil {
		return boosterIgnitionLeadTime / 2
	}
	return b.startup.delay(1)
}

// Integrate the fixed full-valve start before optimising the remaining
// trajectory. The pumps cannot follow arbitrary node thrusts during this
// interval. The thrust direction initially follows the measured body and
// angular rate, even when the next commanded direction is quite different.
func (b *Booster) startupTrajectory(f landingFrame, st gfold.State, mass float64, engines int, gravity physics.Vec3) *gfold.Trajectory {
	p := b.startup
	if p == nil || !b.landingPoweredPhase() || b.landingIgnitedAt <= 0 || b.landingGroupIndex != 0 || engines <= 0 || mass <= b.dryMass() {
		return nil
	}
	r, ok := b.landingResponse(f)
	if !ok {
		return nil
	}
	age := b.elapsed - b.landingIgnitedAt
	if age < 0 || age >= startupDuration {
		return nil
	}
	elapsedTicks := int(math.Round(age / p.dt))
	n := len(p.rows) - 1 - elapsedTicks
	if n < 1 {
		return nil
	}
	tr := &gfold.Trajectory{
		Step: p.dt, Nodes: n,
		Position: make([]physics.Vec3, n+1), Velocity: make([]physics.Vec3, n+1),
		Accel: make([]physics.Vec3, n+1), Mass: make([]float64, n+1),
	}
	tr.Position[0], tr.Velocity[0], tr.Mass[0] = st.Position, st.Velocity, mass
	stage := b.Config.FirstStage
	for k := 0; k < n; k++ {
		t := float64(k) * p.dt
		at := b.elapsed + t
		alt := nodeAltitude(st.Position, b.gfoldAimPoint().Altitude)
		atm := physics.Atmosphere(alt)
		pos := physics.ECEFToECI(f.origin, at).Add(f.toECI(st.Position, at))
		air := st.Velocity.Sub(f.projectVelocity(b.returnWind(pos, alt, at), at))
		q := physics.DynamicPressure(atm.Density*b.returnDensityFactor(), air.Norm())
		mach := air.Norm() / atm.SoundSpeed
		axis := r.axis.Add(r.rate.Scale(t)).Unit()
		aero := physics.BodyAeroForce(q, mach, b.aeroFrontalArea(mach), b.aeroSideArea(), air, axis)
		full := float64(engines) * vehicle.ThrustAtAltitude(stage, atm.Pressure)
		isp := stage.VacuumISP - (stage.VacuumISP-stage.SeaLevelISP)*physics.Clamp(atm.Pressure/physics.Atmosphere(0).Pressure, 0, 1)
		thrust, flow := p.sample(float64(elapsedTicks+k+1)*p.dt, 1)
		tr.Accel[k+1] = axis.Add(r.nozzle).Unit().Scale(full * thrust / mass)
		a := gravity.Add(aero.Scale(1 / mass)).Add(tr.Accel[k+1]).Sub(f.rotationVector().Cross(st.Velocity).Scale(2))
		st.Position = st.Position.Add(st.Velocity.Scale(p.dt)).Add(a.Scale(.5 * p.dt * p.dt))
		st.Velocity = st.Velocity.Add(a.Scale(p.dt))
		mass -= full * flow * p.dt / (isp * physics.G0)
		if mass <= b.dryMass() {
			return nil
		}
		tr.Position[k+1], tr.Velocity[k+1], tr.Mass[k+1] = st.Position, st.Velocity, mass
	}
	tr.FuelUsed = tr.Mass[0] - mass
	return tr
}
