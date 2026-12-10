package simulator

import (
	"log"
	"math"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

// observeLowThrottleThrust identifies the actual steady thrust at the engine's
// certified minimum valve setting. The commanded throttle is a valve input;
// chamber pressure and turbopump speed make its thrust response nonlinear.
// A short dwell excludes group shutdown and spool-up transients. Boostback
// provides these observations before G-FOLD plans the landing burn.
func (b *Booster) observeLowThrottleThrust(nav orbit.NavState, dt float64) {
	if dt <= 0 || b.propulsion == nil {
		return
	}
	running := 0
	throttle := 0.0
	for _, engine := range b.propulsion.Engines {
		if engine.Running {
			running++
			throttle += engine.AppliedThrottle
		}
	}
	if running == 0 || math.Abs(throttle/float64(running)-b.minThrottle()) > 0.005 {
		b.lowThrottleEngineCount = 0
		b.lowThrottleDwell = 0
		return
	}
	if running != b.lowThrottleEngineCount {
		b.lowThrottleEngineCount = running
		b.lowThrottleDwell = 0
	}
	b.lowThrottleDwell += dt
	if b.lowThrottleDwell < 0.75 {
		return
	}

	perEngine := vehicle.ThrustAtAltitude(b.Config.FirstStage, physics.Atmosphere(nav.Altitude).Pressure)
	if perEngine <= 0 {
		return
	}
	observed := b.propulsion.TotalThrust / (perEngine * float64(running))
	if math.IsNaN(observed) || math.IsInf(observed, 0) ||
		observed < 0.5*b.minThrottle() || observed >= 1 {
		return
	}
	if b.lowThrottleThrustFraction == 0 {
		b.lowThrottleThrustFraction = observed
		log.Printf("🧪 Бустер: на минимальной команде газа %.0f%% измерена тяга %.1f%% номинала (группа %d, T+%.1f с)",
			100*b.minThrottle(), 100*observed, running, b.elapsed)
		return
	}
	// Real chamber and pump states fluctuate. A one-second low-pass retains
	// the current plant response without letting one integration tick move the
	// optimiser's thrust bound abruptly.
	gain := dt / (1 + dt)
	b.lowThrottleThrustFraction += gain * (observed - b.lowThrottleThrustFraction)
}

func (b *Booster) minimumPhysicalThrustFraction() float64 {
	if b.lowThrottleThrustFraction > 0 {
		return b.lowThrottleThrustFraction
	}
	return b.minThrottle()
}

// The planner asks for a fraction of full THRUST; propulsion accepts a valve
// command. Invert the observed low-end response, anchored at nominal thrust.
// The engine's own floor remains authoritative below the reachable minimum.
func (b *Booster) throttleForPhysicalThrust(fraction float64) float64 {
	minimumCommand := b.minThrottle()
	minimumThrust := b.minimumPhysicalThrustFraction()
	if fraction <= minimumThrust {
		return minimumCommand
	}
	if fraction >= 1 || minimumThrust >= 1 {
		return 1
	}
	return physics.Clamp(minimumCommand+
		(fraction-minimumThrust)*(1-minimumCommand)/(1-minimumThrust), minimumCommand, 1)
}
