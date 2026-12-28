package simulator

import (
	"log"
	"math"

	"rocketTelemetrySim/simulator/orbit"
	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

// The 33 physical engine slots fit in one mask. Equal counts can still
// have different thrust moments after an engine-out.
func (b *Booster) landingEngineMask() uint64 {
	var mask uint64
	for i, e := range b.propulsion.Engines {
		if e.Running {
			mask |= uint64(1) << i
		}
	}
	return mask
}

// landingSubset keeps the nominal group when possible. A downselect never
// relights a stopped engine. Preserve the surviving core, then minimize the
// equal-thrust overturning moment using the physical nozzle coordinates.
func (b *Booster) landingSubset(level int) []int {
	want := landingEngineSequence[level]
	current := b.landingGroupIndices[level-1]
	live := make([]int, 0, len(current))
	for _, i := range current {
		if i < len(b.propulsion.Engines) && b.engineLayout[i].Gimbal &&
			b.propulsion.Engines[i].Running && !b.propulsion.Engines[i].BurnedThrough() {
			live = append(live, i)
		}
	}
	if len(live) < want {
		return nil
	}
	nominal := b.landingGroupIndices[level]
	matched := 0
	for _, i := range nominal {
		for _, j := range live {
			if i == j {
				matched++
				break
			}
		}
	}
	if matched == want {
		return nominal
	}

	var best []int
	bestCore, bestMoment := -1, math.Inf(1)
	chosen := make([]int, want)
	var search func(int, int, int, float64, float64)
	search = func(start, depth, core int, x, y float64) {
		if depth == want {
			moment := x*x + y*y
			if core > bestCore || (core == bestCore && moment < bestMoment) {
				bestCore, bestMoment = core, moment
				best = append(best[:0], chosen...)
			}
			return
		}
		for j := start; j <= len(live)-(want-depth); j++ {
			i := live[j]
			e := b.engineLayout[i]
			n := core
			if e.Ring == 0 {
				n++
			}
			chosen[depth] = i
			search(j+1, depth+1, n, x+e.X, y+e.Y)
		}
	}
	search(0, 0, 0, 0, 0)
	return best
}

// Only an already lit pair of surviving core engines qualifies. Keep the
// mixed group if it still needs its ring engines to brake or steer.
func (b *Booster) tryCapturePair(nav orbit.NavState, demand physics.Vec3, torque float64) bool {
	if !b.captureApproachActive() || !b.towerGo() || b.capturePairSelected ||
		b.propulsion.Commissioned > boosterLandingMid {
		return false
	}
	var pair []int
	for _, i := range b.landingGroupIndices[len(landingEngineSequence)-1] {
		if b.engineLayout[i].Ring == 0 && b.propulsion.Engines[i].Running {
			pair = append(pair, i)
		}
	}
	if len(pair) != captureApproachEngineCount {
		return false
	}
	atm := physics.Atmosphere(nav.Altitude)
	per := vehicle.ThrustAtAltitude(b.Config.FirstStage, atm.Pressure)
	// Reserve 15% for tracking errors and throttle response.
	budget := 0.85 * per * float64(len(pair))
	mass := b.dryMass() + b.sensedFuelMass
	if mass <= 0 || demand.Norm() > budget || demand.Dot(nav.Frame.Up) <= 0 {
		return false
	}
	descent := -nav.RadialVelocity
	height := b.catchAltitude(nav.Altitude)
	net := budget*demand.Unit().Dot(nav.Frame.Up)/mass - physics.GravityMagnitudeAtAltitude(nav.Altitude)
	if descent <= 0 || net <= 0 || height <= descent*throttleFilterTime ||
		descent*descent-captureTouchdownSpeed*captureTouchdownSpeed > 2*net*(height-descent*throttleFilterTime) {
		return false
	}
	mach := machNumber(nav.AirRelativeVelocity.Norm(), atm.SoundSpeed)
	if b.availableCorrectiveTorqueFor(nav, mach, pair) <= torque {
		return false
	}
	b.setEngineGroupIndices(pair)
	b.propulsion.EnginesOut = 0
	b.capturePairSelected = true
	b.landingGroupDwell = 0
	b.filteredThrottle = b.throttleForPhysicalThrust(demand.Norm() / (per * float64(len(pair))))
	log.Printf("Посадка на резервной паре %d, %d на T+%.2f с", b.engineLayout[pair[0]].EngineNumber,
		b.engineLayout[pair[1]].EngineNumber, b.elapsed)
	return true
}
