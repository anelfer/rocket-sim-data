package simulator

import (
	"math"
	"math/rand"
	"testing"

	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

func TestFinTorqueSamplesBitExact(t *testing.T) {
	rng := rand.New(rand.NewSource(21))
	fins := vehicle.GridFins(72.3, 4.5)
	bits := func(v physics.Vec3) [3]uint64 {
		return [3]uint64{math.Float64bits(v.X), math.Float64bits(v.Y), math.Float64bits(v.Z)}
	}
	for i := 0; i < 64; i++ {
		fin := &fins[i%len(fins)]
		air := physics.Vec3{X: -1000, Y: rng.NormFloat64() * 100, Z: rng.NormFloat64() * 100}
		q, mach, com := rng.Float64()*1e5, rng.Float64()*6, rng.Float64()*55
		var samples finTorqueSamples
		// Start at zero (also the default key), revisit angles and force
		// collisions by sweeping more samples than there are slots.
		angles := []float64{0, math.Copysign(0, -1), 0}
		for k := 0; k <= 128; k++ {
			angles = append(angles, fin.MinDeflection+(fin.MaxDeflection-fin.MinDeflection)*float64(k)/128)
		}
		for pass := 0; pass < 2; pass++ {
			for _, angle := range angles {
				want := bits(fin.Torque(angle, air, q, mach, com))
				for repeat := 0; repeat < 2; repeat++ {
					if got := bits(samples.at(fin, angle, air, q, mach, com)); got != want {
						t.Fatalf("fin %s, angle %x: got %x want %x", fin.Name, angle, got, want)
					}
				}
			}
		}
	}
}

func BenchmarkAllocateOptimalCoast(b *testing.B) {
	surf, air, q, mach, com := testGridFinSet()
	b.ReportAllocs()
	b.ResetTimer()
	for i := 0; i < b.N; i++ {
		k := float64((i%97)-48) / 48
		request := physics.Vec3{X: 1e6 * k, Y: 4e6, Z: -2e6 * k}
		surf.allocateOptimal(request, air, q, mach, com)
		copy(surf.Deflection, surf.Command)
	}
}
