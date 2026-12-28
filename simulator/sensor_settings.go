package simulator

import (
	"math"

	"rocketTelemetrySim/simulator/orbit/sensing"
	"rocketTelemetrySim/simulator/propulsion"
)

// propellantLagEstimator оценивает, на сколько показание инерционного
// уровнемера завышает остаток при расходе топлива. Использует тот же
// суммарный расход двигателей, что и расчёт резерва MECO. Утечка мимо
// двигателей будет видна только по новым показаниям уровнемера.
type propellantLagEstimator struct {
	lagMass, previousStep float64
}

func (e *propellantLagEstimator) estimate(previous, reading float64, fresh bool, flow, dt, tau float64) float64 {
	// Двигатели уже отработали предыдущий такт, датчик фильтрует результат
	// на текущем. На границах фаз шаги могут различаться.
	consumed := math.Max(0, flow) * e.previousStep
	e.previousStep = dt
	// Из уравнения фильтра y = m + (y_prev - m)·exp(-dt/τ) следует
	// y - m = (y_prev - m_prev + расход за шаг)·exp(-dt/τ).
	// При переключении групп накопленное отставание исчезает постепенно.
	if tau > 0 {
		e.lagMass = (e.lagMass + consumed) * math.Exp(-dt/tau)
	} else {
		e.lagMass = 0
	}
	if fresh {
		return math.Max(0, reading-e.lagMass)
	}
	// На удержании отсчёта или пропуске связи продолжаем списывать расход.
	return math.Max(0, previous-consumed)
}

// Датчик остатка создаётся заново при переключении с баков бустера на
// баки корабля. Масштаб ошибок сохраняется, полная шкала соответствует баку.
func newPropellantSensor(mass, scale float64) *propulsion.Sensor {
	cfg := propulsion.DefaultPropellantSensor(mass).WithErrorScale(scale)
	return propulsion.NewSensorAt(cfg, mass)
}

// Навигация связки после разделения продолжает работать на корабле.
// Бустер получает отдельный комплект приборов в initSensors.
func (s *Simulation) configureNavigationSensors() {
	m := s.Config.Manual.Effective()
	s.fuelSensor = newPropellantSensor(s.state.FuelMass, m.Propellant)
	s.sensedFuelMass = s.state.FuelMass
	s.positionSensor = sensing.NewVectorSensorAt(sensing.DefaultPositionSensor().WithErrorScale(m.GNSS), s.state.Position)
	s.velocitySensor = sensing.NewVectorSensorAt(sensing.DefaultVelocitySensor().WithErrorScale(m.GNSS), s.state.Velocity)
	s.lastValidSensedPosition = s.state.Position
	s.lastValidSensedVelocity = s.state.Velocity
	s.attitudeSensor = sensing.NewAttitudeSensor(sensing.DefaultAttitudeSensor().WithErrorScale(m.Attitude))
	s.lastValidSensedOrientation = s.attitude.Orientation
	s.rateSensor = sensing.NewVectorSensorWithBias(sensing.DefaultRateGyroSensor().WithErrorScale(m.Gyro),
		s.attitude.Omega, sensing.GyroTurnOnBiasSigma*m.Gyro, s.sensorRng)
	s.lastValidSensedOmega = s.attitude.Omega
}
