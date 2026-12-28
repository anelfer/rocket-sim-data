package vehicle

// ManualSettings задаёт параметры обеих ступеней до старта. Множитель 1
// сохраняет номинал. ChamberNoise меняет возбуждение пульсаций давления
// в камере. Множители датчиков меняют ошибки измерений. При нулевом
// множителе датчика сохраняются его инерция и период опроса.
type ManualSettings struct {
	Combustion     float64 `json:"combustion"`
	FuelPump       float64 `json:"fuelPump"`
	OxPump         float64 `json:"oxPump"`
	RotorImbalance float64 `json:"rotorImbalance"`
	GasGenerator   float64 `json:"gasGenerator"`
	ChamberNoise   float64 `json:"chamberNoise"`
	EngineSensors  float64 `json:"engineSensors"`
	GNSS           float64 `json:"gnss"`
	Gyro           float64 `json:"gyro"`
	Attitude       float64 `json:"attitude"`
	Accelerometer  float64 `json:"accelerometer"`
	Tower          float64 `json:"tower"`
	Propellant     float64 `json:"propellant"`
	RandomFailures bool    `json:"randomFailures"`
}

// DefaultManualSettings задаёт номинальные параметры без случайных отказов.
func DefaultManualSettings() ManualSettings {
	return ManualSettings{
		Combustion: 1, FuelPump: 1, OxPump: 1, RotorImbalance: 1, GasGenerator: 1,
		ChamberNoise: 1, EngineSensors: 1, GNSS: 1, Gyro: 1, Attitude: 1,
		Accelerometer: 1, Tower: 1, Propellant: 1,
	}
}

// Effective подставляет номинальные настройки только для полностью пустой
// структуры. Для изменения отдельных полей начните с DefaultManualSettings.
func (m ManualSettings) Effective() ManualSettings {
	if m == (ManualSettings{}) {
		return DefaultManualSettings()
	}
	return m
}
