package propulsion

import (
	"math"
	"math/rand"

	"rocketTelemetrySim/control"
)

// -----------------------------------------------------------------------------
// Модель датчика.
//
// Шум, дрейф и запаздывание меняют показания. Физические связи между
// агрегатами рассчитываются по истинным величинам. Ошибки измерения
// могут влиять на полёт через обратную связь. Например, регулятор
// двигателя использует показания датчика оборотов вала.
// -----------------------------------------------------------------------------

// SensorConfig — характеристики измерительного канала.
type SensorConfig struct {
	// NoiseFraction — относительное среднеквадратичное отклонение шума.
	NoiseFraction float64

	// NoiseFloor — абсолютный уровень шума в единицах величины.
	// Нужен там, где измеряемое значение проходит через ноль.
	NoiseFloor float64

	// DriftRate — скорость дрейфа нуля, доля полной шкалы в секунду.
	DriftRate float64

	// FullScale — полная шкала датчика, для пересчёта дрейфа.
	FullScale float64

	// TimeConstant — постоянная времени измерительного тракта, с.
	// Задаёт запаздывание показаний относительно истинного значения.
	TimeConstant float64

	// UpdateInterval — период обновления показаний, с. Между обновлениями
	// датчик отдаёт последнее измеренное значение.
	UpdateInterval float64

	// OutlierRate — частота одиночных выбросов, 1/с.
	OutlierRate float64

	// OutlierScale — во сколько раз выброс превышает обычный шум.
	OutlierScale float64

	// DropoutRate — частота кратковременных пропаданий связи, 1/с.
	DropoutRate float64

	// DropoutDuration — длительность пропадания, с.
	DropoutDuration float64
}

// WithErrorScale меняет амплитуду ошибок, сохраняя инерцию и период опроса.
// Амплитуда выброса уже пропорциональна шуму. При нулевом множителе
// отключаются также случайные выбросы и пропуски отсчётов.
func (c SensorConfig) WithErrorScale(scale float64) SensorConfig {
	c.NoiseFraction *= scale
	c.NoiseFloor *= scale
	c.DriftRate *= scale
	if scale == 0 {
		c.OutlierRate = 0
		c.DropoutRate = 0
	}
	return c
}

// DefaultPressureSensor возвращает характеристики датчика давления.
func DefaultPressureSensor(fullScale float64) SensorConfig {
	return SensorConfig{
		NoiseFraction:   0.004,
		DriftRate:       2e-6,
		FullScale:       fullScale,
		TimeConstant:    0.02,
		UpdateInterval:  0.05,
		OutlierRate:     0.004,
		OutlierScale:    12,
		DropoutRate:     0.001,
		DropoutDuration: 0.4,
	}
}

// DefaultTemperatureSensor возвращает характеристики термопары.
//
// Термопара инерционна: спай прогревается заметно медленнее газа, поэтому
// постоянная времени в 40 раз больше, чем у датчика давления.
func DefaultTemperatureSensor(fullScale float64) SensorConfig {
	return SensorConfig{
		NoiseFraction:   0.002,
		NoiseFloor:      0.6,
		DriftRate:       5e-6,
		FullScale:       fullScale,
		TimeConstant:    0.8,
		UpdateInterval:  0.1,
		OutlierRate:     0.002,
		OutlierScale:    8,
		DropoutRate:     0.0008,
		DropoutDuration: 0.5,
	}
}

// DefaultFlowSensor возвращает характеристики расходомера.
func DefaultFlowSensor(fullScale float64) SensorConfig {
	return SensorConfig{
		NoiseFraction:   0.008,
		DriftRate:       3e-6,
		FullScale:       fullScale,
		TimeConstant:    0.06,
		UpdateInterval:  0.05,
		OutlierRate:     0.003,
		OutlierScale:    10,
		DropoutRate:     0.001,
		DropoutDuration: 0.3,
	}
}

// DefaultSpeedSensor возвращает характеристики датчика оборотов.
func DefaultSpeedSensor(fullScale float64) SensorConfig {
	return SensorConfig{
		NoiseFraction:   0.0015,
		DriftRate:       0,
		FullScale:       fullScale,
		TimeConstant:    0.03,
		UpdateInterval:  0.02,
		OutlierRate:     0.001,
		OutlierScale:    6,
		DropoutRate:     0.0005,
		DropoutDuration: 0.2,
	}
}

// DefaultPropellantSensor моделирует косвенную оценку суммарной массы
// горючего и окислителя, кг. При расходовании топлива инерция канала
// и удержание отсчёта между опросами завышают показание. Это запаздывание
// сохраняется и при нулевом множителе случайных ошибок.
func DefaultPropellantSensor(fullScale float64) SensorConfig {
	return SensorConfig{
		NoiseFraction:   0.003,
		DriftRate:       1.5e-5,
		FullScale:       fullScale,
		TimeConstant:    1.5,
		UpdateInterval:  0.5,
		OutlierRate:     0.0005,
		OutlierScale:    5,
		DropoutRate:     0.0003,
		DropoutDuration: 1.0,
	}
}

// Sensor — состояние измерительного канала.
type Sensor struct {
	Config SensorConfig

	filtered   float64 // значение после инерционного звена
	held       float64 // последнее выданное значение
	drift      float64 // накопленный дрейф нуля
	sinceRead  float64 // время с последнего обновления
	dropoutFor float64 // остаток времени пропадания связи
	valid      bool
	fresh      bool // на последнем шаге выдан новый отсчёт
}

// Fresh отличает новое измерение от удержания прошлого между опросами.
func (s *Sensor) Fresh() bool { return s.fresh }

// NewSensor создаёт датчик.
//
// Внутреннее состояние стартует с нуля — это верно для величин, чьё истинное
// значение тоже нулевое до старта (давление в камере, обороты вала до
// запуска двигателя): переходный процесс от нуля к истинному значению в
// этом случае неотличим от реальности. Если истинное значение при старте
// симуляции заведомо не близко к нулю (например, почти полный бак), нужен
// NewSensorAt — иначе первые секунды датчик показывал бы паразитный
// переходный процесс, а не реальный отсчёт.
func NewSensor(cfg SensorConfig) *Sensor {
	return &Sensor{Config: cfg}
}

// NewSensorAt создаёт датчик, уже показывающий заданное значение.
func NewSensorAt(cfg SensorConfig, initial float64) *Sensor {
	return &Sensor{Config: cfg, filtered: initial, held: initial, valid: true}
}

// NewSensorWithBias создаёт датчик с ненулевым НАЧАЛЬНЫМ смещением нуля,
// разыгранным из biasSigma при постройке — отдельно от DriftRate.
//
// Разница принципиальна и её легко перепутать. DriftRate — это bias
// INSTABILITY: то, на сколько показание УЙДЁТ за время полёта, случайное
// блуждание, которое начинается от нуля и растёт. biasSigma здесь — это
// TURN-ON BIAS: то, с каким смещением прибор включился и которое борт ещё
// не откалибровал (для гироскопа — «мгновенный», а не почасовой bias
// stability). У реальной IMU оба источника присутствуют одновременно и
// имеют разный физический смысл: калибровка на старте убирает часть
// turn-on bias, но не убирает bias instability, накапливающийся дальше в
// полёте. initial — истинное значение при постройке, тем же приёмом, что
// NewSensorAt, чтобы датчик не показывал паразитный переходный процесс
// первые секунды.
func NewSensorWithBias(cfg SensorConfig, initial, biasSigma float64, rng *rand.Rand) *Sensor {
	s := NewSensorAt(cfg, initial)
	if biasSigma > 0 {
		s.drift = rng.NormFloat64() * biasSigma
	}
	return s
}

// Update принимает истинное значение и возвращает показание датчика.
//
// Второй результат сообщает, есть ли достоверное показание: во время
// кратковременного пропадания связи точка телеметрии отсутствует.
func (s *Sensor) Update(trueValue, dt float64, rng *rand.Rand) (float64, bool) {
	return s.UpdateWith(trueValue, dt, rng, control.SensorOverrides{})
}

// UpdateWith пропускает величину через датчик с учётом ручных воздействий
// на измерительный тракт.
//
// Замороженный канал выдаёт последнее доступное показание оператору
// и регулятору. При этом Fresh возвращает false. Отключённый канал
// сообщает об отсутствии данных.
func (s *Sensor) UpdateWith(trueValue, dt float64, rng *rand.Rand,
	ov control.SensorOverrides) (float64, bool) {

	s.fresh = false
	if ov.Dead {
		return 0, false
	}
	if ov.Frozen {
		if !s.valid {
			return 0, false
		}
		return s.held, true
	}

	cfg := s.Config
	cfg.NoiseFraction *= ov.NoiseFactor.Or(1)
	cfg.NoiseFloor *= ov.NoiseFactor.Or(1)
	cfg.DriftRate *= ov.DriftFactor.Or(1)

	// Инерционное звено первого порядка: показание догоняет истинное значение
	// с постоянной времени датчика.
	if cfg.TimeConstant > 0 {
		decay := math.Exp(-dt / cfg.TimeConstant)
		s.filtered = trueValue + (s.filtered-trueValue)*decay
	} else {
		s.filtered = trueValue
	}

	// Медленный дрейф нуля.
	if cfg.DriftRate != 0 && cfg.FullScale != 0 {
		s.drift += rng.NormFloat64() * cfg.DriftRate * cfg.FullScale * dt
		limit := 0.02 * math.Abs(cfg.FullScale)
		s.drift = math.Max(-limit, math.Min(limit, s.drift))
	}

	// Пропадание связи.
	if s.dropoutFor > 0 {
		s.dropoutFor -= dt
		return 0, false
	}
	if cfg.DropoutRate > 0 && rng.Float64() < cfg.DropoutRate*dt {
		s.dropoutFor = cfg.DropoutDuration
		return 0, false
	}

	// Дробную часть периода переносим на следующий шаг. Допуск в долях
	// периода не даёт сумме десяти шагов по 0,05 с пропустить опрос на 0,5 с.
	if s.valid && cfg.UpdateInterval > 0 {
		s.sinceRead += dt
		periods := math.Floor(s.sinceRead/cfg.UpdateInterval + 1e-12)
		if periods == 0 {
			return s.held, true
		}
		s.sinceRead = math.Max(0, s.sinceRead-periods*cfg.UpdateInterval)
	} else {
		s.sinceRead = 0
	}

	value := s.filtered + s.drift

	// Шум измерения.
	sigma := math.Abs(value)*cfg.NoiseFraction + cfg.NoiseFloor
	if sigma > 0 {
		value += rng.NormFloat64() * sigma
	}

	// Редкий одиночный выброс.
	if cfg.OutlierRate > 0 && rng.Float64() < cfg.OutlierRate*math.Max(dt, cfg.UpdateInterval) {
		value += rng.NormFloat64() * sigma * cfg.OutlierScale
	}

	s.held = value
	s.valid = true
	s.fresh = true
	return value, true
}

// Reset очищает показания, накопленный дрейф и начальное смещение.
// Конфигурация канала сохраняется.
func (s *Sensor) Reset() {
	s.filtered = 0
	s.held = 0
	s.drift = 0
	s.sinceRead = 0
	s.dropoutFor = 0
	s.valid = false
	s.fresh = false
}

// -----------------------------------------------------------------------------
// Набор датчиков двигателя
// -----------------------------------------------------------------------------

// SensorSuite — измерительные каналы двигательной установки.
type SensorSuite struct {
	ChamberPressure  *Sensor
	FuelPumpOutlet   *Sensor
	OxPumpOutlet     *Sensor
	FuelPumpInlet    *Sensor
	OxPumpInlet      *Sensor
	FuelFlow         *Sensor
	OxFlow           *Sensor
	ShaftSpeed       *Sensor
	TurbineTemp      *Sensor
	BearingTemp      *Sensor
	WallTemp         *Sensor
	CoolantOutlet    *Sensor
	TankFuelPressure *Sensor
	TankOxPressure   *Sensor
	Vibration        *Sensor
}

// NewSensorSuite создаёт набор датчиков с типовыми характеристиками.
func NewSensorSuite(nominalChamberPressure float64) *SensorSuite {
	pumpScale := nominalChamberPressure * 1.6
	return &SensorSuite{
		ChamberPressure:  NewSensor(DefaultPressureSensor(nominalChamberPressure)),
		FuelPumpOutlet:   NewSensor(DefaultPressureSensor(pumpScale)),
		OxPumpOutlet:     NewSensor(DefaultPressureSensor(pumpScale)),
		FuelPumpInlet:    NewSensor(DefaultPressureSensor(600000)),
		OxPumpInlet:      NewSensor(DefaultPressureSensor(600000)),
		FuelFlow:         NewSensor(DefaultFlowSensor(120)),
		OxFlow:           NewSensor(DefaultFlowSensor(280)),
		ShaftSpeed:       NewSensor(DefaultSpeedSensor(4000)),
		TurbineTemp:      NewSensor(DefaultTemperatureSensor(1200)),
		BearingTemp:      NewSensor(DefaultTemperatureSensor(600)),
		WallTemp:         NewSensor(DefaultTemperatureSensor(1200)),
		CoolantOutlet:    NewSensor(DefaultTemperatureSensor(700)),
		TankFuelPressure: NewSensor(DefaultPressureSensor(400000)),
		TankOxPressure:   NewSensor(DefaultPressureSensor(400000)),
		Vibration:        NewSensor(DefaultFlowSensor(30)),
	}
}

func (s *SensorSuite) channels() []*Sensor {
	return []*Sensor{
		s.ChamberPressure, s.FuelPumpOutlet, s.OxPumpOutlet,
		s.FuelPumpInlet, s.OxPumpInlet, s.FuelFlow, s.OxFlow,
		s.ShaftSpeed, s.TurbineTemp, s.BearingTemp, s.WallTemp,
		s.CoolantOutlet, s.TankFuelPressure, s.TankOxPressure, s.Vibration,
	}
}

// ScaleErrors задаёт разброс измерений при сборке двигателя.
func (s *SensorSuite) ScaleErrors(scale float64) {
	for _, sensor := range s.channels() {
		sensor.Config = sensor.Config.WithErrorScale(scale)
	}
}

// Reset сбрасывает все каналы.
func (s *SensorSuite) Reset() {
	for _, sensor := range s.channels() {
		sensor.Reset()
	}
}

// Measurement — показание с признаком достоверности.
type Measurement struct {
	Value float64
	Valid bool
}

// Или возвращает измеренное значение, а при потере связи — запасное.
func (m Measurement) Or(fallback float64) float64 {
	if m.Valid {
		return m.Value
	}
	return fallback
}

// AsFloat возвращает значение либо NaN, если показания нет.
// NaN в Prometheus означает пропуск точки, и Grafana рисует разрыв.
func (m Measurement) AsFloat() float64 {
	if m.Valid {
		return m.Value
	}
	return math.NaN()
}
