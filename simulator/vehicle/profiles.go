package vehicle

import (
	"sort"

	"rocketTelemetrySim/simulator/propulsion"
)

// -----------------------------------------------------------------------------
// Профили носителей.
//
// Раньше конфигурация была одна и вызывалась из полудюжины мест напрямую.
// Реестр позволяет держать несколько носителей рядом и переключаться между
// ними, не трогая ни модель, ни интерфейс: профиль описывает только исходные
// данные, а вся физика остаётся общей.
//
// Профиль обязан быть цельным: массы, тяга, геометрия и параметры двигателя
// должны соответствовать друг другу. Смешивать, скажем, керосиновый двигатель
// с метановыми баками бессмысленно — модель посчитает, но результат не будет
// значить ничего.
// -----------------------------------------------------------------------------

// EngineGroup — группа однотипных двигателей в составе ступени.
//
// Описание состава двигательной установки принадлежит носителю, а не сборщику:
// у сверхтяжёлой ракеты на второй ступени стоят камеры двух разных типов,
// и знать об этом должен профиль.
type EngineGroup struct {
	// Suffix — обозначение группы в идентификаторе, например "V"
	// для вакуумных камер. Пустое значение означает основную группу.
	Suffix string

	Count  int
	Config propulsion.EngineConfig
}

// Profile — описание носителя для выбора оператором.
type Profile struct {
	// ID — устойчивый идентификатор, по которому профиль выбирается.
	ID string `json:"id"`

	// Title — название для интерфейса.
	Title string `json:"title"`

	// Summary — короткая справка: чем этот носитель отличается.
	Summary string `json:"summary"`

	// Каталожные данные, показываемые до запуска.
	FirstStageEngines  int     `json:"firstStageEngines"`
	SecondStageEngines int     `json:"secondStageEngines"`
	Propellants        string  `json:"propellants"`
	Cycle              string  `json:"cycle"`
	LiftoffMass        float64 `json:"liftoffMass"`   // т
	LiftoffThrust      float64 `json:"liftoffThrust"` // МН
	Payload            float64 `json:"payload"`       // т

	// Notes — оговорки о том, что в профиле упрощено.
	Notes []string `json:"notes,omitempty"`

	// build возвращает конфигурацию носителя.
	build func() Config
}

// Config возвращает конфигурацию носителя этого профиля.
func (p Profile) Config() Config { return p.build() }

// Каталог показывает номинальные параметры до ручной настройки пуска.
func nominalProfile(p Profile) Profile {
	cfg := p.Config()
	p.FirstStageEngines = int(cfg.FirstStage.EngineCount)
	p.SecondStageEngines = int(cfg.SecondStage.EngineCount)
	p.LiftoffMass = cfg.LiftoffMass() / 1000
	p.LiftoffThrust = cfg.FirstStage.SeaLevelThust * cfg.FirstStage.EngineCount / 1e6
	p.Payload = cfg.PayloadMass / 1000
	return p
}

// profiles — реестр доступных носителей.
var profiles = map[string]Profile{
	"falcon9": nominalProfile(Profile{
		ID:    "falcon9",
		Title: "Falcon 9 Block 5",
		Summary: "Двухступенчатый носитель среднего класса на керосине " +
			"и жидком кислороде. Двигатели открытой схемы с газогенератором.",
		Propellants: "РГ-1 / жидкий кислород",
		Cycle:       "открытая, с газогенератором",
		Notes: []string{
			"Программа тангажа первой ступени задана таблицей и подобрана " +
				"под орбиту 400 км: на других высотах выведение будет хуже.",
			"Возврат и посадка первой ступени не моделируются — после " +
				"разделения она летит баллистически и разрушается.",
		},
		build: Falcon9Config,
	}),

	"starship": nominalProfile(Profile{
		ID:    "starship",
		Title: "Starship / Super Heavy (V3)",
		Summary: "Сверхтяжёлый носитель на метане и жидком кислороде. " +
			"После разделения Super Heavy возвращается к башне, а Starship продолжает полёт по выбранному заданию.",
		Propellants: "жидкий метан / жидкий кислород",
		Cycle:       "замкнутая, полнопоточная",
		Notes: []string{
			"Для захвата бустера обе цапфы должны опереться на разные балки. При опасном сближении бортовой компьютер отменяет заход.",
			"У корабля три двигателя с атмосферными соплами и три с вакуумными. На посадке работают атмосферные.",
			"Модель двигателя использует один турбонасосный агрегат. Заправка на орбите не моделируется.",
		},
		build: StarshipConfig,
	}),
}

// Profiles возвращает список профилей в устойчивом порядке.
func Profiles() []Profile {
	out := make([]Profile, 0, len(profiles))
	for _, p := range profiles {
		out = append(out, p)
	}
	sort.Slice(out, func(i, j int) bool { return out[i].LiftoffMass < out[j].LiftoffMass })
	return out
}

// ProfileByID возвращает профиль по идентификатору.
func ProfileByID(id string) (Profile, bool) {
	p, ok := profiles[id]
	return p, ok
}

// DefaultProfile возвращает профиль, используемый по умолчанию.
func DefaultProfile() Profile { return profiles["falcon9"] }

// -----------------------------------------------------------------------------
// Состав двигательных установок ступеней
// -----------------------------------------------------------------------------

// Профиль носителя определяет не только массы и тягу, но и то, какие двигатели
// стоят на ступенях. Раньше это было зашито в двух местах прямыми вызовами
// конфигураций Merlin, и добавить носитель на другом топливе было нельзя.
//
// Различить профили по названию — приём грубый, но честный: конфигурация
// носителя описывает изделие целиком, и подмешивать в неё ссылки на пакет
// двигателей значило бы связать описание с реализацией.

// IsMethalox сообщает, что носитель работает на метане.
func IsMethalox(cfg Config) bool {
	return cfg.FirstStage.MixtureRatio > 3.0
}

// FirstStageEngineConfig возвращает конфигурацию двигателя первой ступени.
func FirstStageEngineConfig(cfg Config) propulsion.EngineConfig {
	if IsMethalox(cfg) {
		return propulsion.RaptorConfig()
	}
	return propulsion.Merlin1DConfig()
}

// SecondStagePrimaryConfig возвращает конфигурацию основной группы двигателей
// второй ступени.
//
// У носителя на метане вторая ступень несёт двигатели двух типов: атмосферные,
// которыми выполняется посадка, и вакуумные — ради удельного импульса. Основной
// считается атмосферная группа.
func SecondStagePrimaryConfig(cfg Config) propulsion.EngineConfig {
	if IsMethalox(cfg) {
		return propulsion.RaptorConfig()
	}
	return propulsion.MerlinVacuumConfig()
}

// SecondStagePrimaryCount возвращает число двигателей основной группы.
func SecondStagePrimaryCount(cfg Config) int {
	if IsMethalox(cfg) {
		return 3
	}
	return int(cfg.SecondStage.EngineCount)
}

// SecondStageGroups возвращает дополнительные группы двигателей второй ступени.
func SecondStageGroups(cfg Config) []EngineGroup {
	if !IsMethalox(cfg) {
		return nil
	}
	return []EngineGroup{{
		Suffix: "V",
		Count:  int(cfg.SecondStage.EngineCount) - 3,
		Config: propulsion.RaptorVacuumConfig(),
	}}
}
