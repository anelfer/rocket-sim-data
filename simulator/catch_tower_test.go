package simulator

import (
	"math"
	"testing"

	"rocketTelemetrySim/simulator/physics"
	"rocketTelemetrySim/simulator/vehicle"
)

// Центр зоны захвата обязан стоять РОВНО НАД центром стартового стола: это и
// есть весь смысл выноса рук — башня рядом, а ловит она над столом.
func TestCatchTargetSitsAbovePad(t *testing.T) {
	tower := newCatchTower(vehicle.StarshipConfig())

	padECI := physics.ECEFToECI(physics.GeodeticToECEF(tower.Pad), 0)
	along, across, up := tower.decompose(padECI, 0)

	tAlong, tAcross, _ := tower.Target()
	if math.Abs(along-tAlong) > 0.01 || math.Abs(across-tAcross) > 0.01 {
		t.Errorf("центр стола не под зоной захвата: вдоль %.3f (цель %.3f), поперёк %.3f (цель %.3f)",
			along, tAlong, across, tAcross)
	}
	if math.Abs(up) > 0.01 {
		t.Errorf("центр стола не на уровне основания фермы: %.3f м", up)
	}
}

// Оси башни обязаны быть правой ортонормированной тройкой: иначе «поперёк»
// окажется не поперёк, и допуск в два метра начнёт мерить не ту величину.
func TestCatchTowerAxesAreOrthonormal(t *testing.T) {
	tower := newCatchTower(vehicle.StarshipConfig())

	for _, c := range []struct {
		name string
		v    physics.Vec3
	}{{"вдоль", tower.along}, {"поперёк", tower.across}, {"вверх", tower.up}} {
		if math.Abs(c.v.Norm()-1) > 1e-9 {
			t.Errorf("ось «%s» не единичная: %.12f", c.name, c.v.Norm())
		}
	}
	if d := tower.along.Dot(tower.across); math.Abs(d) > 1e-9 {
		t.Errorf("вдоль и поперёк не перпендикулярны: %.12f", d)
	}
	if d := tower.along.Dot(tower.up); math.Abs(d) > 1e-9 {
		t.Errorf("вдоль и вверх не перпендикулярны: %.12f", d)
	}
	if d := tower.along.Cross(tower.across).Dot(tower.up); d < 0.999 {
		t.Errorf("тройка левая: вдоль × поперёк · вверх = %.6f", d)
	}
}

// Попадание точно в центр зоны — нулевой промах по всем трём осям.
func TestCatchExactHitIsZeroMiss(t *testing.T) {
	tower := newCatchTower(vehicle.StarshipConfig())
	tAlong, tAcross, tUp := tower.Target()

	centre := tower.base.
		Add(tower.along.Scale(tAlong)).
		Add(tower.across.Scale(tAcross)).
		Add(tower.up.Scale(tUp))

	along, across, up := tower.decompose(physics.ECEFToECI(centre, 0), 0)
	if math.Abs(along-tAlong) > 0.01 || math.Abs(across-tAcross) > 0.01 || math.Abs(up-tUp) > 0.01 {
		t.Errorf("центр зоны не сходится сам с собой: %.3f/%.3f/%.3f против %.3f/%.3f/%.3f",
			along, across, up, tAlong, tAcross, tUp)
	}
}

// Условие захвата обязано отвергать проход мимо просвета — это удар о руку,
// а не «слегка неточная посадка».
func TestCatchRejectsMissedGap(t *testing.T) {
	tower := newCatchTower(vehicle.StarshipConfig())
	tAlong, _, tUp := tower.Target()

	good := catchPass{
		Valid: true, Crossed: true, LugSupport: [2]bool{true, true},
		Along: tAlong, Across: 0, Up: tUp,
		Vertical: 1, Horizontal: 0.5, Tilt: 1, AngularRate: 0.5,
	}
	if !tower.caught(good) {
		t.Fatal("точный подход в центр зоны не признан захватом")
	}

	// Половина просвета минус радиус корпуса — дальше корпус физически
	// не помещается между руками.
	clearance := tower.ArmGap/2 - tower.BodyRadius
	bad := good
	bad.Across = clearance + 0.5
	if tower.caught(bad) {
		t.Errorf("проход мимо просвета (%.2f м при зазоре %.2f м) признан захватом",
			bad.Across, clearance)
	}

	// Не пересёк плоскость — захвата нет ни при каких числах.
	notYet := good
	notYet.Crossed = false
	if tower.caught(notYet) {
		t.Error("успех выставлен без пересечения плоскости")
	}
}

func TestMovingArmsTrimLateralCatchError(t *testing.T) {
	tower := newCatchTower(vehicle.StarshipConfig())
	tAlong, _, tUp := tower.Target()
	p := catchPass{
		Valid: true, Crossed: true, LugSupport: [2]bool{true, true},
		Along: tAlong, Across: 4, Up: tUp,
		Vertical: 1, Horizontal: 0.5, Tilt: 1, AngularRate: 0.5,
		ArmAcross: 4,
	}
	if !tower.caught(p) {
		t.Fatal("сопровождение рук не компенсировало допустимый поперечный уход")
	}
}

func TestCaptureArmTrackerDoesNotExtrapolateBrakedLateralMotion(t *testing.T) {
	const elapsed, dt = 415.0, 0.05
	tower := newCatchTower(testBoosterConfig(t))
	positionECEF := tower.TargetECEF().Add(tower.up.Scale(80))
	position := physics.ECEFToECI(positionECEF, elapsed)
	downward := tower.up.Scale(-2)
	ground := physics.ECEFToECI(downward, elapsed)
	b := newTestBooster(t, position, ground.Add(physics.CorotatingVelocity(position)), elapsed)
	b.phase = BoosterFinalDivert
	b.captureStaging = true
	b.towerLink = true

	prevPosition := physics.ECEFToECI(positionECEF.Sub(downward.Scale(dt)), elapsed-dt)
	prevGround := physics.ECEFToECI(downward.Sub(tower.across.Scale(0.1)), elapsed-dt)
	b.updateTowerArms(VehicleState{
		Position: prevPosition,
		Velocity: prevGround.Add(physics.CorotatingVelocity(prevPosition)),
	}, elapsed-dt, dt)

	if math.Abs(b.towerArmAcross) > 1e-6 {
		t.Fatalf("arm carriage moved %.4f m while the stage is descending centered", b.towerArmAcross)
	}
}

func TestArmsOpenByPivotAndTrackOnTowerRadius(t *testing.T) {
	tower := newCatchTower(vehicle.StarshipConfig())
	closed := tower.armGeometry(1, 0, tower.ArmGap)
	opened := tower.armGeometry(1, 0, tower.ArmOpenGap)
	if opened.direction.Y <= closed.direction.Y {
		t.Fatalf("открытая рука не отклонилась наружу: closed=%.4f, open=%.4f",
			closed.direction.Y, opened.direction.Y)
	}

	arc := 4.0
	x, y := tower.trackedTarget(arc)
	if math.Abs(math.Hypot(x, y)-tower.ArmReach) > 1e-9 {
		t.Fatalf("центр просвета ушёл с радиуса башни: r=%.6f вместо %.6f",
			math.Hypot(x, y), tower.ArmReach)
	}
	if math.Abs(y-arc) > 0.02 {
		t.Fatalf("малый дуговой ход %.2f м дал поперечное смещение %.3f м", arc, y)
	}

	for _, side := range []float64{-1, 1} {
		arm := tower.armGeometry(side, arc, tower.ArmGap)
		if math.Abs(arm.pivot.X-tower.TowerWidth/2) > 1e-9 ||
			math.Abs(arm.pivot.Y-side*tower.TowerWidth/2) > 1e-9 {
			t.Fatalf("рука %.0f не закреплена на каретке башни: %+v", side, arm.pivot)
		}
	}
}

func TestArmContactCoversFinitePhysicalReach(t *testing.T) {
	tower := newCatchTower(vehicle.StarshipConfig())
	_, _, tUp := tower.Target()
	p := catchPass{
		Valid: true, Crossed: true, Up: tUp,
		Along:  tower.TowerWidth/2 + tower.ArmLength,
		Across: tower.ArmGap / 2,
	}
	if !tower.armContact(p) {
		t.Fatal("пересечение корпуса с концом руки не распознано как контакт")
	}
	p.Along += 2*tower.BodyRadius + 1
	if tower.armContact(p) {
		t.Fatal("пролёт за физическим концом руки ошибочно признан контактом")
	}
}

func TestTowerArmTrackerRespectsTravelAndMovesTowardVehicle(t *testing.T) {
	b, _ := boosterInCoast(t, 1)
	b.phase = BoosterFinalDivert
	b.towerLink, b.towerObsFresh = true, true
	b.setEngineGroup(boosterLandingLow)
	b.attitude.Orientation, _ = physics.AimBasis(physics.ECEFToECI(b.tower.up, b.elapsed),
		physics.ECEFToECI(b.tower.across, b.elapsed))
	b.returnChecked = true
	b.plan.Decision = landingCommitted
	b.exchangeTowerStatus()
	if math.Abs(b.towerArmGap-b.tower.ArmOpenGap) > 1e-9 {
		t.Fatalf("до снижения руки должны быть разведены: %.2f вместо %.2f м",
			b.towerArmGap, b.tower.ArmOpenGap)
	}
	target := b.tower.TargetECEF().
		Add(b.tower.across.Scale(4)).
		Add(b.tower.up.Scale(25))
	b.state.Position = physics.ECEFToECI(target, b.elapsed)
	down := physics.ECEFToECI(b.tower.up.Scale(-5), b.elapsed)
	b.state.Velocity = physics.CorotatingVelocity(b.state.Position).Add(down)

	for i := 0; i < 200; i++ {
		b.updateTowerArms(b.state, b.elapsed, 0.05)
	}
	if b.towerArmAcross <= 0 || b.towerArmAcross > b.tower.ArmTrackRange {
		t.Fatalf("каретка пришла в недопустимое положение %.2f м", b.towerArmAcross)
	}
	if math.Abs(b.towerArmVelocity) > b.tower.ArmTrackSpeed+1e-9 {
		t.Fatalf("скорость каретки %.2f превышает предел %.2f м/с",
			b.towerArmVelocity, b.tower.ArmTrackSpeed)
	}
	if b.towerArmGap <= b.tower.ArmGap || b.towerArmGap >= b.tower.ArmOpenGap {
		t.Fatal("expected a partially closed funnel above lock height")
	}
	b.state.Position = physics.ECEFToECI(target.Sub(b.tower.up.Scale(15)), b.elapsed)
	b.state.Velocity = physics.CorotatingVelocity(b.state.Position).Add(down)
	for i := 0; i < 200; i++ {
		b.updateTowerArms(b.state, b.elapsed, 0.05)
	}
	if math.Abs(b.towerArmGap-b.tower.ArmGap) > 1e-9 {
		t.Fatalf("руки не сомкнулись до рабочего просвета: %.2f вместо %.2f м",
			b.towerArmGap, b.tower.ArmGap)
	}
}

func TestTiltedBodyCannotPassThroughTowerArms(t *testing.T) {
	cfg := vehicle.StarshipConfig()
	tower := newCatchTower(cfg)
	position := tower.TargetECEF()
	q, _ := physics.AimBasis(tower.up, tower.across)
	b := Booster{
		Config:      cfg,
		flightBody:  &flightBody{attitude: VehicleAttitude{Orientation: q}},
		tower:       tower,
		towerArmGap: tower.ArmGap,
	}

	centered := VehicleState{Position: physics.ECEFToECI(position, 0)}
	if b.intersectsArms(centered, 0) {
		t.Fatal("вертикальный корпус в центре рабочего просвета касается руки")
	}

	// В рабочем просвете остаётся только 2.5 м бокового запаса для корпуса
	// радиусом 4.5 м. Смещение на 3 м уже означает реальное пересечение.
	offset := position.Add(tower.across.Scale(3))
	striking := VehicleState{Position: physics.ECEFToECI(offset, 0)}
	if !b.intersectsArms(striking, 0) {
		t.Fatal("корпус, пересекающий внутреннюю кромку руки, прошёл сквозь неё")
	}
}

// Скорость и наклон входят в условие наравне с положением: попасть в просвет
// на сорока метрах в секунду — это не захват, а удар.
func TestCatchRejectsExcessiveState(t *testing.T) {
	tower := newCatchTower(vehicle.StarshipConfig())
	tAlong, _, tUp := tower.Target()

	base := catchPass{
		Valid: true, Crossed: true, LugSupport: [2]bool{true, true},
		Along: tAlong, Up: tUp,
		Vertical: 1, Horizontal: 0.5, Tilt: 1, AngularRate: 0.5,
	}
	cases := []struct {
		name string
		mod  func(*catchPass)
	}{
		{"скорость снижения", func(p *catchPass) { p.Vertical = tower.MaxVertical + 1 }},
		{"боковая скорость", func(p *catchPass) { p.Horizontal = tower.MaxHorizontal + 1 }},
		{"наклон", func(p *catchPass) { p.Tilt = tower.MaxTilt + 1 }},
		{"угловая скорость", func(p *catchPass) { p.AngularRate = tower.MaxAngularRate + 1 }},
		{"высота", func(p *catchPass) { p.Up = tUp + tower.CatchWindow + 1 }},
		{"вдоль рук", func(p *catchPass) { p.Along = tAlong + tower.CorridorAlong + 1 }},
	}
	for _, c := range cases {
		p := base
		c.mod(&p)
		if tower.caught(p) {
			t.Errorf("превышение «%s» признано захватом", c.name)
		}
	}
}

// Телеметрия до подхода — NaN, а не ноль: ноль здесь означал бы «промах
// нулевой» (см. CLAUDE.md про неопределённые величины).
func TestCatchTelemetryUndefinedIsNaN(t *testing.T) {
	tower := newCatchTower(vehicle.StarshipConfig())
	tel := catchTelemetry(tower, catchPass{})

	for name, v := range map[string]Float{
		"catchMissX":          tel.MissX,
		"catchMissY":          tel.MissY,
		"catchMissZ":          tel.MissZ,
		"catchMissHorizontal": tel.MissHorizontal,
		"catchMiss3D":         tel.Miss3D,
		"catchTilt":           tel.Tilt,
	} {
		if !math.IsNaN(float64(v)) {
			t.Errorf("%s до подхода равно %v, а должно быть NaN", name, float64(v))
		}
	}
	if tel.TargetZ != tower.CatchHeight {
		t.Errorf("высота цели %.1f вместо %.1f", tel.TargetZ, tower.CatchHeight)
	}
}

// Наведение обязано вести ступень к ПЛОСКОСТИ ЗАХВАТА, а не к поверхности.
//
// Проверяется тот отказ, ради которого правка и делалась: снижение погашено,
// но плоскость рук ещё выше — отпускать тягу нельзя. Прежний закон в этом
// месте честно возвращал ноль (для посадки на поверхность это означало «уже
// сели»), ступень падала свободно оставшиеся десятки метров и приходила в
// зону захвата на сорока метрах в секунду.
func TestGuidanceHoldsDescentAboveCatchPlane(t *testing.T) {
	b, nav := boosterInCoast(t, 1)

	// Ставим ступень над самой зоной захвата с уже погашенным снижением.
	tower := b.tower
	up := nav.Position.Unit()
	radius := physics.EarthRadius + tower.CatchHeight + 20
	nav.Position = up.Scale(radius)
	nav.Frame = physics.NewLocalFrame(nav.Position)
	nav.Altitude = tower.CatchHeight + 20
	nav.RadialVelocity = -1.0
	nav.Velocity = physics.CorotatingVelocity(nav.Position).Add(nav.Frame.Up.Scale(-1.0))
	nav.AirRelativeVelocity = nav.Frame.Up.Scale(-1.0)

	if got := b.landingRequiredThrust(nav); got <= 0 {
		t.Fatalf("над плоскостью захвата тяга отпущена: %.3f Н", got)
	}

	// А ниже плоскости уже нечего делать: либо поймали, либо нет.
	nav.Altitude = tower.CatchHeight - 1
	nav.Position = up.Scale(physics.EarthRadius + nav.Altitude)
	nav.Frame = physics.NewLocalFrame(nav.Position)
	if got := b.landingRequiredThrust(nav); got != 0 {
		t.Errorf("ниже плоскости захвата тяга не отпущена: %.3f Н", got)
	}
}

// Остаток пути считается до плоскости захвата, а не до поверхности.
func TestCatchAltitudeIsMeasuredFromCatchPlane(t *testing.T) {
	b, _ := boosterInCoast(t, 1)
	if got, want := b.catchAltitude(1000), 1000-b.tower.CatchHeight; got != want {
		t.Errorf("высота над зоной захвата %.3f вместо %.3f", got, want)
	}
}

// Предел наклона у самой плоскости захвата обязан закрываться, и он не должен
// раскрываться настежь оттого, что вертикальная скорость прошла через ноль:
// именно так корпус и заваливался набок.
func TestCatchTiltLimitClosesNearPlane(t *testing.T) {
	b, nav := boosterInCoast(t, 1)
	up := nav.Position.Unit()

	at := func(height, radial float64) float64 {
		nav.Altitude = b.tower.CatchHeight + height
		nav.Position = up.Scale(physics.EarthRadius + nav.Altitude)
		nav.Frame = physics.NewLocalFrame(nav.Position)
		nav.RadialVelocity = radial
		return b.catchTiltLimit(nav)
	}

	far := at(400, -60)
	near := at(5, -2)
	if !(near < far) {
		t.Errorf("предел наклона у плоскости (%.3f рад) не строже дальнего (%.3f рад)", near, far)
	}
	if rising := at(5, +2); rising > far {
		t.Errorf("на подъёме предел наклона раскрылся: %.3f рад против %.3f", rising, far)
	}
}

func TestTwoLugsMustRestOnFiniteBeams(t *testing.T) {
	t0 := newCatchTower(vehicle.StarshipConfig())
	if t0.ArmLength != 36 || t0.LugWidth != 0.2 {
		t.Fatal("unexpected tower dimensions")
	}
	b := Booster{flightBody: &flightBody{}, tower: t0}
	support := func(p catchPass) [2]bool {
		poses := t0.lugPoses(physics.Vec3{X: p.Along, Y: p.Across, Z: t0.deckHeight()}, b.attitude.Orientation, 0)
		return [2]bool{t0.supportSide(poses[0], 0, t0.ArmGap) != 0, t0.supportSide(poses[1], 0, t0.ArmGap) != 0}
	}
	p := catchPass{Valid: true, Crossed: true, Along: t0.ArmReach, Up: t0.CatchHeight, ArmGap: t0.ArmGap}
	b.attitude.Orientation, _ = physics.AimBasis(t0.up, t0.along)
	p.LugSupport = support(p)
	if !t0.caught(p) {
		t.Fatalf("upright and aligned: %+v", p)
	}
	b.attitude.Orientation, _ = physics.AimBasis(t0.up, t0.across)
	p.LugSupport = support(p)
	if t0.caught(p) || t0.armContact(p) {
		t.Fatal("90 degree roll supported by empty space")
	}
	b.attitude.Orientation, _ = physics.AimBasis(t0.up, t0.along)
	p.Across = 1.13
	p.LugSupport = support(p)
	if !t0.centerAccepted(p) || p.LugSupport[0] == p.LugSupport[1] || t0.caught(p) || !t0.armContact(p) {
		t.Fatalf("one-sided contact: %+v", p)
	}
	p.Across = 0
	p.Along = t0.TowerWidth/2 + t0.ArmLength + 1
	if support(p) != ([2]bool{}) {
		t.Fatal("past the beam tips")
	}
}

func TestLugsCrossAtDifferentTimes(t *testing.T) {
	const elapsed = 380.0
	const dt = 0.05
	tower := newCatchTower(testBoosterConfig(t))
	initial := physics.ECEFToECI(tower.TargetECEF(), elapsed)
	b := newTestBooster(t, initial, physics.CorotatingVelocity(initial), elapsed)
	h := b.gimbalArm()
	// A 2 degree lateral tilt gives more than 40 cm height difference.
	// Hold the midpoint centered throughout a slow, co-rotating descent.
	pose := func(at, z float64) (VehicleState, physics.Quaternion) {
		axis := tower.up.Add(tower.across.Scale(math.Tan(2 * physics.DegToRad))).Unit()
		q, _ := physics.AimBasis(physics.ECEFToECI(axis, at), physics.ECEFToECI(tower.along, at))
		com := tower.TargetECEF().Add(tower.up.Scale(tower.LugHeight + z)).Sub(axis.Scale(tower.LugHeight - h))
		pos := physics.ECEFToECI(com.Sub(com.Unit().Scale(h)), at)
		return VehicleState{Position: pos, Velocity: physics.CorotatingVelocity(pos).Sub(physics.ECEFToECI(tower.up, at))}, q
	}
	prev, q := pose(elapsed, 0.5)
	b.state = prev
	b.phase = BoosterLandingBurn
	b.returnChecked = true
	b.plan.Decision = landingCommitted
	b.towerArmGap = tower.ArmGap
	b.towerLink, b.towerObsFresh = true, true
	b.setEngineGroup(boosterLandingLow)
	for i := 1; i <= 20; i++ {
		start := b.elapsed
		b.elapsed = elapsed + float64(i)*dt
		b.state, b.attitude.Orientation = pose(b.elapsed, 0.5-float64(i)*dt)
		b.exchangeTowerStatus()
		b.sampleLugs(prev, q, start, 0, tower.ArmGap)
		if i == 10 && b.lugContacts[0].crossed == b.lugContacts[1].crossed {
			t.Fatal("expected only the lower lug at midpoint")
		}
		prev, q = b.state, b.attitude.Orientation
	}
	a, c := b.lugContacts[0], b.lugContacts[1]
	if !a.safe || !c.safe || !a.supported || !c.supported || a.side == c.side || math.Abs(a.at-c.at) < 0.4 {
		t.Fatalf("invalid independent contacts %+v %+v", a, c)
	}
}

func TestTowerLugsLandOnTopFace(t *testing.T) {
	tower := newCatchTower(vehicle.StarshipConfig())
	_, _, nozzle := tower.Target()
	if math.Abs(nozzle+tower.LugHeight-(tower.ArmHeight+tower.ArmThickness/2)) > 1e-9 {
		t.Fatal("the nominal lug plane must be on the upper surface of the arm")
	}
}

func TestTowerCylinderHasFlatEndsAndRoundCorners(t *testing.T) {
	lo := physics.Vec3{Y: -2, Z: -1.5}
	hi := physics.Vec3{X: 36, Y: 2, Z: 1.5}
	for _, tc := range []struct {
		name      string
		base, tip physics.Vec3
		hit       bool
	}{
		{"above the beam", physics.Vec3{X: 28, Z: 1.6}, physics.Vec3{X: 28, Z: 73}, false},
		{"touches top face", physics.Vec3{X: 28, Z: 1.5}, physics.Vec3{X: 28, Z: 73}, true},
		{"outside corner", physics.Vec3{X: 40, Y: 6, Z: -3}, physics.Vec3{X: 40, Y: 6, Z: 60}, false},
		{"grazes corner", physics.Vec3{X: 39, Y: 5, Z: -3}, physics.Vec3{X: 39, Y: 5, Z: 60}, true},
		{"tilted base edge", physics.Vec3{X: 28, Y: 5, Z: 2}, physics.Vec3{X: 28, Y: -10, Z: 70}, true},
		{"tilted away", physics.Vec3{X: 28, Y: 5, Z: 2}, physics.Vec3{X: 28, Y: 20, Z: 70}, false},
	} {
		if hit := cylinderIntersectsBeam(tc.base, tc.tip, lo, hi, 4.5); hit != tc.hit {
			t.Errorf("%s: hit=%v, want %v", tc.name, hit, tc.hit)
		}
	}
}

func TestTowerStepInterpolatesAttitudeAndMovingArms(t *testing.T) {
	b := Booster{flightBody: &flightBody{}, towerArmGap: 12, towerArmAcross: 2}
	b.attitude.Orientation = physics.QuaternionFromAxisAngle(physics.Vec3{Z: 1}, 0.4)
	start := towerSample{q: physics.Quaternion{W: -1}, arc: 1, gap: 13}
	mid := b.sampleTowerStep(start, 0.5)
	dir := mid.q.Rotate(physics.Vec3{X: 1})
	if math.Abs(dir.Y-math.Sin(0.2)) > 1e-9 || mid.arc != 1.5 || mid.gap != 12.5 {
		t.Fatalf("motion not evaluated at the same instant: %+v", mid)
	}
}

func TestTowerLugMotionAboutMassCentre(t *testing.T) {
	tower := newCatchTower(testBoosterConfig(t))
	st := VehicleState{Position: tower.TargetECEF()}
	b := newTestBooster(t, st.Position, st.Velocity, 0)
	h := b.gimbalArm()
	if h <= 0 || h >= tower.LugHeight {
		t.Fatalf("invalid centre of mass height %.3f", h)
	}
	up := st.Position.Unit()
	com := st.Position.Add(up.Scale(h))
	// The mass centre is at rest in ECI. Rotation about body Y must
	// move the nozzle and the lug station in opposite directions.
	const rate = 0.02
	b.attitude.Omega = physics.Vec3{Y: rate}
	for _, tilt := range []float64{0, 3 * physics.DegToRad} {
		axis := up.Scale(math.Cos(tilt)).Add(tower.across.Scale(math.Sin(tilt)))
		q, _ := physics.AimBasis(axis, tower.along)
		lug, lugV := b.catchPointAt(st, q)
		tail := b.nozzleState(st, q)
		direction := tower.along.Cross(axis)
		for _, tc := range []struct {
			point, velocity physics.Vec3
			lever           float64
		}{{lug, lugV, tower.LugHeight - h}, {tail.Position, tail.Velocity, -h}} {
			if tc.point.Sub(com).Sub(axis.Scale(tc.lever)).Norm() > 1e-7 ||
				tc.velocity.Sub(direction.Scale(rate*tc.lever)).Norm() > 1e-9 {
				t.Fatalf("wrong motion at tilt %.4f, lever %.2f: displacement %+v velocity %+v", tilt, tc.lever, tc.point.Sub(com), tc.velocity)
			}
		}
	}
}
