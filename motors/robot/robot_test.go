package robot

import (
	"fmt"
	"math"
	"testing"
	"time"
)

// fakeBus answers register access like a motor would, rejecting goals outside
// the firmware position limits the way an XL330 reports a limit error.
type fakeBus struct {
	min      int32
	max      int32
	present  int32
	goals    []int32
	torque   []bool
	velocity []uint32
}

func (f *fakeBus) Close() error    { return nil }
func (f *fakeBus) Ping(byte) error { return nil }
func (f *fakeBus) Read(byte, uint16, uint16) ([]byte, error) {
	return nil, fmt.Errorf("fake: raw read unused")
}
func (f *fakeBus) Write(byte, uint16, []byte) error {
	return fmt.Errorf("fake: raw write unused")
}

func (f *fakeBus) ReadU8(_ byte, reg uint16) (byte, error) {
	if reg == RegTorqueEnable {
		n := len(f.torque)
		if n == 0 {
			return 0, nil
		}
		if f.torque[n-1] {
			return 1, nil
		}
		return 0, nil
	}
	return 0, nil
}

func (f *fakeBus) ReadI32(_ byte, reg uint16) (int32, error) {
	switch reg {
	case RegPresentPosition:
		return f.present, nil
	case RegMaxPositionLimit:
		return f.max, nil
	case RegMinPositionLimit:
		return f.min, nil
	case RegGoalPosition:
		if len(f.goals) == 0 {
			return 0, nil
		}
		return f.goals[len(f.goals)-1], nil
	}
	return 0, nil
}

func (f *fakeBus) WriteU8(_ byte, reg uint16, v byte) error {
	if reg == RegTorqueEnable {
		f.torque = append(f.torque, v != 0)
	}
	return nil
}

func (f *fakeBus) WriteU32(id byte, reg uint16, v uint32) error {
	if reg == RegProfileVelocity {
		f.velocity = append(f.velocity, v)
		return nil
	}
	if reg != RegGoalPosition {
		return nil
	}
	ticks := int32(v)
	if ticks < f.min || ticks > f.max {
		return fmt.Errorf("dxl: motor %d: limit", id)
	}
	f.goals = append(f.goals, ticks)
	return nil
}

// A limp motor pushed past its limit reports a present position the firmware
// will not accept as a goal; the sync write must be pulled in range first.
func TestMoveRadSyncsOutOfRangePresent(t *testing.T) {
	bus := &fakeBus{min: 0, max: 4095, present: 5147}
	r := openBus(bus)

	if _, err := r.MoveRad(18, 0, 0); err != nil {
		t.Fatalf("move: %v", err)
	}
	want := []int32{4095, RadToTicks(0)}
	if len(bus.goals) != len(want) || bus.goals[0] != want[0] || bus.goals[1] != want[1] {
		t.Fatalf("goals %v, want %v", bus.goals, want)
	}
}

// A commanded angle beyond the limit is served as close as the firmware allows.
func TestMoveRadClampsCommandedGoal(t *testing.T) {
	bus := &fakeBus{min: 0, max: 4095, present: 2048}
	r := openBus(bus)

	if _, err := r.MoveRad(10, TicksToRad(6000), 0); err != nil {
		t.Fatalf("move: %v", err)
	}
	if len(bus.goals) != 2 || bus.goals[1] != 4095 {
		t.Fatalf("goals %v, want final 4095", bus.goals)
	}
}

// An antenna goal past the limit is served at the limit, not at the stop.
func TestMoveRadClampsAntennaToLimit(t *testing.T) {
	bus := &fakeBus{min: 0, max: 4095, present: 2048}
	r := openBus(bus)

	if _, err := r.MoveRad(17, -3.05, 0); err != nil {
		t.Fatalf("move: %v", err)
	}
	if want := RadToTicks(-2.9); len(bus.goals) != 2 || bus.goals[1] != want {
		t.Fatalf("goals %v, want final %d", bus.goals, want)
	}
}

// SetLimit lets a caller trade protection for reach, up to the firmware limit.
func TestSetLimitWidensRange(t *testing.T) {
	bus := &fakeBus{min: 0, max: 4095, present: 2048}
	r := openBus(bus)

	r.SetLimit(17, -math.Pi, math.Pi)
	if _, err := r.MoveRad(17, -3.05, 0); err != nil {
		t.Fatalf("move: %v", err)
	}
	if want := RadToTicks(-3.05); len(bus.goals) != 2 || bus.goals[1] != want {
		t.Fatalf("goals %v, want final %d", bus.goals, want)
	}
}

// An in-range motor is untouched by the clamp.
func TestMoveRadInRangeUnchanged(t *testing.T) {
	bus := &fakeBus{min: 0, max: 4095, present: 2048}
	r := openBus(bus)

	if _, err := r.MoveRad(18, TicksToRad(2500), 0); err != nil {
		t.Fatalf("move: %v", err)
	}
	want := []int32{2048, 2500}
	if len(bus.goals) != len(want) || bus.goals[0] != want[0] || bus.goals[1] != want[1] {
		t.Fatalf("goals %v, want %v", bus.goals, want)
	}
}

// A duration is the speed knob: the profile velocity is derived from the travel
// it must cover, and the returned duration says what the cap achieved.
func TestMoveRadDerivesVelocityFromDuration(t *testing.T) {
	bus := &fakeBus{min: 0, max: 4095, present: 2048}
	r := openBus(bus)

	teff, err := r.MoveRad(18, TicksToRad(2500), 2*time.Second)
	if err != nil {
		t.Fatalf("move: %v", err)
	}
	// 452 ticks = 0.693 rad in 2 s is 0.346 rad/s = 14 units.
	if len(bus.velocity) != 1 || bus.velocity[0] != 14 {
		t.Fatalf("velocity %v, want 14", bus.velocity)
	}
	if d := teff.Seconds(); d < 1.9 || d > 2.1 {
		t.Fatalf("effective duration %v, want ~2s", teff)
	}
}

// A duration slower than one velocity unit allows falls back to the slowest
// speed, and the returned duration reports the slower truth.
func TestMoveRadClampsSlowDuration(t *testing.T) {
	bus := &fakeBus{min: 0, max: 4095, present: 2048}
	r := openBus(bus)

	teff, err := r.MoveRad(18, TicksToRad(2500), time.Hour)
	if err != nil {
		t.Fatalf("move: %v", err)
	}
	if len(bus.velocity) != 1 || bus.velocity[0] != 1 {
		t.Fatalf("velocity %v, want the minimum 1", bus.velocity)
	}
	if teff < 28*time.Second || teff > 30*time.Second {
		t.Fatalf("clamped duration %v, want ~29s", teff)
	}
}
