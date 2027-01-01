// Package robot maps the Reachy Mini motor bus: ids, registers, unit conversion.
package robot

import (
	"errors"
	"fmt"
	"math"
	"sync"
	"time"

	"github.com/hannesrauhe/goreachable/motors/dxl"
	"github.com/hannesrauhe/goreachable/motors/kin"
)

// XL330 control-table registers (reference/rustypot/src/servo/dynamixel/xl330.rs).
// 48 is max and 52 is min, not the order one would expect.
const (
	RegMaxPositionLimit    uint16 = 48
	RegMinPositionLimit    uint16 = 52
	RegTorqueEnable        uint16 = 64
	RegPositionDGain       uint16 = 80
	RegPositionIGain       uint16 = 82
	RegPositionPGain       uint16 = 84
	RegProfileAcceleration uint16 = 108
	RegProfileVelocity     uint16 = 112
	RegGoalPosition        uint16 = 116
	RegMoving              uint16 = 122
	RegPresentPosition     uint16 = 132
)

const Baud = 1_000_000

type Motor struct {
	Name string
	ID   byte
}

// Bus layout from reachy_mini/assets/config/hardware_config.yaml.
var Motors = []Motor{
	{"body_rotation", 10},
	{"stewart_1", 11},
	{"stewart_2", 12},
	{"stewart_3", 13},
	{"stewart_4", 14},
	{"stewart_5", 15},
	{"stewart_6", 16},
	{"right_antenna", 17},
	{"left_antenna", 18},
}

// Ticks per revolution of the output shaft.
const TicksPerRev = 4096

func RadToTicks(rad float64) int32 {
	return int32(math.Round(TicksPerRev * (math.Pi + rad) / (2 * math.Pi)))
}

func TicksToRad(ticks int32) float64 {
	return 2*math.Pi*float64(ticks)/TicksPerRev - math.Pi
}

// regBus is the register access Robot needs; *dxl.Bus implements it.
type regBus interface {
	Close() error
	Ping(id byte) error
	Read(id byte, reg, n uint16) ([]byte, error)
	Write(id byte, reg uint16, data []byte) error
	ReadU8(id byte, reg uint16) (byte, error)
	ReadI32(id byte, reg uint16) (int32, error)
	WriteU8(id byte, reg uint16, v byte) error
	WriteU32(id byte, reg uint16, v uint32) error
}

// Angle range a motor may be commanded into, narrower than the firmware's
// where the hardware binds before it.
type angleLimit struct{ min, max float64 }

// Measured on the real robot: the right antenna jams on its housing around
// tick 55 (-3.045 rad), where the servo stalls and holds current against the
// stop. The pair is limited symmetrically so the folded pose stays mirrored.
var defaultLimits = map[byte]angleLimit{
	17: {-2.9, math.Pi}, // right_antenna
	18: {-math.Pi, 2.9}, // left_antenna
}

// Robot owns the serial bus; all methods are safe for concurrent use.
type Robot struct {
	mu     sync.Mutex
	bus    regBus
	limits map[byte]angleLimit
	maxVel uint32 // profile velocity cap; duration is the speed knob of every move
	k      *kin.Kin
	kinErr error
}

func Open(path string) (*Robot, error) {
	bus, err := dxl.Open(path, Baud)
	if err != nil {
		return nil, err
	}
	r := openBus(bus)
	if err := r.applyDefaultGains(); err != nil {
		bus.Close()
		return nil, err
	}
	return r, nil
}

// The official daemon's position P gains (I=D=0), from its hardware_config.yaml.
// Gains live in RAM and are lost on every power cycle; a stiffer P than this
// makes a holding servo overshoot and hunt audibly. Open writes them.
var defaultPGain = map[byte]uint16{
	10: 200,                                              // body_rotation
	11: 300, 12: 300, 13: 300, 14: 300, 15: 300, 16: 300, // stewart legs
	17: 200, 18: 200, // antennas
}

func openBus(b regBus) *Robot {
	limits := make(map[byte]angleLimit, len(defaultLimits))
	for id, l := range defaultLimits {
		limits[id] = l
	}
	k, kerr := kin.New()
	return &Robot{bus: b, limits: limits, maxVel: DefaultMaxVelocity, k: k, kinErr: kerr}
}

// DefaultMaxVelocity is the profile velocity cap MoveRad starts with.
const DefaultMaxVelocity = 100

// SetMaxVelocity caps the profile velocity derived from a move's duration, the
// safety net against a duration short enough to demand full speed.
func (r *Robot) SetMaxVelocity(v uint32) {
	r.mu.Lock()
	defer r.mu.Unlock()
	r.maxVel = v
}

// Limit reports the angle range id is commanded in.
func (r *Robot) Limit(id byte) (min, max float64) {
	r.mu.Lock()
	defer r.mu.Unlock()
	l, ok := r.limits[id]
	if !ok {
		return -math.Pi, math.Pi
	}
	return l.min, l.max
}

// SetLimit overrides the commanded range of one motor. Only worth doing after
// checking that the hardware can actually hold it there; the firmware limit
// still applies on top.
func (r *Robot) SetLimit(id byte, min, max float64) {
	r.mu.Lock()
	defer r.mu.Unlock()
	r.limits[id] = angleLimit{min, max}
}

func (r *Robot) clampRad(id byte, rad float64) float64 {
	min, max := r.Limit(id)
	return math.Max(min, math.Min(max, rad))
}

func (r *Robot) Close() error { return r.bus.Close() }

func (r *Robot) Ping(id byte) error {
	r.mu.Lock()
	defer r.mu.Unlock()
	return r.bus.Ping(id)
}

func (r *Robot) SetTorque(id byte, on bool) error {
	r.mu.Lock()
	defer r.mu.Unlock()
	var v byte
	if on {
		v = 1
	}
	return r.bus.WriteU8(id, RegTorqueEnable, v)
}

func (r *Robot) TorqueEnabled(id byte) (bool, error) {
	r.mu.Lock()
	defer r.mu.Unlock()
	v, err := r.bus.ReadU8(id, RegTorqueEnable)
	return v != 0, err
}

// SetProfile caps velocity (0.229 rpm units) and acceleration for the next moves.
func (r *Robot) SetProfile(id byte, velocity, acceleration uint32) error {
	r.mu.Lock()
	defer r.mu.Unlock()
	if err := r.bus.WriteU32(id, RegProfileVelocity, velocity); err != nil {
		return err
	}
	return r.bus.WriteU32(id, RegProfileAcceleration, acceleration)
}

// PIDGains reads a motor's position PID gains. They live in RAM, so a power
// cycle restores the factory values.
func (r *Robot) PIDGains(id byte) (p, i, d uint16, err error) {
	r.mu.Lock()
	defer r.mu.Unlock()
	b, err := r.bus.Read(id, RegPositionDGain, 6)
	if err != nil {
		return 0, 0, 0, err
	}
	return uint16(b[4]) | uint16(b[5])<<8, uint16(b[2]) | uint16(b[3])<<8,
		uint16(b[0]) | uint16(b[1])<<8, nil
}

// applyDefaultGains writes the official P gain to every motor that has one.
func (r *Robot) applyDefaultGains() error {
	for _, m := range Motors {
		p, ok := defaultPGain[m.ID]
		if !ok {
			continue
		}
		if err := r.SetPIDGains(m.ID, p, 0, 0); err != nil {
			return fmt.Errorf("%s: %w", m.Name, err)
		}
	}
	return nil
}

// SetPIDGains overrides one motor's position PID gains. Open already wrote the
// official values; reach for this only to deviate from them.
func (r *Robot) SetPIDGains(id byte, p, i, d uint16) error {
	r.mu.Lock()
	defer r.mu.Unlock()
	if err := r.bus.Write(id, RegPositionPGain, []byte{byte(p), byte(p >> 8)}); err != nil {
		return err
	}
	if err := r.bus.Write(id, RegPositionIGain, []byte{byte(i), byte(i >> 8)}); err != nil {
		return err
	}
	return r.bus.Write(id, RegPositionDGain, []byte{byte(d), byte(d >> 8)})
}

func (r *Robot) PresentPosition(id byte) (int32, error) {
	r.mu.Lock()
	defer r.mu.Unlock()
	return r.bus.ReadI32(id, RegPresentPosition)
}

// PositionLimits reads the angle range the firmware enforces on goals.
func (r *Robot) PositionLimits(id byte) (min, max int32, err error) {
	r.mu.Lock()
	defer r.mu.Unlock()
	max, err = r.bus.ReadI32(id, RegMaxPositionLimit)
	if err != nil {
		return 0, 0, err
	}
	min, err = r.bus.ReadI32(id, RegMinPositionLimit)
	return min, max, err
}

func clampTicks(v, min, max int32) int32 {
	if v < min {
		return min
	}
	if v > max {
		return max
	}
	return v
}

func (r *Robot) Moving(id byte) (bool, error) {
	r.mu.Lock()
	defer r.mu.Unlock()
	v, err := r.bus.ReadU8(id, RegMoving)
	return v != 0, err
}

// GotoTicks writes a goal position as the firmware sees it; torque must already
// be enabled. Use MoveRad to command an angle.
func (r *Robot) GotoTicks(id byte, ticks int32) error {
	r.mu.Lock()
	defer r.mu.Unlock()
	return r.bus.WriteU32(id, RegGoalPosition, uint32(ticks))
}

// GoalTicks reads back the current goal position.
func (r *Robot) GoalTicks(id byte) (int32, error) {
	r.mu.Lock()
	defer r.mu.Unlock()
	return r.bus.ReadI32(id, RegGoalPosition)
}

// radPerSecPerUnit converts a Dynamixel profile-velocity unit to rad/s.
const radPerSecPerUnit = 0.229 / 60 * 2 * math.Pi

// ProfileVelocity picks the profile velocity that covers travel (rad) in dur,
// capped at max, and the duration that velocity actually achieves. dur=0 means
// as fast as the cap allows; a duration slower than the cap allows falls back
// to the slowest speed, and the returned duration says what really happens.
func ProfileVelocity(travel float64, dur time.Duration, max uint32) (uint32, time.Duration) {
	if max < 1 {
		max = 1
	}
	if travel <= 0 {
		return max, 0
	}
	v := max
	if dur > 0 {
		v = uint32(math.Round(travel / dur.Seconds() / radPerSecPerUnit))
		if v < 1 {
			v = 1
		}
		if v > max {
			v = max
		}
	}
	teff := time.Duration(travel / (float64(v) * radPerSecPerUnit) * float64(time.Second))
	return v, teff
}

// MoveRad moves one motor to an absolute angle over duration, first syncing goal
// to present so enabling torque cannot make it jump. The profile velocity is
// derived from the travel and duration, capped by SetMaxVelocity; the returned
// duration is what that cap achieves. The angle is served as close as the
// motor's limits allow. A limp motor can be pushed outside them; sync and goal
// are clamped in, the measurement never is.
func (r *Robot) MoveRad(id byte, rad float64, duration time.Duration) (time.Duration, error) {
	r.mu.Lock()
	maxVel := r.maxVel
	r.mu.Unlock()
	present, err := r.PresentPosition(id)
	if err != nil {
		return 0, err
	}
	min, max, err := r.PositionLimits(id)
	if err != nil {
		return 0, err
	}
	goal := clampTicks(RadToTicks(r.clampRad(id, rad)), min, max)
	vel, teff := ProfileVelocity(math.Abs(TicksToRad(goal)-TicksToRad(present)), duration, maxVel)
	if err := r.SetProfile(id, vel, 0); err != nil {
		return 0, err
	}
	if err := r.GotoTicks(id, clampTicks(present, min, max)); err != nil {
		return 0, err
	}
	if err := r.SetTorque(id, true); err != nil {
		return 0, err
	}
	if err := r.GotoTicks(id, goal); err != nil {
		return 0, err
	}
	return teff, nil
}

// State is one motor's report for the REST API.
type State struct {
	Name         string  `json:"name"`
	ID           byte    `json:"id"`
	Online       bool    `json:"online"`
	PresentTicks int32   `json:"present_ticks"`
	PresentRad   float64 `json:"present_rad"`
	GoalTicks    int32   `json:"goal_ticks"`
	TorqueOn     bool    `json:"torque_on"`
}

// State reads one motor; the returned State has Online=false when it does not answer.
func (r *Robot) State(id byte) (State, error) {
	name, err := MotorName(id)
	if err != nil {
		return State{}, err
	}
	s := State{Name: name, ID: id}
	if err := r.Ping(id); err != nil {
		return s, err
	}
	s.Online = true
	if p, err := r.PresentPosition(id); err == nil {
		s.PresentTicks, s.PresentRad = p, TicksToRad(p)
	}
	if g, err := r.GoalTicks(id); err == nil {
		s.GoalTicks = g
	}
	if t, err := r.TorqueEnabled(id); err == nil {
		s.TorqueOn = t
	}
	return s, nil
}

// Scan reports every motor on the bus.
func (r *Robot) Scan() []State {
	out := make([]State, 0, len(Motors))
	for _, m := range Motors {
		s, _ := r.State(m.ID)
		out = append(out, s)
	}
	return out
}

// ErrNotSettled reports a move that did not reach its goal within the timeout.
var ErrNotSettled = errors.New("robot: move did not settle")

// WaitSettled polls until present position is within tol ticks of the goal the
// servo holds, which is where a limited move actually ends up rather than where
// it was asked to go.
func (r *Robot) WaitSettled(id byte, tol int32, timeout time.Duration) (int32, error) {
	goal, err := r.GoalTicks(id)
	if err != nil {
		return 0, err
	}
	deadline := time.Now().Add(timeout)
	var now int32
	for {
		p, err := r.PresentPosition(id)
		if err != nil {
			return 0, err
		}
		now = p
		if abs32(now-goal) <= tol {
			return now, nil
		}
		if time.Now().After(deadline) {
			return now, ErrNotSettled
		}
		time.Sleep(50 * time.Millisecond)
	}
}

func abs32(v int32) int32 {
	if v < 0 {
		return -v
	}
	return v
}

func MotorName(id byte) (string, error) {
	for _, m := range Motors {
		if m.ID == id {
			return m.Name, nil
		}
	}
	return "", fmt.Errorf("robot: unknown motor id %d", id)
}
