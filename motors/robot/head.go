package robot

import (
	"fmt"
	"math"
	"time"

	"github.com/hannesrauhe/goreachable/motors/kin"
)

// Head motion: the 6-DOF Stewart platform (legs 11-16) plus body yaw (10).
// The legs are rigidly coupled, so they are only ever commanded together as a
// consistent IK solution — never individually.

// HeadIDs are [body_yaw, stewart_1..6], the order IK returns joints in.
var HeadIDs = [7]byte{10, 11, 12, 13, 14, 15, 16}

// HeadPresent reads the current head joints as radians [body_yaw, j1..j6].
// It reports the measured position even when a limp head rests outside a leg's
// firmware range; only commanded goals are ever clamped.
func (r *Robot) HeadPresent() ([7]float64, error) {
	var q [7]float64
	for i, id := range HeadIDs {
		t, err := r.PresentPosition(id)
		if err != nil {
			return q, err
		}
		q[i] = TicksToRad(t)
	}
	return q, nil
}

type jointRange struct {
	min, max int32
}

// Nudge records a commanded goal pulled inside a leg's firmware range, e.g.
// when a limp head rests just outside a limit and the sync must start in range.
type Nudge struct {
	Motor string `json:"motor"`
	Ticks int32  `json:"ticks"`
}

func (r *Robot) headLimits() ([7]jointRange, error) {
	var lim [7]jointRange
	for i, id := range HeadIDs {
		min, max, err := r.PositionLimits(id)
		if err != nil {
			return lim, err
		}
		lim[i] = jointRange{min, max}
	}
	return lim, nil
}

// headEngage syncs every goal into range and enables torque, so the first real
// target cannot make a leg jump. present is the true measurement; a leg resting
// out of range is nudged in and reported, never silently redefined.
func (r *Robot) headEngage() ([7]float64, []Nudge, error) {
	r.mu.Lock()
	velocity := r.maxVel
	r.mu.Unlock()
	present, err := r.HeadPresent()
	if err != nil {
		return present, nil, err
	}
	lim, err := r.headLimits()
	if err != nil {
		return present, nil, err
	}
	var nudges []Nudge
	for i, id := range HeadIDs {
		if err := r.SetProfile(id, velocity, 0); err != nil {
			return present, nil, err
		}
		raw := RadToTicks(present[i])
		goal := clampTicks(raw, lim[i].min, lim[i].max)
		if goal != raw {
			name, _ := MotorName(id)
			nudges = append(nudges, Nudge{Motor: name, Ticks: goal - raw})
		}
		if err := r.GotoTicks(id, goal); err != nil {
			return present, nil, err
		}
	}
	for _, id := range HeadIDs {
		if err := r.SetTorque(id, true); err != nil {
			return present, nil, err
		}
	}
	return present, nudges, nil
}

// defaultHeadStep is the goal-write interval of a head glide: 50 Hz leaves the
// bus comfortable at 7 packets a tick and keeps each intermediate pose within a
// few ticks of the last.
const defaultHeadStep = 20 * time.Millisecond

// SleepJoints is the measured limp rest pose [yaw, j1..j6], where the head
// settles under gravity with torque off. Holding it costs almost no torque, so
// cutting torque does not let the head drop. It is measured, not solved: rod
// flex and joint slop put it a few millimetres outside the rigid model, which
// the flex absorbs. It is the one joint vector this package commands directly.
var SleepJoints = [7]float64{0, -0.8038, 1.2011, -0.3805, 0.336, -1.1697, 0.7271}

// Vendor yaw limits, from the official engine's inverse_kinematics_safe. For
// the pure-rotation poses IKSafe sees, MaxRelYaw caps the neck — the head's
// angle relative to the torso — and MaxBodyYaw caps the torso from neutral, so
// a large gaze drags the torso along instead of bending the neck past its rods.
// HeadMove enforces them; there is no override, the harness has no opt-out.
const (
	MaxRelYaw  = 65 * math.Pi / 180
	MaxBodyYaw = 160 * math.Pi / 180
)

// HeadMove glides the head to pose over duration, solving IK internally so the
// joint vector is consistent by construction. bodyYaw is clamped vendor-style
// before solving. A pose whose solution is unreachable, or pushes any leg past
// its firmware range, is refused before anything is written. It returns the
// joints commanded, which a caller may report or measure against.
func (r *Robot) HeadMove(pose kin.Mat4, bodyYaw float64, duration time.Duration) ([7]float64, []Nudge, error) {
	r.mu.Lock()
	k, kerr := r.k, r.kinErr
	r.mu.Unlock()
	if kerr != nil {
		return [7]float64{}, nil, kerr
	}
	q, err := k.IKSafe(pose, bodyYaw, MaxRelYaw, MaxBodyYaw)
	if err != nil {
		return [7]float64{}, nil, err
	}
	nudges, err := r.headMoveJoints(q, duration)
	return q, nudges, err
}

// SleepMove glides the head to SleepJoints, the measured rest pose.
func (r *Robot) SleepMove(duration time.Duration) ([7]float64, []Nudge, error) {
	nudges, err := r.headMoveJoints(SleepJoints, duration)
	return SleepJoints, nudges, err
}

// headMoveJoints glides to a joint vector, refusing it if any leg's goal lies
// past its firmware range: clamping one leg mid-glide would bend a consistent
// vector into a binding one. Start and end in range make every interpolated
// step valid, so the ramp needs no clamping.
func (r *Robot) headMoveJoints(q [7]float64, duration time.Duration) ([]Nudge, error) {
	lim, err := r.headLimits()
	if err != nil {
		return nil, err
	}
	for i, id := range HeadIDs {
		if t := RadToTicks(q[i]); t < lim[i].min || t > lim[i].max {
			name, _ := MotorName(id)
			return nil, fmt.Errorf("robot: %s goal %+.3f rad is outside its range", name, q[i])
		}
	}
	present, nudges, err := r.headEngage()
	if err != nil {
		return nudges, err
	}
	// Ramp from the synced goals, not the raw measurement: a limp leg resting
	// out of range was just pulled in, and the glide starts from there.
	for i := range present {
		present[i] = TicksToRad(clampTicks(RadToTicks(present[i]), lim[i].min, lim[i].max))
	}
	n := int(duration / defaultHeadStep)
	if n < 1 {
		n = 1
	}
	t := time.NewTicker(defaultHeadStep)
	defer t.Stop()
	for k := 1; k <= n; k++ {
		f := float64(k) / float64(n)
		for i, id := range HeadIDs {
			if err := r.GotoTicks(id, RadToTicks(present[i]+(q[i]-present[i])*f)); err != nil {
				return nudges, err
			}
		}
		<-t.C
	}
	for i, id := range HeadIDs {
		if err := r.GotoTicks(id, RadToTicks(q[i])); err != nil {
			return nudges, err
		}
	}
	return nudges, nil
}

// HeadResidual reports the worst distance in ticks between the measured head
// joints and the goal HeadMove would command for q. A head sagging under gravity
// has a real residual, which this reports rather than hides.
func (r *Robot) HeadResidual(q [7]float64) (int32, error) {
	lim, err := r.headLimits()
	if err != nil {
		return 0, err
	}
	var worst int32
	for i, id := range HeadIDs {
		p, err := r.PresentPosition(id)
		if err != nil {
			return 0, err
		}
		if d := abs32(p - clampTicks(RadToTicks(q[i]), lim[i].min, lim[i].max)); d > worst {
			worst = d
		}
	}
	return worst, nil
}
