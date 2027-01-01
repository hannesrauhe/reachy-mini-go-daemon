package robot

import "time"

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

// HeadMove glides the head to q over duration, writing interpolated goals every
// 20 ms. The legs drive one rigid plate, so a single large goal would let them
// move at different rates and bind; fine steps keep every intermediate near a
// valid pose. duration is the speed control, so the profile velocity is the
// robot-wide cap, high enough to track the ramp rather than lag it. Every goal
// is clamped in range.
func (r *Robot) HeadMove(q [7]float64, duration time.Duration) ([]Nudge, error) {
	step := defaultHeadStep
	present, nudges, err := r.headEngage()
	if err != nil {
		return nudges, err
	}
	lim, err := r.headLimits()
	if err != nil {
		return nudges, err
	}
	n := int(duration / step)
	if n < 1 {
		n = 1
	}
	t := time.NewTicker(step)
	defer t.Stop()
	for k := 1; k <= n; k++ {
		f := float64(k) / float64(n)
		for i, id := range HeadIDs {
			goal := clampTicks(RadToTicks(present[i]+(q[i]-present[i])*f), lim[i].min, lim[i].max)
			if err := r.GotoTicks(id, goal); err != nil {
				return nudges, err
			}
		}
		<-t.C
	}
	for i, id := range HeadIDs {
		if err := r.GotoTicks(id, clampTicks(RadToTicks(q[i]), lim[i].min, lim[i].max)); err != nil {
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
