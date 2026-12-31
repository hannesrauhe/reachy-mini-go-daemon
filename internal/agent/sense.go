package agent

import (
	"context"
	"encoding/json"
	"log"
	"sync"
	"time"
)

// motorDeadband is the agent-side floor on top of the daemon's own 2-tick
// deadband. The daemon reports any real movement; this ignores the couple of
// ticks a limp joint wanders by when the bus is read twice.
const motorDeadband = 0.02

// settleQuiet is the margin on top of a move's own duration that it refuses to
// believe anything it senses. Without it the agent's own motion is the loudest
// event in the system and it triggers itself forever.
const settleQuiet = 700 * time.Millisecond

const burstDebounce = 300 * time.Millisecond

// Trigger is what woke the model. It says what changed, never what to do about it.
type Trigger struct {
	Reason string      `json:"reason"`
	Motors []MotorMove `json:"motors,omitempty"`
	Motion *Motion     `json:"motion,omitempty"`
	Note   string      `json:"note,omitempty"`
}

type MotorMove struct {
	Name    string  `json:"name"`
	FromRad float64 `json:"from_rad"`
	ToRad   float64 `json:"to_rad"`
}

type Motion struct {
	Change float64 `json:"change"`
	Before []byte  `json:"-"` // the pair the change was measured from
	After  []byte  `json:"-"`
}

func (t Trigger) String() string {
	buf, err := json.Marshal(t)
	if err != nil {
		return `{"reason":"` + t.Reason + `"}`
	}
	return string(buf)
}

// parts is the trigger as a model message, with the two frames it was measured
// from when there are any: they are the only record of a change already over.
func (t Trigger) parts() any {
	if t.Motion == nil || len(t.Motion.Before) == 0 || len(t.Motion.After) == 0 {
		return "What just happened: " + t.String()
	}
	return []Part{{Type: "text", Text: "Something moved in view. Your camera caught it in these " +
		"two pictures, taken from the same spot a few seconds apart: the first just before, the " +
		"second just after. The change may be small. Observe in one short line what you see change " +
		"between them."},
		ImagePart(t.Motion.Before), ImagePart(t.Motion.After)}
}

// Sense turns the daemon's signals into triggers, paced so the shared GPU sees
// one turn at a time.
type Sense struct {
	client *Client
	cfg    Config
	log    *log.Logger

	// out has one slot. A trigger that arrives while another waits replaces it:
	// a stale "something moved" is worth less than the newest one.
	out chan Trigger

	// armed gates the camera poll. Set by the agent, so disarming stops the
	// snapshots as well as the turns.
	armed func() bool

	mu       sync.Mutex
	known    map[byte]float64 // last reported position, to tell a change from a baseline
	names    map[byte]string
	burst    map[byte]*MotorMove
	burstAt  time.Time
	quiet    time.Time // sense is not trustworthy until then
	expected map[string]*claim
	lastWake time.Time
	debounce time.Duration
	flushing bool
}

// claim is how many command events of a kind the agent is about to cause.
type claim struct {
	n     int
	until time.Time
}

func NewSense(client *Client, cfg Config, logger *log.Logger) *Sense {
	names := map[byte]string{}
	for _, m := range motorNames {
		names[m.ID] = m.Name
	}
	return &Sense{
		client:   client,
		cfg:      cfg,
		log:      logger,
		out:      make(chan Trigger, 1),
		known:    map[byte]float64{},
		names:    names,
		burst:    map[byte]*MotorMove{},
		expected: map[string]*claim{},
		debounce: burstDebounce,
	}
}

var motorNames = []struct {
	ID   byte
	Name string
}{
	{10, "body_rotation"}, {11, "stewart_1"}, {12, "stewart_2"}, {13, "stewart_3"},
	{14, "stewart_4"}, {15, "stewart_5"}, {16, "stewart_6"}, {17, "right_antenna"},
	{18, "left_antenna"},
}

// Run owns the trigger stream until ctx is done.
func (s *Sense) Run(ctx context.Context) {
	go newVision(s.client, s.cfg, s.log, func(m Motion) {
		s.push(Trigger{Reason: "motion", Motion: &m})
	}, func() bool { return s.armed == nil || s.armed() }, s.quietNow).Run(ctx)
	s.push(Trigger{Reason: "startup", Note: "the agent process just started"})
	go s.explore(ctx)
	s.idle(ctx)
}

// SinceWake is how long the robot has gone without waking the model, which is
// the only sense of time passing it has between turns.
func (s *Sense) SinceWake() time.Duration {
	s.mu.Lock()
	defer s.mu.Unlock()
	if s.lastWake.IsZero() {
		return 0
	}
	return time.Since(s.lastWake)
}

// explore pokes the model to look around on a timer, so a room that never moves
// still gets visited. Unlike idle it fires even while other triggers keep coming.
func (s *Sense) explore(ctx context.Context) {
	if s.cfg.ExploreAfter <= 0 {
		return
	}
	t := time.NewTicker(s.cfg.ExploreAfter)
	defer t.Stop()
	for {
		select {
		case <-ctx.Done():
			return
		case <-t.C:
			s.push(Trigger{Reason: "explore", Note: "look around the room you are in: turn your " +
				"head across it, look at what changed, remember what you learn"})
		}
	}
}

// quietNow reports whether the robot is doing something the agent asked for, so
// its sensors are not trustworthy. Vision uses it to keep watching without
// reporting its own motion as a change.
func (s *Sense) quietNow() bool {
	s.mu.Lock()
	defer s.mu.Unlock()
	return time.Now().Before(s.quiet)
}

// Next returns the next trigger worth a model turn.
func (s *Sense) Next(ctx context.Context) (Trigger, bool) {
	for {
		select {
		case <-ctx.Done():
			return Trigger{}, false
		case t := <-s.out:
			return t, true
		}
	}
}

func (s *Sense) push(t Trigger) {
	s.mu.Lock()
	s.lastWake = time.Now()
	s.mu.Unlock()
	select {
	case s.out <- t:
	default:
		select {
		case <-s.out: // drop the older one, the world has moved on
		default:
		}
		select {
		case s.out <- t:
		default:
		}
	}
}

// Watch consumes /watch. The daemon only reads the bus while a client is
// connected, so this goroutine existing is what makes touch sensing work.
func (s *Sense) Watch(ctx context.Context) {
	s.client.Watch(ctx, s.onEvent, func(err error) {
		s.log.Printf("watch lost: %v", err)
	})
}

type stateEvent struct {
	T      float64      `json:"t"`
	Motors []stateMotor `json:"motors"`
}

type stateMotor struct {
	Name       string  `json:"name"`
	ID         byte    `json:"id"`
	Online     bool    `json:"online"`
	PresentRad float64 `json:"present_rad"`
}

type commandEvent struct {
	T        float64            `json:"t"`
	Kind     string             `json:"kind"`
	Targets  map[string]float64 `json:"targets"`
	Duration float64            `json:"duration"`
}

func (s *Sense) onEvent(ev Event) {
	switch ev.Kind {
	case "state":
		var se stateEvent
		if err := json.Unmarshal(ev.Data, &se); err == nil {
			s.onState(se)
		}
	case "command":
		var ce commandEvent
		if err := json.Unmarshal(ev.Data, &ce); err == nil {
			s.onCommand(ce)
		}
	}
}

func (s *Sense) onState(se stateEvent) {
	quiet := time.Now().Before(s.quiet)
	s.mu.Lock()
	for _, m := range se.Motors {
		if !m.Online {
			continue
		}
		prev, seenBefore := s.known[m.ID]
		s.known[m.ID] = m.PresentRad
		// A reading taken while the robot is doing what the agent asked still sets
		// the baseline for the next one, or the agent's own move resurfaces as a
		// touch the moment the quiet window closes.
		if quiet || !seenBefore || abs(m.PresentRad-prev) < motorDeadband {
			continue
		}
		name := s.names[m.ID]
		if name == "" {
			name = m.Name
		}
		if b, ok := s.burst[m.ID]; ok {
			b.ToRad = m.PresentRad
		} else {
			s.burst[m.ID] = &MotorMove{Name: name, FromRad: prev, ToRad: m.PresentRad}
		}
	}
	if len(s.burst) == 0 {
		s.mu.Unlock()
		return
	}
	// Every sample restarts the clock, so a hand guiding the head becomes one
	// event when it stops rather than one per sample.
	s.burstAt = time.Now()
	s.mu.Unlock()
	s.armFlush()
}

// armFlush keeps exactly one flush pending and lets it slide forward with each
// new sample, so a burst of any length produces one trigger.
func (s *Sense) armFlush() {
	s.mu.Lock()
	if s.flushing {
		s.mu.Unlock()
		return
	}
	s.flushing = true
	s.mu.Unlock()

	go func() {
		for {
			s.mu.Lock()
			wait := s.debounce - time.Since(s.burstAt)
			s.mu.Unlock()
			if wait > 0 {
				time.Sleep(wait)
				continue
			}
			s.mu.Lock()
			var moves []MotorMove
			for _, m := range s.burst {
				moves = append(moves, *m)
			}
			s.burst = map[byte]*MotorMove{}
			s.burstAt = time.Time{}
			s.flushing = false
			s.mu.Unlock()
			if len(moves) > 0 {
				s.push(Trigger{Reason: "touched", Motors: moves})
			}
			return
		}
	}()
}

// ExpectMove claims the command events a move is about to cause, so they are not
// read as a human taking over. Home and Sleep each emit two. The claim expires on
// its own: a move refused by a guard never emits an event, and a claim that
// outlived it would swallow the next real human move.
func (s *Sense) ExpectMove(kind string, n int) {
	s.mu.Lock()
	defer s.mu.Unlock()
	s.expected[kind] = &claim{n: n, until: time.Now().Add(3 * time.Second)}
}

func (s *Sense) onCommand(ce commandEvent) {
	s.mu.Lock()
	var ours bool
	if c := s.expected[ce.Kind]; c != nil {
		if time.Now().After(c.until) {
			delete(s.expected, ce.Kind)
		} else if c.n > 0 {
			ours = true
			if c.n--; c.n == 0 {
				delete(s.expected, ce.Kind)
			}
		}
	}
	if secs := ce.Duration; secs > 0 {
		// Outlast one vision poll so a settled frame becomes the baseline, not the move.
		tail := s.cfg.DiffEvery + settleQuiet
		if until := time.Now().Add(time.Duration(secs*float64(time.Second)) + tail); until.After(s.quiet) {
			s.quiet = until
		}
	}
	s.mu.Unlock()

	if ours {
		return
	}
	// A move the agent did not issue came from the web UI. That is a person
	// steering the robot, which is worth knowing about.
	s.push(Trigger{Reason: "human_control", Note: ce.Kind})
}

// QuietFor suppresses sensing while the robot is doing something the agent asked
// for. Called by the tool layer once a move is issued.
func (s *Sense) QuietFor(d time.Duration) {
	s.mu.Lock()
	defer s.mu.Unlock()
	if until := time.Now().Add(d); until.After(s.quiet) {
		s.quiet = until
	}
}

// idle wakes the model once a quiet spell has passed, so the robot can look
// around rather than only ever answering a stimulus.
func (s *Sense) idle(ctx context.Context) {
	t := time.NewTicker(5 * time.Second)
	defer t.Stop()
	for {
		select {
		case <-ctx.Done():
			return
		case <-t.C:
			s.mu.Lock()
			due := time.Since(s.lastWake) > s.cfg.IdleAfter
			s.mu.Unlock()
			if due {
				s.push(Trigger{Reason: "idle", Note: "nothing has happened for a while"})
			}
		}
	}
}
