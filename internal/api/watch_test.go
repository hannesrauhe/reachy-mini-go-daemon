package api

import (
	"bufio"
	"encoding/json"
	"net/http"
	"net/http/httptest"
	"strings"
	"sync"
	"testing"
	"time"

	"github.com/hannesrauhe/goreachable/motors/robot"
)

// watchFake answers Poll as well as the Actuator calls, and records who was
// asked for so the polled set itself can be asserted.
type watchFake struct {
	fake
	mu        sync.Mutex
	polled    [][]byte
	positions map[byte]int32
}

func (f *watchFake) Poll(ids []byte) []robot.Sample {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.polled = append(f.polled, ids)
	out := make([]robot.Sample, 0, len(ids))
	for _, id := range ids {
		name, _ := robot.MotorName(id)
		p := f.positions[id]
		out = append(out, robot.Sample{
			Name: name, ID: id, Online: true,
			PresentTicks: p, PresentRad: robot.TicksToRad(p),
		})
	}
	return out
}

func (f *watchFake) move(id byte, ticks int32) {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.positions[id] = ticks
}

func (f *watchFake) pollIDs() [][]byte {
	f.mu.Lock()
	defer f.mu.Unlock()
	return append([][]byte{}, f.polled...)
}

func (f *watchFake) pollCount() int {
	f.mu.Lock()
	defer f.mu.Unlock()
	return len(f.polled)
}

// stream reads a /watch response one event at a time. The parsing goroutine
// owns the reader for the stream's whole life.
type stream struct {
	events chan frame
}

// frame is one SSE event as it arrives on the wire.
type frame struct {
	kind string
	data string
}

func watch(t *testing.T, srv *httptest.Server) (*http.Response, *stream) {
	t.Helper()
	resp, err := http.Get(srv.URL + "/watch")
	if err != nil {
		t.Fatal(err)
	}
	if resp.StatusCode != http.StatusOK {
		t.Fatalf("watch: %d", resp.StatusCode)
	}
	if ct := resp.Header.Get("Content-Type"); ct != "text/event-stream" {
		t.Fatalf("watch content type: %q", ct)
	}
	s := &stream{events: make(chan frame, 64)}
	go func(r *bufio.Reader) {
		var ev frame
		for {
			line, err := r.ReadString('\n')
			if err != nil {
				close(s.events)
				return
			}
			line = strings.TrimSuffix(line, "\n")
			switch {
			case line == "":
				if ev.kind != "" {
					s.events <- ev
					ev = frame{}
				}
			case strings.HasPrefix(line, ":"): // heartbeat
			case strings.HasPrefix(line, "event: "):
				ev.kind = line[len("event: "):]
			case strings.HasPrefix(line, "data: "):
				ev.data = line[len("data: "):]
			}
		}
	}(bufio.NewReader(resp.Body))
	return resp, s
}

func (s *stream) next(t *testing.T) frame {
	t.Helper()
	select {
	case ev, ok := <-s.events:
		if !ok {
			t.Fatal("stream closed")
		}
		return ev
	case <-time.After(2 * time.Second):
		t.Fatal("no event within 2s")
		return frame{}
	}
}

// nextKind returns the next event of the given kind. Torque events are
// skipped: every move powers what it drives, so they arrive beside the
// command events these tests read.
func (s *stream) nextKind(t *testing.T, kind string) frame {
	t.Helper()
	for {
		ev := s.next(t)
		if ev.kind == kind {
			return ev
		}
		if ev.kind != "torque" {
			t.Fatalf("event before %s: %q", kind, ev.kind)
		}
	}
}

// quiet reports whether any event arrives within d.
func (s *stream) quiet(d time.Duration) bool {
	select {
	case <-s.events:
		return false
	case <-time.After(d):
		return true
	}
}

// state decodes a state event's motors.
func state(t *testing.T, ev frame) []robot.Sample {
	t.Helper()
	var snap struct {
		T      float64        `json:"t"`
		Motors []robot.Sample `json:"motors"`
	}
	if err := json.Unmarshal([]byte(ev.data), &snap); err != nil {
		t.Fatal(err)
	}
	return snap.Motors
}

// TestWatchSubscribeAndMove walks one client through the whole event sequence:
// the baseline read on subscribe, the command a move reports from its own
// goals, and the driven motor dropping out of both the polls and the state
// events so it can never arrive stale.
func TestWatchSubscribeAndMove(t *testing.T) {
	f := &watchFake{
		fake:      fake{present: map[byte]int32{rightAntenna: 2000, leftAntenna: 2000}},
		positions: map[byte]int32{rightAntenna: 2000, leftAntenna: 2000},
	}
	srv := newTestServer(f)
	defer srv.Close()

	resp, s := watch(t, srv)
	defer resp.Body.Close()

	ev := s.next(t)
	if ev.kind != "state" {
		t.Fatalf("first event: %q", ev.kind)
	}
	var snap struct {
		T      float64        `json:"t"`
		Motors []robot.Sample `json:"motors"`
	}
	if err := json.Unmarshal([]byte(ev.data), &snap); err != nil {
		t.Fatal(err)
	}
	if age := time.Since(time.UnixMilli(int64(snap.T * 1000))); age < 0 || age > 2*time.Second {
		t.Fatalf("event stamp is not now: %v (%v old)", snap.T, age)
	}
	motors := snap.Motors
	if len(motors) != len(robot.Motors) {
		t.Fatalf("baseline has %d motors, want all %d", len(motors), len(robot.Motors))
	}
	for _, m := range motors {
		if m.ID == rightAntenna && m.PresentTicks != 2000 {
			t.Fatalf("snapshot antenna: %+v", m)
		}
	}

	if code, body := do(t, srv, "POST", "/antennas", `{"left":0.5}`); code != http.StatusOK {
		t.Fatalf("antennas: %d %s", code, body)
	}
	cmd := s.nextKind(t, "command")
	var move struct {
		T       float64            `json:"t"`
		Kind    string             `json:"kind"`
		Targets map[string]float64 `json:"targets"`
	}
	if err := json.Unmarshal([]byte(cmd.data), &move); err != nil {
		t.Fatal(err)
	}
	if move.T <= 0 {
		t.Fatalf("command event has no stamp: %s", cmd.data)
	}
	if move.Kind != "antennas" {
		t.Fatalf("command kind: %q", move.Kind)
	}
	if got := move.Targets["18"]; got < 0.49 || got > 0.51 {
		t.Fatalf("commanded left: %v", got)
	}

	// The commanded antenna is driven, so its goal is the truth and it must not be
	// polled; the untouched one stays under observation.
	time.Sleep(3 * watchEvery)
	mark := f.pollCount()
	time.Sleep(3 * watchEvery)
	polls := f.pollIDs()[mark:]
	if len(polls) == 0 {
		t.Fatal("no polls after the command")
	}
	for _, ids := range polls {
		for _, id := range ids {
			if id == leftAntenna {
				t.Fatalf("polled a driven motor: %v", ids)
			}
		}
	}

	// A state event names only what it measured, so the driven motor cannot
	// arrive as a stale reading that looks current.
	f.move(rightAntenna, 2100)
	ev = s.nextKind(t, "state")
	for _, m := range state(t, ev) {
		if m.ID == leftAntenna {
			t.Fatalf("event reported the driven motor: %s", ev.data)
		}
	}
}

// TestWatchTorque covers the limp model reaching the client: once for every
// motor on subscribe, then for the motors a torque change touched. Powering one
// antenna must not stop the other being polled, or a person pushing the limp one
// goes unnoticed.
func TestWatchTorque(t *testing.T) {
	f := &watchFake{positions: map[byte]int32{rightAntenna: 2000, leftAntenna: 2000}}
	srv := newTestServer(f)
	defer srv.Close()

	resp, s := watch(t, srv)
	defer resp.Body.Close()
	s.next(t) // baseline state

	ev := s.next(t)
	if ev.kind != "torque" {
		t.Fatalf("second event: %q", ev.kind)
	}
	var sub struct {
		Motors map[string]bool `json:"motors"`
	}
	if err := json.Unmarshal([]byte(ev.data), &sub); err != nil {
		t.Fatal(err)
	}
	if len(sub.Motors) != len(robot.Motors) {
		t.Fatalf("subscribe torque covers %d motors, want all %d", len(sub.Motors), len(robot.Motors))
	}
	for _, on := range sub.Motors {
		if on {
			t.Fatal("an unknown torque state starts limp")
		}
	}

	if code, body := do(t, srv, "POST", "/antennas/torque", `{"right":true}`); code != http.StatusOK {
		t.Fatalf("torque: %d %s", code, body)
	}
	ev = s.next(t)
	if ev.kind != "torque" {
		t.Fatalf("event after torque change: %q", ev.kind)
	}
	var change struct {
		Motors map[string]bool `json:"motors"`
	}
	if err := json.Unmarshal([]byte(ev.data), &change); err != nil {
		t.Fatal(err)
	}
	if !change.Motors["17"] {
		t.Fatalf("right antenna not reported powered: %s", ev.data)
	}
	if _, named := change.Motors["18"]; named {
		t.Fatalf("untouched antenna reported: %s", ev.data)
	}

	// The limp left antenna is still watched: a push there reaches the client, and
	// the powered right one is absent rather than reported stale.
	time.Sleep(3 * watchEvery)
	f.move(leftAntenna, 2000+4*watchDeadband)
	ev = s.nextKind(t, "state")
	for _, m := range state(t, ev) {
		if m.ID == rightAntenna {
			t.Fatalf("powered antenna was reported as moved: %s", ev.data)
		}
	}
}

// Polling stops when the last client leaves and does not run before the first
// one arrives.
func TestWatchIdleWithoutReaders(t *testing.T) {
	f := &watchFake{positions: map[byte]int32{}}
	srv := newTestServer(f)
	defer srv.Close()

	time.Sleep(3 * watchEvery)
	if n := f.pollCount(); n != 0 {
		t.Fatalf("%d polls with no reader", n)
	}

	resp, _ := watch(t, srv)
	time.Sleep(3 * watchEvery)
	if f.pollCount() == 0 {
		t.Fatal("no polls while a reader is attached")
	}
	resp.Body.Close()

	time.Sleep(3 * watchEvery) // the loop notices the empty set on its next tick
	settled := f.pollCount()
	time.Sleep(4 * watchEvery)
	if n := f.pollCount(); n != settled {
		t.Fatalf("%d polls after the reader left (was %d)", n, settled)
	}
}

// A limp joint drifting past the deadband reaches the client; drift within it
// does not.
func TestWatchLimpDrift(t *testing.T) {
	f := &watchFake{positions: map[byte]int32{bodyID: 2000}}
	srv := newTestServer(f)
	defer srv.Close()

	resp, s := watch(t, srv)
	defer resp.Body.Close()
	s.next(t)               // baseline
	s.nextKind(t, "torque") // the subscribe torque report, not a drift

	f.move(bodyID, 2000+watchDeadband)
	if !s.quiet(3 * watchEvery) {
		t.Fatalf("drift of %d ticks emitted, want at or below deadband", watchDeadband)
	}

	f.move(bodyID, 2000+4*watchDeadband)
	if ev := s.next(t); ev.kind != "state" {
		t.Fatalf("event after drift: %q", ev.kind)
	}
}

// The poller stands down for the whole bus while a move holds it.
func TestWatchBusyDuringMove(t *testing.T) {
	f := &watchFake{
		fake: fake{
			present:     map[byte]int32{},
			headPresent: [7]float64{0, 0.6, -0.6, 0.6, -0.6, 0.6, -0.6},
			block:       make(chan struct{}),
			started:     make(chan struct{}),
		},
		positions: map[byte]int32{},
	}
	s := New(f, DefaultConfig())
	srv := httptest.NewServer(s.Handler())
	defer srv.Close()

	resp, _ := watch(t, srv)
	defer resp.Body.Close()

	go func() {
		http.Post(srv.URL+"/head", "application/json", strings.NewReader(`{"pitch":0.1}`))
	}()
	<-f.started // the glide is in flight, holding the move lock

	before := f.pollCount()
	time.Sleep(4 * watchEvery)
	if n := f.pollCount(); n != before {
		t.Fatalf("%d polls during a move (was %d)", n, before)
	}
	if got := s.watch.busy.Load(); got != 1 {
		t.Fatalf("busy during move: %d", got)
	}
	close(f.block)
}
