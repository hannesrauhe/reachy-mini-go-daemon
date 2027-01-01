package api

import (
	"encoding/json"
	"fmt"
	"net/http"
	"strconv"
	"sync"
	"sync/atomic"
	"time"

	"github.com/hannesrauhe/goreachable/motors/robot"
)

// poller is the watcher's read path, kept out of Actuator so a bus-less daemon
// and the test fake simply never poll.
type poller interface {
	Poll(ids []byte) []robot.Sample
}

// watchDeadband is the smallest joint change worth an event. A limp joint has no
// servo loop, so at rest it is still; anything smaller is encoder noise.
const watchDeadband = 2

const (
	watchEvery = 50 * time.Millisecond
	watchQueue = 8 // a client that falls behind loses samples, never the bus
	watchBeat  = 15 * time.Second
)

// watchEvent is one event on the stream. body carries its own "t": a client
// that falls behind has samples dropped, so its receive time is not the moment
// the reading was taken.
type watchEvent struct {
	kind string
	body any
}

// stamp is unix seconds, server clock, so events line up with the daemon's log.
func stamp(t time.Time) float64 { return float64(t.UnixMilli()) / 1000 }

// watcher streams motor state to clients. It reads the bus only for motors the
// daemon is not driving, and only while at least one client is listening.
type watcher struct {
	poll poller
	busy atomic.Int32 // moves in flight, which hold the bus

	mu      sync.Mutex
	subs    map[chan watchEvent]struct{}
	limp    map[byte]bool
	last    map[byte]robot.Sample
	emitted map[byte]int32 // deadband baseline, advanced only when an event goes out
	running bool
}

func newWatcher(p poller) *watcher {
	w := &watcher{poll: p, subs: map[chan watchEvent]struct{}{},
		limp: map[byte]bool{}, last: map[byte]robot.Sample{}, emitted: map[byte]int32{}}
	// A bus whose torque state is unknown is a bus of limp motors.
	for _, m := range robot.Motors {
		w.limp[m.ID] = true
	}
	return w
}

// powered takes motors out of the polled set: while the daemon drives them, the
// goals it wrote are the truth about them.
func (w *watcher) powered(ids ...byte) {
	w.mu.Lock()
	defer w.mu.Unlock()
	for _, id := range ids {
		delete(w.limp, id)
	}
	w.fanLocked(watchEvent{kind: "torque", body: w.torqueBody(ids)})
}

// setLimp puts motors back under observation, where their encoders are the only
// evidence of where they are.
func (w *watcher) setLimp(ids ...byte) {
	w.mu.Lock()
	defer w.mu.Unlock()
	for _, id := range ids {
		w.limp[id] = true
	}
	w.fanLocked(watchEvent{kind: "torque", body: w.torqueBody(ids)})
}

// torqueBody reports the watcher's model of which of the given motors hold
// their position. A limp motor is polled, which is what makes it feel being
// touched; this model is what the daemon acts on, so it is what a client shows.
func (w *watcher) torqueBody(ids []byte) map[string]any {
	motors := make(map[string]bool, len(ids))
	for _, id := range ids {
		motors[strconv.Itoa(int(id))] = !w.limp[id]
	}
	return map[string]any{"t": stamp(time.Now()), "motors": motors}
}

// torqueAll is the model for every motor, sent when a client subscribes so it
// can render without waiting for the next change.
func (w *watcher) torqueAll() map[string]any {
	ids := make([]byte, 0, len(robot.Motors))
	for _, m := range robot.Motors {
		ids = append(ids, m.ID)
	}
	w.mu.Lock()
	defer w.mu.Unlock()
	return w.torqueBody(ids)
}

// command announces intent, which is what a client learns about a motor the
// watcher is not reading.
func (w *watcher) command(kind string, targets map[byte]float64, dur time.Duration) {
	w.mu.Lock()
	defer w.mu.Unlock()
	w.fanLocked(watchEvent{kind: "command", body: map[string]any{
		"t": stamp(time.Now()), "kind": kind, "targets": targets, "duration": dur.Seconds(),
	}})
}

func (w *watcher) subscribe() (chan watchEvent, func()) {
	ch := make(chan watchEvent, watchQueue)
	w.mu.Lock()
	w.subs[ch] = struct{}{}
	if !w.running && w.poll != nil {
		w.running = true
		go w.loop()
	}
	w.mu.Unlock()
	return ch, func() {
		w.mu.Lock()
		delete(w.subs, ch)
		close(ch)
		w.mu.Unlock()
	}
}

// loop polls the limp motors. It stands down entirely while a move holds the
// bus, and exits when the last client leaves.
func (w *watcher) loop() {
	t := time.NewTicker(watchEvery)
	defer t.Stop()
	for range t.C {
		w.mu.Lock()
		if len(w.subs) == 0 {
			w.running = false
			w.mu.Unlock()
			return
		}
		ids := w.limpIDs()
		w.mu.Unlock()
		if w.busy.Load() > 0 || len(ids) == 0 {
			continue
		}
		now := time.Now()
		w.merge(w.poll.Poll(ids), now)
	}
}

func (w *watcher) limpIDs() []byte {
	var ids []byte
	for _, m := range robot.Motors {
		if w.limp[m.ID] {
			ids = append(ids, m.ID)
		}
	}
	return ids
}

// baseline reads every motor once so a client can render without waiting for
// movement. Skipped during a move, which is when the bus is not to be shared.
func (w *watcher) baseline() any {
	if w.poll == nil || w.busy.Load() > 0 {
		return nil
	}
	now := time.Now()
	ids := make([]byte, 0, len(robot.Motors))
	for _, m := range robot.Motors {
		ids = append(ids, m.ID)
	}
	samples := w.poll.Poll(ids)
	w.mu.Lock()
	defer w.mu.Unlock()
	for _, s := range samples {
		w.last[s.ID] = s
		w.emitted[s.ID] = s.PresentTicks
	}
	return stateEvent(now, samples)
}

// stateEvent carries only the motors this reading measured. A motor the daemon
// drives is not polled, so reporting it would report a stale value as now.
func stateEvent(at time.Time, motors []robot.Sample) map[string]any {
	return map[string]any{"t": stamp(at), "motors": motors}
}

// merge emits the motors it measured when any of them has moved further than the
// deadband from the last one sent. The baseline advances only on emit, so a sag
// slower than the deadband accumulates until it crosses rather than hiding.
func (w *watcher) merge(samples []robot.Sample, at time.Time) {
	w.mu.Lock()
	defer w.mu.Unlock()
	for _, s := range samples {
		was, seen := w.last[s.ID]
		w.last[s.ID] = s
		if seen && s.Online == was.Online && abs32(s.PresentTicks-w.emitted[s.ID]) <= watchDeadband {
			continue
		}
		w.fanLocked(watchEvent{kind: "state", body: stateEvent(at, samples)})
		for _, m := range robot.Motors {
			w.emitted[m.ID] = w.last[m.ID].PresentTicks
		}
		return
	}
}

func (w *watcher) fanLocked(ev watchEvent) {
	for ch := range w.subs {
		select {
		case ch <- ev:
		default:
		}
	}
}

func (s *Server) handleWatch(w http.ResponseWriter, req *http.Request) {
	if s.robot == nil {
		http.Error(w, "no robot", http.StatusConflict)
		return
	}
	flusher, ok := w.(http.Flusher)
	if !ok {
		http.Error(w, "streaming unsupported", http.StatusInternalServerError)
		return
	}
	w.Header().Set("Content-Type", "text/event-stream")
	w.Header().Set("Cache-Control", "no-store")
	w.Header().Set("X-Accel-Buffering", "no")
	w.WriteHeader(http.StatusOK)

	events, release := s.watch.subscribe()
	defer release()

	if body := s.watch.baseline(); body != nil {
		sseEvent(w, "state", body)
	}
	sseEvent(w, "torque", s.watch.torqueAll())
	flusher.Flush()

	beat := time.NewTicker(watchBeat)
	defer beat.Stop()
	for {
		select {
		case <-req.Context().Done():
			return
		case ev := <-events:
			sseEvent(w, ev.kind, ev.body)
		case <-beat.C:
			fmt.Fprint(w, ":\n\n") // a comment, to prove the connection is alive
		}
		flusher.Flush()
	}
}

func sseEvent(w http.ResponseWriter, kind string, body any) {
	data, err := json.Marshal(body)
	if err != nil {
		return
	}
	fmt.Fprintf(w, "event: %s\ndata: %s\n\n", kind, data)
}
