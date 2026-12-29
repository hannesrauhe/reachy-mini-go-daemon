package agent

import (
	"bytes"
	"context"
	"image"
	"image/color"
	jpg "image/jpeg"
	"log"
	"net/http"
	"net/http/httptest"
	"os"
	"testing"
	"time"
)

func testLogger() *log.Logger { return log.New(os.Stderr, "test: ", 0) }

func flatJPEG(t *testing.T, w, h int, c color.RGBA, patch func(*image.RGBA)) []byte {
	t.Helper()
	img := image.NewRGBA(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			img.Set(x, y, c)
		}
	}
	if patch != nil {
		patch(img)
	}
	var buf bytes.Buffer
	if err := jpg.Encode(&buf, img, &jpg.Options{Quality: 85}); err != nil {
		t.Fatalf("encode: %v", err)
	}
	return buf.Bytes()
}

func TestThumbnailChangeSeparatesStillFromMoved(t *testing.T) {
	// The threshold only means something if two identical frames land far below it
	// and a real change lands far above, so both ends are asserted.
	base := color.RGBA{40, 60, 80, 255}
	a, err := thumbnail(flatJPEG(t, 160, 90, base, nil))
	if err != nil {
		t.Fatalf("thumbnail: %v", err)
	}
	b, err := thumbnail(flatJPEG(t, 160, 90, base, nil))
	if err != nil {
		t.Fatalf("thumbnail: %v", err)
	}
	if d := a.change(b); d > 1 {
		t.Errorf("identical frames differ by %v, want ~0", d)
	}

	block := flatJPEG(t, 160, 90, base, func(img *image.RGBA) {
		for y := 20; y < 70; y++ {
			for x := 90; x < 150; x++ {
				img.Set(x, y, color.RGBA{250, 250, 250, 255})
			}
		}
	})
	c, err := thumbnail(block)
	if err != nil {
		t.Fatalf("thumbnail: %v", err)
	}
	if d := a.change(c); d < 10 {
		t.Errorf("a white block appearing changed only %v, want well above threshold", d)
	}
}

func TestAntennaRadMatchesTheUINamedPoses(t *testing.T) {
	// The presets in ui/index.html are the ground truth for the mirror: up is what
	// /home parks, droop is what /sleep parks, waggle is both tilted the same
	// physical way. If the sign convention drifts, these fail together.
	tests := []struct {
		name        string
		upDeg       float64
		right, left float64
	}{
		{"up", 0, -0.1745, 0.1745},
		{"droop", droopDeg, -3.05, 3.05},
		{"waggle", 44, 0.5931, -0.5931},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			left, right := antennaRad(tc.upDeg)
			if diff := abs(right - tc.right); diff > 0.005 {
				t.Errorf("right = %v, want %v (off by %v)", right, tc.right, diff)
			}
			if diff := abs(left - tc.left); diff > 0.005 {
				t.Errorf("left = %v, want %v (off by %v)", left, tc.left, diff)
			}
		})
	}
}

func TestNoticesPacesAndClamps(t *testing.T) {
	n := NewNotices(time.Minute)
	if !n.Set("first", "ok") {
		t.Fatal("first message was refused")
	}
	if n.Set("second", "warn") {
		t.Error("a second message inside the gap was shown")
	}
	if got := n.Latest().Text; got != "first" {
		t.Errorf("latest = %q, want the first message", got)
	}

	n.Set("", "ok")
	if got := n.Latest().Text; got != "first" {
		t.Errorf("empty text replaced the message: %q", got)
	}

	long := ""
	for len(long) < noticeMax+50 {
		long += "abcdefghij"
	}
	n2 := NewNotices(0)
	n2.Set(long, "nonsense-tone")
	if got := n2.Latest(); len(got.Text) > noticeMax || got.Tone != "ok" {
		t.Errorf("got len %d tone %q, want a clamped length and a known tone", len(got.Text), got.Tone)
	}
}

func TestCompactKeepsSmallBodiesWhole(t *testing.T) {
	small := Reply{Status: 409, Raw: []byte(`{"error":"leg swing"}`)}
	if got := compact(small); got != `{"error":"leg swing"}` {
		t.Errorf("compact = %s, want the body untouched", got)
	}

	big := Reply{Status: 423, Raw: bytes.Repeat([]byte("m"), 5000)}
	got := compact(big)
	if len(got) > 1500 {
		t.Errorf("a 5000 byte body compacted to %d bytes", len(got))
	}
	if !bytes.Contains([]byte(got), []byte(`"truncated":true`)) {
		t.Errorf("truncation is not marked: %s", clip(got, 80))
	}
}

func TestWatchParsesTheDaemonsFraming(t *testing.T) {
	// The exact bytes internal/api writes: event/data pairs separated by a blank
	// line, plus a ':' heartbeat that must not reach the handler as an event.
	const stream = "event: state\ndata: {\"t\":1,\"motors\":[{\"id\":17,\"present_rad\":0.5," +
		"\"online\":true,\"name\":\"right_antenna\"}]}\n\n" +
		":\n\n" +
		"event: command\ndata: {\"t\":2,\"kind\":\"antennas\",\"targets\":{\"18\":0.5},\"duration\":2}\n\n"

	srv := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "text/event-stream")
		_, _ = w.Write([]byte(stream))
		w.(http.Flusher).Flush()
		// Hold the connection open like the daemon does; a handler that returns
		// here truncates the body the client is still reading.
		<-r.Context().Done()
	}))
	defer srv.Close()

	ctx, cancel := context.WithTimeout(context.Background(), 2*time.Second)
	defer cancel()

	got := make(chan Event, 4)
	client := NewClient(srv.URL)
	done := make(chan struct{})
	go func() {
		client.watchOnce(ctx, func(ev Event) { got <- ev })
		close(done)
	}()

	var kinds []string
	timeout := time.After(2 * time.Second)
	for len(kinds) < 2 {
		select {
		case ev := <-got:
			kinds = append(kinds, ev.Kind)
		case <-done:
			t.Fatalf("stream ended after %d events, want 2", len(kinds))
		case <-timeout:
			t.Fatal("timed out waiting for events")
		}
	}
	if kinds[0] != "state" || kinds[1] != "command" {
		t.Errorf("kinds = %v, want [state command]", kinds)
	}
}

func TestTouchedBurstBecomesOneTrigger(t *testing.T) {
	s := NewSense(NewClient("http://unused"), Config{}, testLogger())
	s.debounce = 30 * time.Millisecond

	// The first reading is a baseline; only movement after it is a change.
	s.onState(stateEvent{Motors: []stateMotor{{ID: 17, Name: "right_antenna", Online: true, PresentRad: 0}}})
	for _, rad := range []float64{0.1, 0.3, 0.6, 0.9} {
		s.onState(stateEvent{Motors: []stateMotor{{ID: 17, Name: "right_antenna", Online: true, PresentRad: rad}}})
	}

	ctx, cancel := context.WithTimeout(context.Background(), 2*time.Second)
	defer cancel()
	trigger, ok := s.Next(ctx)
	if !ok {
		t.Fatal("no trigger arrived")
	}
	if trigger.Reason != "touched" {
		t.Errorf("reason = %q, want touched", trigger.Reason)
	}
	if len(trigger.Motors) != 1 {
		t.Fatalf("%d motors in the trigger, want the burst coalesced to 1", len(trigger.Motors))
	}
	m := trigger.Motors[0]
	if m.Name != "right_antenna" || m.FromRad != 0 || m.ToRad != 0.9 {
		t.Errorf("got %+v, want right_antenna from 0 to 0.9", m)
	}

	// The slot must be free again: a trigger that strands is worse than no trigger.
	s.onState(stateEvent{Motors: []stateMotor{{ID: 18, Name: "left_antenna", Online: true, PresentRad: 0}}})
	s.onState(stateEvent{Motors: []stateMotor{{ID: 18, Name: "left_antenna", Online: true, PresentRad: 0.5}}})
	if second, ok := s.Next(ctx); !ok || second.Reason != "touched" {
		t.Errorf("second burst produced no trigger: %+v %v", second, ok)
	}
}

func TestQuietWindowHidesTheAgentsOwnMove(t *testing.T) {
	s := NewSense(NewClient("http://unused"), Config{}, testLogger())
	s.debounce = 20 * time.Millisecond
	s.onState(stateEvent{Motors: []stateMotor{{ID: 17, Online: true, PresentRad: 0}}})

	s.QuietFor(60 * time.Millisecond)
	// The move itself: readings advance but must not become a touch event.
	s.onState(stateEvent{Motors: []stateMotor{{ID: 17, Online: true, PresentRad: 0.8}}})

	select {
	case trig := <-s.out:
		t.Fatalf("the agent's own move surfaced as %s", trig.Reason)
	case <-time.After(20 * time.Millisecond):
	}

	// Once quiet expires, the same position is reported again. If the suppressed
	// reading had not become the baseline, this compares against 0 and the agent's
	// own move resurfaces as a touch.
	time.Sleep(60 * time.Millisecond)
	s.onState(stateEvent{Motors: []stateMotor{{ID: 17, Online: true, PresentRad: 0.8}}})
	select {
	case trig := <-s.out:
		t.Fatalf("a suppressed reading resurfaced as %+v", trig)
	case <-time.After(80 * time.Millisecond):
	}
}

func TestForeignCommandIsHumanControl(t *testing.T) {
	s := NewSense(NewClient("http://unused"), Config{}, testLogger())

	s.ExpectMove("head/moveby", 1)
	s.onCommand(commandEvent{Kind: "head/moveby", Duration: 1})
	select {
	case trig := <-s.out:
		t.Fatalf("the agent's own move was read as a human: %s", trig.Reason)
	default:
	}

	// The claim is spent, so the next one of the same kind is somebody else.
	s.onCommand(commandEvent{Kind: "head/moveby", Duration: 1})
	trig, ok := s.Next(context.Background())
	if !ok || trig.Reason != "human_control" {
		t.Errorf("got %+v, want human_control", trig)
	}
}

func TestClaimExpiresSoARefusedMoveCannotSwallowAHuman(t *testing.T) {
	s := NewSense(NewClient("http://unused"), Config{}, testLogger())
	s.ExpectMove("home", 2) // claimed, but the guard refuses the move: no events come

	// A human presses Home after the claim's window. It must not be absorbed.
	s.mu.Lock()
	s.expected["home"] = &claim{n: 2, until: time.Now().Add(-time.Second)}
	s.mu.Unlock()

	s.onCommand(commandEvent{Kind: "home", Duration: 1})
	trig, ok := s.Next(context.Background())
	if !ok || trig.Reason != "human_control" {
		t.Errorf("got %+v, want the stale claim to have expired", trig)
	}
}

func TestHomeClaimsBothCommandEvents(t *testing.T) {
	s := NewSense(NewClient("http://unused"), Config{}, testLogger())
	s.ExpectMove("home", 2)
	s.onCommand(commandEvent{Kind: "home", Duration: 2})
	s.onCommand(commandEvent{Kind: "home", Duration: 2})
	select {
	case trig := <-s.out:
		t.Fatalf("Home's antenna event was read as a human: %s", trig.Reason)
	default:
	}
}

func TestSenseNextReturnsOnContextEnd(t *testing.T) {
	s := NewSense(NewClient("http://unused"), Config{}, testLogger())
	ctx, cancel := context.WithCancel(context.Background())
	cancel()
	if _, ok := s.Next(ctx); ok {
		t.Error("Next returned a trigger after the context was cancelled")
	}
}
