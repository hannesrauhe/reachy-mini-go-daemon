package agent

import (
	"bufio"
	"bytes"
	"context"
	"encoding/json"
	"fmt"
	"image"
	"image/color"
	jpg "image/jpeg"
	"io"
	"log"
	"math"
	"net/http"
	"net/http/httptest"
	"os"
	"strings"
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

func TestMotionTriggerCarriesTheFramesItCompared(t *testing.T) {
	before, after := []byte("before-frame"), []byte("after-frame")
	trig := Trigger{Reason: "motion", Motion: &Motion{Change: 12.5, Before: before, After: after}}

	// The turn log prints this verbatim, so the frames must stay out of it.
	if s := trig.String(); strings.Contains(s, "before-frame") {
		t.Errorf("trigger JSON carries pixels: %s", s)
	}

	parts, ok := trig.parts().([]Part)
	if !ok || len(parts) != 3 {
		t.Fatalf("%+v, want a text part and two pictures", trig.parts())
	}
	if !strings.Contains(parts[0].Text, "before") {
		t.Errorf("text = %q", parts[0].Text)
	}
	for i, want := range [][]byte{before, after} {
		got, err := decodeDataURI(parts[i+1].ImageURL.URL)
		if err != nil {
			t.Fatalf("part %d: %v", i+1, err)
		}
		if !bytes.Equal(got, want) {
			t.Errorf("part %d = %q, want %q", i+1, got, want)
		}
	}

	if plain := (Trigger{Reason: "idle"}).parts(); plain != "What just happened: {\"reason\":\"idle\"}" {
		t.Errorf("a trigger with no frames became %+v", plain)
	}
}

func TestAntennaAnglesMatchTheUINamedPoses(t *testing.T) {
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
			if diff := abs(antennaRightRad(tc.upDeg) - tc.right); diff > 0.005 {
				t.Errorf("right = %v, want %v (off by %v)", antennaRightRad(tc.upDeg), tc.right, diff)
			}
			if diff := abs(antennaLeftRad(tc.upDeg) - tc.left); diff > 0.005 {
				t.Errorf("left = %v, want %v (off by %v)", antennaLeftRad(tc.upDeg), tc.left, diff)
			}
		})
	}
}

type daemonCall struct {
	path string
	body map[string]any
}

// daemonTools answers the paths the antenna tools post to and records the bodies,
// so the wire format is what gets asserted rather than a Go struct that could
// drift from it.
func daemonTools(t *testing.T, calls *[]daemonCall) *Tools {
	t.Helper()
	srv := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		var body map[string]any
		if err := json.NewDecoder(r.Body).Decode(&body); err != nil {
			t.Fatalf("decode %s: %v", r.URL.Path, err)
		}
		*calls = append(*calls, daemonCall{path: r.URL.Path, body: body})
		fmt.Fprint(w, `{"pose":{"left":0.1,"right":0.2}}`)
	}))
	t.Cleanup(srv.Close)
	return NewTools(NewClient(srv.URL), NewSense(nil, Config{}, testLogger()),
		NewNotices(time.Minute), NewNotices(time.Minute), nil, testLogger(), 640)
}

func TestAntennaSidesMoveIndependently(t *testing.T) {
	tick := 2 * math.Pi / 4096
	tests := []struct {
		name    string
		args    map[string]any
		wantKey []string
		left    float64
		right   float64
	}{
		{"left only", map[string]any{"left_deg": 20.0}, []string{"left"}, antennaLeftRad(20), 0},
		{"right only", map[string]any{"right_deg": 20.0}, []string{"right"}, 0, antennaRightRad(20)},
		{"both", map[string]any{"left_deg": 10.0, "right_deg": -30.0},
			[]string{"left", "right"}, antennaLeftRad(10), antennaRightRad(-30)},
		{"preset fills both", map[string]any{"preset": "waggle"},
			[]string{"left", "right"}, antennaLeftRad(44), antennaRightRad(44)},
		{"sides beat preset", map[string]any{"preset": "droop", "left_deg": 5.0},
			[]string{"left"}, antennaLeftRad(5), 0},
	}
	for _, tc := range tests {
		t.Run(tc.name, func(t *testing.T) {
			var calls []daemonCall
			if _, err := daemonTools(t, &calls).Run(t.Context(), "antenna_pose", tc.args); err != nil {
				t.Fatalf("run: %v", err)
			}
			if len(calls) != 1 || calls[0].path != "/antennas" {
				t.Fatalf("calls: %+v", calls)
			}
			got := calls[0].body
			if len(got) != len(tc.wantKey) {
				t.Fatalf("body %v, want only %v", got, tc.wantKey)
			}
			for _, k := range tc.wantKey {
				rad, ok := got[k].(float64)
				if !ok {
					t.Fatalf("%s missing from %v", k, got)
				}
				want := tc.left
				if k == "right" {
					want = tc.right
				}
				if abs(rad-want) > tick {
					t.Errorf("%s = %v, want %v", k, rad, want)
				}
			}
		})
	}
}

// The bug this guards: the tool takes up-degrees but the daemon answers mirrored
// motor radians, so asking +45 on the left and being told -34.9 read to the model
// as an inverted sign. What it asks for and what it is told back must be one
// number. The fake echoes the goal it was given, as the daemon's pose report does
// once the antenna arrives.
func TestAntennaReplyReadsBackTheAngleAskedFor(t *testing.T) {
	srv := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		var body map[string]any
		json.NewDecoder(r.Body).Decode(&body)
		fmt.Fprintf(w, `{"pose":{"left":%v,"right":%v}}`, body["left"], body["right"])
	}))
	t.Cleanup(srv.Close)
	tools := NewTools(NewClient(srv.URL), NewSense(nil, Config{}, testLogger()),
		NewNotices(time.Minute), NewNotices(time.Minute), nil, testLogger(), 640)

	res, err := tools.Run(t.Context(), "antenna_pose",
		map[string]any{"left_deg": 45.0, "right_deg": -30.0})
	if err != nil {
		t.Fatalf("run: %v", err)
	}
	var out struct {
		Antennas map[string]float64 `json:"antennas"`
	}
	if err := json.Unmarshal([]byte(res.Text), &out); err != nil {
		t.Fatalf("reply is not json: %s", res.Text)
	}
	if got := out.Antennas["left_deg"]; abs(got-45) > 0.1 {
		t.Errorf("asked 45, told %v", got)
	}
	if got := out.Antennas["right_deg"]; abs(got+30) > 0.1 {
		t.Errorf("asked -30, told %v", got)
	}
}

// get_state is the other place the model reads an antenna, so it has to speak the
// same unit as the tool that moves it.
func TestStateReportsAntennasInUpDegrees(t *testing.T) {
	left, right := antennaLeftRad(45), antennaRightRad(45)
	srv := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		fmt.Fprintf(w, `[{"name":"left_antenna","present_rad":%v,"torque_on":true,"online":true},`+
			`{"name":"right_antenna","present_rad":%v,"torque_on":true,"online":true}]`, left, right)
	}))
	t.Cleanup(srv.Close)
	tools := NewTools(NewClient(srv.URL), NewSense(nil, Config{}, testLogger()),
		NewNotices(time.Minute), NewNotices(time.Minute), nil, testLogger(), 640)

	res, err := tools.Run(t.Context(), "get_state", nil)
	if err != nil {
		t.Fatalf("run: %v", err)
	}
	var out struct {
		Motors []struct {
			Name string  `json:"name"`
			Deg  float64 `json:"deg"`
		} `json:"motors"`
	}
	if err := json.Unmarshal([]byte(res.Text), &out); err != nil {
		t.Fatalf("state is not json: %s", res.Text)
	}
	if len(out.Motors) != 2 {
		t.Fatalf("motors: %s", res.Text)
	}
	for _, m := range out.Motors {
		if abs(m.Deg-45) > 0.1 {
			t.Errorf("%s reads %v, want 45", m.Name, m.Deg)
		}
	}
}

func TestAntennaPoseNeedsAnAngle(t *testing.T) {
	var calls []daemonCall
	res, err := daemonTools(t, &calls).Run(t.Context(), "antenna_pose", map[string]any{"preset": "nope"})
	if err != nil {
		t.Fatalf("run: %v", err)
	}
	if !strings.Contains(res.Text, "left_deg") {
		t.Errorf("refusal does not name the angles: %s", res.Text)
	}
	if len(calls) != 0 {
		t.Errorf("a refused call reached the daemon: %+v", calls)
	}
}

func TestAntennaTorquePassesBothSidesThrough(t *testing.T) {
	var calls []daemonCall
	if _, err := daemonTools(t, &calls).Run(t.Context(), "antenna_torque",
		map[string]any{"left": false, "right": true}); err != nil {
		t.Fatalf("run: %v", err)
	}
	if len(calls) != 1 || calls[0].path != "/antennas/torque" {
		t.Fatalf("calls: %+v", calls)
	}
	if calls[0].body["left"] != false || calls[0].body["right"] != true {
		t.Errorf("sides did not reach the daemon: %v", calls[0].body)
	}
}

func TestAntennaTorqueNeedsASide(t *testing.T) {
	var calls []daemonCall
	res, err := daemonTools(t, &calls).Run(t.Context(), "antenna_torque", map[string]any{})
	if err != nil {
		t.Fatalf("run: %v", err)
	}
	if !strings.Contains(res.Text, "left") {
		t.Errorf("refusal does not name the sides: %s", res.Text)
	}
	if len(calls) != 0 {
		t.Errorf("a refused call reached the daemon: %+v", calls)
	}
}

// A turn that runs out of time gets one wind-down round instead of a hard cut, so
// it ends with a line. The model here never stops asking for tools on its own.
func TestTurnBudgetWindsDownInsteadOfCutting(t *testing.T) {
	const budget = 20 * time.Millisecond
	var trips int
	srv := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		switch r.URL.Path {
		case "/v1/chat/completions":
			trips++
			raw, _ := io.ReadAll(r.Body)
			if strings.Contains(string(raw), "time you had") {
				fmt.Fprint(w, `{"choices":[{"message":{"content":"someone moved"}}]}`)
				return
			}
			// Oversleeping the budget here is what makes the expiry certain
			// rather than a race: round 0 cannot finish before it passes.
			time.Sleep(4 * budget)
			fmt.Fprint(w, `{"choices":[{"finish_reason":"tool_calls","message":{`+
				`"tool_calls":[{"id":"c","function":{"name":"clock","arguments":"{}"}}]}}]}`)
		default:
			fmt.Fprint(w, `{"motors":[]}`)
		}
	}))
	t.Cleanup(srv.Close)

	cfg := Config{LLMBase: srv.URL + "/v1", LLMModel: "test", LogDir: t.TempDir(),
		MaxToolCalls: 24, TurnBudget: budget, MemorySlots: 4}
	a := New(cfg, testLogger())
	if err := a.runTurn(t.Context(), Trigger{Reason: "test"}); err != nil {
		t.Fatalf("runTurn: %v", err)
	}
	// Round 0 always runs; the budget then expires, and the wind-down round is
	// the last request. Anything past that means the budget did not bind.
	if trips != 2 {
		t.Errorf("%d model calls, want the budget to cut the turn after one", trips)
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

// The screen and the voice are the same slot type naming their events apart, so one
// page can follow both at once.
func TestStreamNamesItsEvent(t *testing.T) {
	for _, event := range []string{"notice", "speech"} {
		t.Run(event, func(t *testing.T) {
			n := NewNotices(time.Minute)
			if !n.Set("hello", "ok") {
				t.Fatal("first message was refused")
			}
			srv := httptest.NewServer(n.Stream(event))
			t.Cleanup(srv.Close)

			ctx, cancel := context.WithTimeout(t.Context(), 5*time.Second)
			defer cancel()
			req, err := http.NewRequestWithContext(ctx, http.MethodGet, srv.URL, nil)
			if err != nil {
				t.Fatalf("request: %v", err)
			}
			res, err := http.DefaultClient.Do(req)
			if err != nil {
				t.Fatalf("get: %v", err)
			}
			defer res.Body.Close()

			// The line a channel already holds arrives the moment a client connects.
			r := bufio.NewReader(res.Body)
			var got strings.Builder
			for range 3 {
				line, err := r.ReadString('\n')
				if err != nil {
					t.Fatalf("read: %v", err)
				}
				got.WriteString(line)
			}
			if !strings.HasPrefix(got.String(), "event: "+event+"\n") {
				t.Errorf("framing: %q", got.String())
			}
			if !strings.Contains(got.String(), "hello") {
				t.Errorf("the held message did not arrive: %q", got.String())
			}
		})
	}
}

// The screen and the voice are separate slots, so an observation and a greeting
// about the same event both land, and one channel's pacing cannot silence the other.
func TestObserveAndSayHaveTheirOwnPacing(t *testing.T) {
	tools := NewTools(nil, nil, NewNotices(time.Minute), NewNotices(time.Minute),
		nil, testLogger(), 640)
	run := func(name string, args map[string]any) string {
		res, err := tools.Run(t.Context(), name, args)
		if err != nil {
			t.Fatalf("%s: %v", name, err)
		}
		return res.Text
	}

	if got := run("observe", map[string]any{"text": "someone in blue"}); !strings.Contains(got, `"shown":true`) {
		t.Errorf("first observe: %s", got)
	}
	if got := run("say", map[string]any{"text": "hello there"}); !strings.Contains(got, `"shown":true`) {
		t.Errorf("say blocked by the observation: %s", got)
	}
	if got := run("observe", map[string]any{"text": "again"}); !strings.Contains(got, `"shown":false`) {
		t.Errorf("second observe inside the gap was shown: %s", got)
	}
	if got := run("say", map[string]any{"text": "and again"}); !strings.Contains(got, `"shown":false`) {
		t.Errorf("second say inside the gap was shown: %s", got)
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
