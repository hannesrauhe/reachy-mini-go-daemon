package api

import (
	"encoding/json"
	"math"
	"net/http"
	"net/http/httptest"
	"os"
	"strings"
	"testing"
	"time"

	"github.com/hannesrauhe/goreachable/internal/cam"
	"github.com/hannesrauhe/goreachable/motors/kin"
	"github.com/hannesrauhe/goreachable/motors/robot"
)

type fake struct {
	moved           []move
	torqued         []torqueCmd
	settledAt       int32
	present         map[byte]int32
	headPresent     [7]float64
	headMoved       [][7]float64
	headInterp      time.Duration
	headResidual    int32
	headResidualSeq []int32
	block           chan struct{} // when set, HeadMove waits for a send
	started         chan struct{} // signals that a blocked move has begun
}

type move struct {
	id  byte
	rad float64
	vel uint32
}

type torqueCmd struct {
	id byte
	on bool
}

func (f *fake) Scan() []robot.State {
	return []robot.State{{Name: "right_antenna", ID: 17, Online: true}}
}

func (f *fake) SetTorque(id byte, on bool) error {
	f.torqued = append(f.torqued, torqueCmd{id, on})
	return nil
}

func (f *fake) HeadPresent() ([7]float64, error) { return f.headPresent, nil }

// PresentPosition reports the last commanded goal for a motor that has been
// moved, so a post-move read reflects arrival the way the real bus would.
func (f *fake) PresentPosition(id byte) (int32, error) {
	for i := len(f.moved) - 1; i >= 0; i-- {
		if f.moved[i].id == id {
			return robot.RadToTicks(f.moved[i].rad), nil
		}
	}
	return f.present[id], nil
}

func (f *fake) HeadMove(pose kin.Mat4, bodyYaw float64, duration time.Duration) ([7]float64, []robot.Nudge, error) {
	k, err := kin.New()
	if err != nil {
		return [7]float64{}, nil, err
	}
	q, err := k.IKSafe(pose, bodyYaw, robot.MaxRelYaw, robot.MaxBodyYaw)
	if err != nil {
		return [7]float64{}, nil, err
	}
	f.headMoved = append(f.headMoved, q)
	f.headInterp = duration
	if f.block != nil {
		if f.started != nil {
			f.started <- struct{}{}
		}
		<-f.block
	}
	return q, nil, nil
}

func (f *fake) SleepMove(duration time.Duration) ([7]float64, []robot.Nudge, error) {
	f.headMoved = append(f.headMoved, robot.SleepJoints)
	f.headInterp = duration
	return robot.SleepJoints, nil, nil
}

func (f *fake) HeadResidual(q [7]float64) (int32, error) {
	if len(f.headResidualSeq) > 0 {
		r := f.headResidualSeq[0]
		f.headResidualSeq = f.headResidualSeq[1:]
		return r, nil
	}
	return f.headResidual, nil
}

func (f *fake) MoveRad(id byte, rad float64, duration time.Duration) (time.Duration, error) {
	present := f.present[id]
	for i := len(f.moved) - 1; i >= 0; i-- {
		if f.moved[i].id == id {
			present = robot.RadToTicks(f.moved[i].rad)
			break
		}
	}
	vel, teff := robot.ProfileVelocity(math.Abs(rad-robot.TicksToRad(present)), duration, robot.DefaultMaxVelocity)
	f.moved = append(f.moved, move{id, rad, vel})
	return teff, nil
}

func (f *fake) WaitSettled(id byte, tol int32, timeout time.Duration) (int32, error) {
	return f.settledAt, nil
}

func newTestServer(f Actuator) *httptest.Server {
	return newTestServerCfg(f, DefaultConfig())
}

func newTestServerCfg(f Actuator, cfg Config) *httptest.Server {
	srv := httptest.NewServer(New(f, cfg).Handler())
	return srv
}

func do(t *testing.T, srv *httptest.Server, method, path, body string) (int, string) {
	t.Helper()
	req, err := http.NewRequest(method, srv.URL+path, strings.NewReader(body))
	if err != nil {
		t.Fatal(err)
	}
	resp, err := http.DefaultClient.Do(req)
	if err != nil {
		t.Fatal(err)
	}
	defer resp.Body.Close()
	var buf strings.Builder
	var chunk [512]byte
	for {
		n, err := resp.Body.Read(chunk[:])
		buf.Write(chunk[:n])
		if err != nil {
			break
		}
	}
	return resp.StatusCode, buf.String()
}

func TestHealth(t *testing.T) {
	srv := newTestServer(&fake{})
	defer srv.Close()
	if code, _ := do(t, srv, "GET", "/health", ""); code != 200 {
		t.Fatalf("health: %d", code)
	}
}

func TestSaySound(t *testing.T) {
	dir := t.TempDir()
	out := dir + "/out"
	cfg := DefaultConfig()
	cfg.TTS = TTSConfig{
		SynthCmd:  []string{"cat"},
		PlayerCmd: []string{"sh", "-c", "cat > " + out},
		SoundOn:   true,
	}
	srv := newTestServerCfg(&fake{}, cfg)
	defer srv.Close()

	code, body := do(t, srv, "GET", "/sound/enabled", "")
	if code != 200 || !strings.Contains(body, `"on":true`) {
		t.Fatalf("sound enabled: %d %s", code, body)
	}
	if code, _ := do(t, srv, "POST", "/say", `{"text":"hello"}`); code != 204 {
		t.Fatalf("say: %d", code)
	}
	if b, err := os.ReadFile(out); err != nil || string(b) != "hello" {
		t.Fatalf("say did not reach the player: %q %v", b, err)
	}
	if code, _ := do(t, srv, "POST", "/say", `{"text":""}`); code != 400 {
		t.Fatalf("empty say: %d", code)
	}

	code, body = do(t, srv, "POST", "/sound/enabled", `{"on":false}`)
	if code != 200 || !strings.Contains(body, `"on":false`) {
		t.Fatalf("sound toggle: %d %s", code, body)
	}
	if code, _ := do(t, srv, "POST", "/sound", "RIFFfakewav"); code != 204 {
		t.Fatalf("disabled sound: %d", code)
	}
	if code, _ := do(t, srv, "POST", "/say", `{"text":"hello again"}`); code != 204 {
		t.Fatalf("disabled say: %d", code)
	}
	if b, err := os.ReadFile(out); err == nil && string(b) != "hello" {
		t.Fatal("a muted endpoint still reached the player")
	}
	os.Remove(out)
	if code, _ := do(t, srv, "POST", "/sound/enabled", `{"on":true}`); code != 200 {
		t.Fatalf("sound on: %d", code)
	}
	if code, _ := do(t, srv, "POST", "/sound", "RIFFfakewav"); code != 204 {
		t.Fatalf("sound: %d", code)
	}
	fileEq(t, out, "RIFFfakewav")
}

func fileEq(t *testing.T, path, want string) {
	t.Helper()
	b, err := os.ReadFile(path)
	if err != nil || string(b) != want {
		t.Fatalf("%s = %q, %v; want %q", path, b, err, want)
	}
}

func TestOpenAPIServed(t *testing.T) {
	srv := newTestServer(&fake{})
	defer srv.Close()
	code, body := do(t, srv, "GET", "/openapi.json", "")
	if code != 200 {
		t.Fatalf("openapi: %d", code)
	}
	var doc map[string]any
	if err := json.Unmarshal([]byte(body), &doc); err != nil {
		t.Fatalf("openapi not valid json: %v", err)
	}
	if doc["openapi"] == nil || doc["paths"] == nil {
		t.Fatalf("openapi missing keys: %s", body[:80])
	}
}

func TestScan(t *testing.T) {
	srv := newTestServer(&fake{})
	defer srv.Close()
	code, body := do(t, srv, "GET", "/motors", "")
	if code != 200 {
		t.Fatalf("scan: %d", code)
	}
	var states []robot.State
	if err := json.Unmarshal([]byte(body), &states); err != nil {
		t.Fatal(err)
	}
	if len(states) != 1 || states[0].ID != 17 {
		t.Fatalf("scan body: %s", body)
	}
}

func TestBodyMoveDerivesVelocity(t *testing.T) {
	f := &fake{settledAt: robot.RadToTicks(0.3), present: map[byte]int32{bodyID: robot.RadToTicks(0)}}
	srv := newTestServer(f)
	defer srv.Close()

	code, body := do(t, srv, "POST", "/body", `{"rad":0.3,"duration":2}`)
	if code != 200 {
		t.Fatalf("body move: %d %s", code, body)
	}
	// 0.3 rad in 2 s is 0.15 rad/s = 6 units; the fake starts the motor at 0.
	if len(f.moved) != 1 || f.moved[0].vel != 6 || f.moved[0].rad != 0.3 {
		t.Fatalf("body move not recorded: %+v", f.moved)
	}
	var out map[string]any
	if err := json.Unmarshal([]byte(body), &out); err != nil {
		t.Fatalf("body move response: %s", body)
	}
	if out["present_rad"].(float64) == 0 {
		t.Fatalf("body move response: %s", body)
	}
	if d := out["duration"].(float64); d < 2.0 || d > 2.2 {
		t.Fatalf("effective duration not reported: %s", body)
	}
}

// TestBodyMoveClampsSlowRequest: a duration slower than one velocity unit allows
// falls back silently to the slowest speed, and the response says what it took.
func TestBodyMoveClampsSlowRequest(t *testing.T) {
	f := &fake{settledAt: robot.RadToTicks(0.3), present: map[byte]int32{bodyID: robot.RadToTicks(0)}}
	srv := newTestServer(f)
	defer srv.Close()

	code, body := do(t, srv, "POST", "/body", `{"rad":0.3,"duration":1000}`)
	if code != 200 {
		t.Fatalf("slow body move: %d %s", code, body)
	}
	if f.moved[0].vel != 1 {
		t.Fatalf("velocity should clamp to the minimum, got %d", f.moved[0].vel)
	}
	var out map[string]any
	if err := json.Unmarshal([]byte(body), &out); err != nil {
		t.Fatal(err)
	}
	if d := out["duration"].(float64); d < 12.4 || d > 12.6 {
		t.Fatalf("clamped duration must be reported honestly, got %v", d)
	}
}

func TestAntennasMovePair(t *testing.T) {
	f := &fake{}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/antennas", `{"left":0.4,"right":-0.4}`)
	if code != 200 {
		t.Fatalf("antennas: %d %s", code, body)
	}
	seen := map[byte]bool{}
	for _, m := range f.moved {
		seen[m.id] = true
	}
	if len(f.moved) != 2 || !seen[rightAntenna] || !seen[leftAntenna] {
		t.Fatalf("antennas not both moved: %+v", f.moved)
	}
}

func TestAntennasOneSided(t *testing.T) {
	f := &fake{}
	srv := newTestServer(f)
	defer srv.Close()
	if code, _ := do(t, srv, "POST", "/antennas", `{"right":0.2}`); code != 200 || len(f.moved) != 1 {
		t.Fatalf("single antenna: %d %+v", code, f.moved)
	}
	if code, _ := do(t, srv, "POST", "/antennas", `{}`); code != 400 {
		t.Fatalf("empty antennas request: %d", code)
	}
}

// TestAntennasReportPose: the reply carries both antennas, so moving one still
// tells the client where the other is being held.
func TestAntennasReportPose(t *testing.T) {
	f := &fake{present: map[byte]int32{leftAntenna: robot.RadToTicks(0.5)}}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/antennas", `{"right":-0.4}`)
	if code != 200 {
		t.Fatalf("antennas: %d %s", code, body)
	}
	var out struct {
		Pose struct{ Left, Right float64 } `json:"pose"`
	}
	if err := json.Unmarshal([]byte(body), &out); err != nil {
		t.Fatalf("antenna reply must be json: %v %s", err, body)
	}
	// Positions round-trip through ticks, so one tick is as close as they can be.
	tick := 2 * math.Pi / 4096
	if math.Abs(out.Pose.Right+0.4) > tick {
		t.Errorf("moved antenna should echo its goal: %+v", out.Pose)
	}
	if math.Abs(out.Pose.Left-0.5) > tick {
		t.Errorf("held antenna should report its position: %+v", out.Pose)
	}
}

// A goal within one tick of present cannot move the motor; writing it only
// enables torque, and the servo hunts there until torque drops.
func TestAntennasSkipNearGoal(t *testing.T) {
	goal := robot.RadToTicks(0.4)
	f := &fake{present: map[byte]int32{
		leftAntenna:  goal,
		rightAntenna: robot.RadToTicks(0),
	}}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/antennas", `{"left":0.4,"right":0.4}`)
	if code != 200 {
		t.Fatalf("antennas: %d %s", code, body)
	}
	if len(f.moved) != 1 || f.moved[0].id != rightAntenna {
		t.Fatalf("near-goal antenna must not be written: %+v", f.moved)
	}
}

func TestAntennaTorque(t *testing.T) {
	f := &fake{}
	srv := newTestServer(f)
	defer srv.Close()
	if code, _ := do(t, srv, "POST", "/antennas/torque", `{"left":false,"right":false}`); code != 200 {
		t.Fatalf("antenna torque: %d", code)
	}
	if len(f.torqued) != 2 || f.torqued[0].on {
		t.Fatalf("antenna torque not applied to both: %v", f.torqued)
	}
}

// One antenna powered must not take the other out of the polled set, or a person
// pushing the limp one goes unnoticed.
func TestAntennaTorqueOneSideOnly(t *testing.T) {
	f := &fake{}
	srv := newTestServer(f)
	defer srv.Close()
	if code, body := do(t, srv, "POST", "/antennas/torque", `{"left":true}`); code != 200 {
		t.Fatalf("one-sided torque: %d %s", code, body)
	}
	if len(f.torqued) != 1 || f.torqued[0].id != leftAntenna || !f.torqued[0].on {
		t.Fatalf("torque reached the wrong motor: %v", f.torqued)
	}
}

func TestAntennaTorqueNeedsAnAntenna(t *testing.T) {
	f := &fake{}
	srv := newTestServer(f)
	defer srv.Close()
	for _, body := range []string{`{}`, `{"on":false}`} {
		if code, _ := do(t, srv, "POST", "/antennas/torque", body); code != 400 {
			t.Fatalf("%s: %d, want 400", body, code)
		}
	}
	if len(f.torqued) != 0 {
		t.Fatalf("a refused request must not touch the bus: %v", f.torqued)
	}
}

func TestNoRobot(t *testing.T) {
	srv := newTestServer(nil)
	defer srv.Close()
	if code, _ := do(t, srv, "GET", "/motors", ""); code != 409 {
		t.Fatalf("no robot scan: %d", code)
	}
	if code, _ := do(t, srv, "POST", "/body", `{"rad":0.1}`); code != 409 {
		t.Fatalf("no robot body move: %d", code)
	}
	if code, _ := do(t, srv, "POST", "/antennas", `{"left":0.1}`); code != 409 {
		t.Fatalf("no robot antennas: %d", code)
	}
}

func TestHeadGoto(t *testing.T) {
	// Neutral head pose: the IK solution for identity (golden case 0).
	f := &fake{headPresent: [7]float64{0, 0.626547, -0.626543, 0.62654, -0.626536, 0.626537, -0.626539}}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/head/goto", `{"z":0.02}`)
	if code != 200 {
		t.Fatalf("head goto: %d %s", code, body)
	}
	if len(f.headMoved) != 1 {
		t.Fatalf("head not moved: %v", f.headMoved)
	}
	// A z-lift should produce a non-trivial, finite joint vector.
	for _, j := range f.headMoved[0] {
		if math.IsNaN(j) || math.IsInf(j, 0) {
			t.Fatalf("non-finite joint: %v", f.headMoved[0])
		}
	}
}

// TestHeadGotoInterp checks a duration routes to the interpolated move.
func TestHeadGotoInterp(t *testing.T) {
	f := &fake{headPresent: [7]float64{0, 0.626547, -0.626543, 0.62654, -0.626536, 0.626537, -0.626539}}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/head/goto", `{"z":0.02,"duration":2}`)
	if code != 200 {
		t.Fatalf("head goto: %d %s", code, body)
	}
	if f.headInterp != 2*time.Second {
		t.Fatalf("duration not passed to interp: %v", f.headInterp)
	}
	var out map[string]any
	if err := json.Unmarshal([]byte(body), &out); err != nil {
		t.Fatal(err)
	}
	if out["duration"].(float64) != 2 {
		t.Fatalf("effective duration not reported: %s", body)
	}
}

// TestHeadGotoSagAtRest: a head holding short of goal under gravity is at rest,
// so the caller gets the achieved residual and decides, not a timeout.
func TestHeadGotoSagAtRest(t *testing.T) {
	f := &fake{
		headPresent:     [7]float64{0, 0.626547, -0.626543, 0.62654, -0.626536, 0.626537, -0.626539},
		headResidualSeq: []int32{44, 44, 44},
	}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/head/goto", `{"z":0.02}`)
	if code != 200 {
		t.Fatalf("sagging head should report, not time out: %d %s", code, body)
	}
	var out map[string]any
	if err := json.Unmarshal([]byte(body), &out); err != nil {
		t.Fatal(err)
	}
	if out["settled"].(bool) {
		t.Errorf("44 ticks off must not report settled: %s", body)
	}
	if out["residual_ticks"].(float64) != 44 {
		t.Errorf("residual not reported: %s", body)
	}
}

// TestHeadGotoStillMoving: a residual that never settles is a real timeout, and
// the response still carries the residual and target.
func TestHeadGotoStillMoving(t *testing.T) {
	cfg := DefaultConfig()
	cfg.SettleAllowance = 150 * time.Millisecond

	seq := make([]int32, 0, 200)
	for i := 0; i < 200; i++ {
		seq = append(seq, 400, 300) // swinging, never at rest
	}
	f := &fake{
		headPresent:     [7]float64{0, 0.626547, -0.626543, 0.62654, -0.626536, 0.626537, -0.626539},
		headResidualSeq: seq,
	}
	srv := newTestServerCfg(f, cfg)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/head/goto", `{"z":0.02}`)
	if code != 504 {
		t.Fatalf("never-settling head should time out: %d %s", code, body)
	}
	var out map[string]any
	if err := json.Unmarshal([]byte(body), &out); err != nil {
		t.Fatalf("timeout body must be json: %v %s", err, body)
	}
	if out["residual_ticks"] == nil || out["target_joints"] == nil || out["pose"] == nil {
		t.Errorf("timeout must report residual, target and pose: %s", body)
	}
}

// A snapshot waits for a move in flight instead of answering with a blurred
// frame or refusing; antennas delay it the same way.
func TestSnapshotWaitsForMove(t *testing.T) {
	f := &fake{
		headPresent: [7]float64{0, 0.626547, -0.626543, 0.62654, -0.626536, 0.626537, -0.626539},
		block:       make(chan struct{}),
		started:     make(chan struct{}),
	}
	srv := newTestServerCfg(f, Config{Camera: cam.Config{Device: "/dev/does-not-exist"}})
	defer srv.Close()

	move := make(chan int, 1)
	go func() {
		code, _ := do(t, srv, "POST", "/head/goto", `{"z":0.02,"duration":2}`)
		move <- code
	}()
	<-f.started

	shot := make(chan int, 1)
	go func() {
		code, _ := do(t, srv, "GET", "/camera/snapshot", "")
		shot <- code
	}()
	select {
	case code := <-shot:
		t.Fatalf("snapshot answered %d while the head was moving", code)
	case <-time.After(200 * time.Millisecond):
	}

	close(f.block)
	if code := <-move; code != 200 {
		t.Fatalf("move after release: %d", code)
	}
	select {
	case code := <-shot:
		// The device does not exist, so the snapshot lands on its own error;
		// what matters is that it ran only after the move released the lock.
		if code != http.StatusConflict {
			t.Fatalf("snapshot after move: %d", code)
		}
	case <-time.After(5 * time.Second):
		t.Fatal("snapshot never ran after the move ended")
	}
}

// TestBusy: a request arriving mid-move is refused immediately with the
// current positions, and the running move still reports normally after.
func TestBusy(t *testing.T) {
	f := &fake{
		headPresent: [7]float64{0, 0.626547, -0.626543, 0.62654, -0.626536, 0.626537, -0.626539},
		block:       make(chan struct{}),
		started:     make(chan struct{}),
	}
	srv := newTestServer(f)
	defer srv.Close()

	first := make(chan int, 1)
	go func() {
		code, _ := do(t, srv, "POST", "/head/goto", `{"z":0.02,"duration":2}`)
		first <- code
	}()
	<-f.started // the move holds the lock inside HeadMove

	code, body := do(t, srv, "POST", "/head/goto", `{"z":0.01}`)
	if code != http.StatusLocked {
		t.Fatalf("concurrent move: %d %s", code, body)
	}
	var out struct {
		Error  string        `json:"error"`
		Motors []robot.State `json:"motors"`
	}
	if err := json.Unmarshal([]byte(body), &out); err != nil {
		t.Fatalf("busy body: %v %s", err, body)
	}
	if out.Error == "" || len(out.Motors) == 0 {
		t.Fatalf("busy must report error and positions: %s", body)
	}
	if code, _ := do(t, srv, "POST", "/body", `{"rad":0.2}`); code != http.StatusLocked {
		t.Fatalf("body during head move: %d", code)
	}

	close(f.block)
	if code := <-first; code != 200 {
		t.Fatalf("blocked move after release: %d", code)
	}
	// The lock is released once the move settles.
	if code, _ := do(t, srv, "POST", "/body", `{"rad":0.2}`); code != 200 {
		t.Fatalf("move after release: %d", code)
	}
}

// TestHeadGotoHoldBodyYaw: omitting body_yaw keeps the torso where it is.
func TestHeadGotoHoldBodyYaw(t *testing.T) {
	f := &fake{headPresent: [7]float64{0.3, 0.626547, -0.626543, 0.62654, -0.626536, 0.626537, -0.626539}}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/head/goto", `{"z":0.02}`)
	if code != 200 {
		t.Fatalf("hold-yaw goto: %d %s", code, body)
	}
	var out struct {
		TargetJoints []float64 `json:"target_joints"`
		Pose         struct {
			Pitch float64 `json:"pitch"`
			Yaw   float64 `json:"yaw"`
			Torso float64 `json:"torso"`
		} `json:"pose"`
	}
	if err := json.Unmarshal([]byte(body), &out); err != nil {
		t.Fatal(err)
	}
	if math.Abs(out.TargetJoints[0]-0.3) > 1e-6 {
		t.Errorf("body yaw should hold at 0.3, got %v", out.TargetJoints[0])
	}
	if math.Abs(out.Pose.Torso-0.3) > 1e-6 || math.Abs(out.Pose.Yaw) > 1e-6 {
		t.Errorf("goto should report the commanded pose: %+v", out.Pose)
	}
}

func TestHeadGotoTooFar(t *testing.T) {
	// Present far from any reachable pose: the delta guard must refuse (409).
	f := &fake{headPresent: [7]float64{0, 4, -4, 4, -4, 4, -4}}
	srv := newTestServer(f)
	defer srv.Close()
	code, _ := do(t, srv, "POST", "/head/goto", `{"z":0.02}`)
	if code != 409 {
		t.Fatalf("expected 409 for too-far head move, got %d", code)
	}
	if len(f.headMoved) != 0 {
		t.Fatalf("head moved despite guard: %v", f.headMoved)
	}
}

func TestHeadGotoUnreachable(t *testing.T) {
	f := &fake{}
	srv := newTestServer(f)
	defer srv.Close()
	// A pose far outside the workspace: IK reports unreachable -> 400.
	code, _ := do(t, srv, "POST", "/head/goto", `{"z":5.0}`)
	if code != 400 {
		t.Fatalf("expected 400 for unreachable pose, got %d", code)
	}
}

// TestHeadMoveByRoundtrip: a zero delta must command the pose the head is
// already in, which holds only if FK of the measured joints and IK of the
// shifted pose agree.
func TestHeadMoveByRoundtrip(t *testing.T) {
	neutral := [7]float64{0, 0.626547, -0.626543, 0.62654, -0.626536, 0.626537, -0.626539}
	f := &fake{headPresent: neutral}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/head/moveby", `{"duration":1}`)
	if code != 200 {
		t.Fatalf("moveby zero delta: %d %s", code, body)
	}
	var out struct {
		TargetJoints []float64 `json:"target_joints"`
	}
	if err := json.Unmarshal([]byte(body), &out); err != nil {
		t.Fatal(err)
	}
	for i, want := range neutral {
		if d := math.Abs(out.TargetJoints[i] - want); d > 1e-3 {
			t.Fatalf("joint %d: zero delta moved it by %.4f rad (%v)", i, d, out.TargetJoints)
		}
	}
}

// TestHeadMoveByStacks: a zero delta must hold the pose the last move was told to
// reach, not return to the pose the encoders report. The fake never moves, so its
// reading still says neutral; only a base built on the commanded target passes.
func TestHeadMoveByStacks(t *testing.T) {
	f := &fake{headPresent: [7]float64{0, 0.626547, -0.626543, 0.62654, -0.626536, 0.626537, -0.626539}}
	srv := newTestServer(f)
	defer srv.Close()

	target := func(body string) [7]float64 {
		t.Helper()
		code, out := do(t, srv, "POST", "/head/moveby", body)
		if code != 200 {
			t.Fatalf("moveby %s: %d %s", body, code, out)
		}
		var parsed struct {
			TargetJoints []float64 `json:"target_joints"`
		}
		if err := json.Unmarshal([]byte(out), &parsed); err != nil {
			t.Fatal(err)
		}
		var q [7]float64
		copy(q[:], parsed.TargetJoints)
		return q
	}

	tilted := target(`{"pitch":0.1,"duration":0.4}`)
	held := target(`{"duration":0.4}`)
	for i := range tilted {
		if d := math.Abs(tilted[i] - held[i]); d > 1e-3 {
			t.Fatalf("joint %d: zero delta moved it by %.4f rad (%v vs %v)", i, d, tilted, held)
		}
	}
	// And the tilt itself must have been commanded, not dropped.
	if math.Abs(tilted[1]-f.headPresent[1]) < 1e-3 {
		t.Fatalf("pitch nudge left the legs alone: %v", tilted)
	}
}

// TestHeadMoveBySharesTurn: a caller can ask for a gaze rotation and give the
// torso a share of it. The torso joint must move by the body_yaw delta, and the
// head must still end up facing the full requested yaw, so the neck only covers
// the remainder.
func TestHeadMoveBySharesTurn(t *testing.T) {
	f := &fake{headPresent: [7]float64{0, 0.626547, -0.626543, 0.62654, -0.626536, 0.626537, -0.626539}}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/head/moveby", `{"yaw":0.1,"body_yaw":0.04,"duration":0.4}`)
	if code != 200 {
		t.Fatalf("shared turn: %d %s", code, body)
	}
	var out struct {
		TargetJoints []float64 `json:"target_joints"`
	}
	if err := json.Unmarshal([]byte(body), &out); err != nil {
		t.Fatal(err)
	}
	var q [7]float64
	copy(q[:], out.TargetJoints)
	if d := math.Abs(q[0] - 0.04); d > 1e-6 {
		t.Fatalf("torso took %.4f of a 0.04 share", q[0])
	}

	k, err := kin.New()
	if err != nil {
		t.Fatal(err)
	}
	_, _, gaze := kin.EulerXYZ(k.PresentPose(q))
	// PresentPose is iterative Newton FK, so FK of an IK solution is only good to
	// about a hundredth of a radian. That is far below a step, and the split is
	// what is under test here.
	if d := math.Abs(gaze - 0.1); d > 0.02 {
		t.Fatalf("gaze turned %.4f, want the full 0.1", gaze)
	}
	if neck := math.Abs(gaze - q[0]); math.Abs(neck-0.06) > 0.02 {
		t.Fatalf("neck covers %.4f of the turn, want the 0.06 the torso left", neck)
	}
}

// TestHeadMoveByReportsPose: the response carries the pose the server actually
// commanded, so a relative client can track the real pose instead of its request.
func TestHeadMoveByReportsPose(t *testing.T) {
	f := &fake{headPresent: [7]float64{0, 0.626547, -0.626543, 0.62654, -0.626536, 0.626537, -0.626539}}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/head/moveby", `{"pitch":0.1,"yaw":0.2,"body_yaw":0.08,"duration":0.4}`)
	if code != 200 {
		t.Fatalf("moveby: %d %s", code, body)
	}
	var out struct {
		Pose struct {
			Pitch float64 `json:"pitch"`
			Yaw   float64 `json:"yaw"`
			Torso float64 `json:"torso"`
		} `json:"pose"`
	}
	if err := json.Unmarshal([]byte(body), &out); err != nil {
		t.Fatal(err)
	}
	if math.Abs(out.Pose.Pitch-0.1) > 1e-6 || math.Abs(out.Pose.Yaw-0.2) > 1e-6 {
		t.Fatalf("reported pose does not echo the request: %+v", out.Pose)
	}
	if math.Abs(out.Pose.Torso-0.08) > 1e-6 {
		t.Fatalf("reported torso does not echo the request: %+v", out.Pose)
	}
}

func TestHeadMoveByTilts(t *testing.T) {
	f := &fake{headPresent: [7]float64{0, 0.626547, -0.626543, 0.62654, -0.626536, 0.626537, -0.626539}}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/head/moveby", `{"pitch":0.1,"duration":0.4}`)
	if code != 200 {
		t.Fatalf("moveby pitch: %d %s", code, body)
	}
	if len(f.headMoved) != 1 {
		t.Fatalf("head not moved: %v", f.headMoved)
	}
	if f.headInterp != 400*time.Millisecond {
		t.Fatalf("duration not passed to interp: %v", f.headInterp)
	}
}

func TestHeadMoveByNoRobot(t *testing.T) {
	srv := newTestServer(nil)
	defer srv.Close()
	if code, _ := do(t, srv, "POST", "/head/moveby", `{"pitch":0.1}`); code != 409 {
		t.Fatalf("no robot moveby: %d", code)
	}
}

func TestHeadMoveByUnreachable(t *testing.T) {
	f := &fake{}
	srv := newTestServer(f)
	defer srv.Close()
	code, _ := do(t, srv, "POST", "/head/moveby", `{"z":5.0}`)
	if code != 400 {
		t.Fatalf("expected 400 for a delta that leaves the workspace, got %d", code)
	}
	if len(f.headMoved) != 0 {
		t.Fatalf("head moved despite unreachable target: %v", f.headMoved)
	}
}

// TestHome: one call reaches the neutral pose from a cranked head, and the
// antennas are parked.
func TestHome(t *testing.T) {
	f := &fake{headPresent: [7]float64{1.1, 1.05, -0.59, 1.05, -0.59, 1.05, -0.59}}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/home", `{"duration":2}`)
	if code != 200 {
		t.Fatalf("home: %d %s", code, body)
	}
	if len(f.headMoved) != 1 {
		t.Fatalf("home should move the head once: %v", f.headMoved)
	}
	q := f.headMoved[0]
	if q[0] != 0 {
		t.Fatalf("home body yaw should be 0: %v", q)
	}
	for i, j := range q[1:] {
		if math.Abs(math.Abs(j)-0.6265) > 0.01 {
			t.Fatalf("home leg %d off neutral: %v", i+1, q)
		}
	}
	if f.headInterp != 2*time.Second {
		t.Fatalf("duration not passed: %v", f.headInterp)
	}
	if len(f.moved) != 2 {
		t.Fatalf("antennas not parked: %+v", f.moved)
	}
}

// TestSleep: from a pose too far for the guard, sleep routes through home and
// ends by cutting torque on every motor.
func TestSleep(t *testing.T) {
	f := &fake{headPresent: [7]float64{0, 1.05, -0.59, 1.05, -0.59, 1.05, -0.59}}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/sleep", `{}`)
	if code != 200 {
		t.Fatalf("sleep: %d %s", code, body)
	}
	if len(f.headMoved) != 2 {
		t.Fatalf("sleep should route via home: %v", f.headMoved)
	}
	final := f.headMoved[1]
	if math.Abs(final[1]+0.8038) > 1e-3 || math.Abs(final[6]-0.7271) > 1e-3 {
		t.Fatalf("final move should be the sleep pose: %v", final)
	}
	if f.headInterp != 2*time.Second {
		t.Fatalf("default duration: %v", f.headInterp)
	}
	if len(f.torqued) != 9 {
		t.Fatalf("torque should drop on all 9 motors: %v", f.torqued)
	}
	for _, tc := range f.torqued {
		if tc.on {
			t.Fatalf("torque must go off, not on: %v", f.torqued)
		}
	}
	var out map[string]any
	if err := json.Unmarshal([]byte(body), &out); err != nil {
		t.Fatal(err)
	}
	if out["torque_on"].(bool) {
		t.Fatalf("response must report torque off: %s", body)
	}
}

// TestSleepDirect: a robot already near the sleep pose goes straight down,
// without the home waypoint.
func TestSleepDirect(t *testing.T) {
	f := &fake{headPresent: [7]float64{0, -0.98, 1.26, -0.24, 0.2, -1.23, 1.0}}
	srv := newTestServer(f)
	defer srv.Close()
	code, body := do(t, srv, "POST", "/sleep", `{}`)
	if code != 200 {
		t.Fatalf("sleep direct: %d %s", code, body)
	}
	if len(f.headMoved) != 1 {
		t.Fatalf("no waypoint needed: %v", f.headMoved)
	}
}

// TestSleepTorqueOffOnFailure: a head that never comes to rest still leaves the
// robot limp, so a stall cannot strand it powered.
func TestSleepTorqueOffOnFailure(t *testing.T) {
	cfg := DefaultConfig()
	cfg.SettleAllowance = 150 * time.Millisecond

	seq := make([]int32, 0, 200)
	for i := 0; i < 200; i++ {
		seq = append(seq, 400, 300)
	}
	f := &fake{
		headPresent:     [7]float64{0, -0.98, 1.26, -0.24, 0.2, -1.23, 1.0},
		headResidualSeq: seq,
	}
	srv := newTestServerCfg(f, cfg)
	defer srv.Close()
	code, _ := do(t, srv, "POST", "/sleep", `{}`)
	if code != http.StatusGatewayTimeout {
		t.Fatalf("stalling head should report 504, got %d", code)
	}
	if len(f.torqued) != 9 {
		t.Fatalf("torque must drop on all 9 motors despite the failure: %v", f.torqued)
	}
	for _, tc := range f.torqued {
		if tc.on {
			t.Fatalf("torque must go off, not on: %v", f.torqued)
		}
	}
}

func TestPoseShortcutNoRobot(t *testing.T) {
	srv := newTestServer(nil)
	defer srv.Close()
	if code, _ := do(t, srv, "POST", "/home", ``); code != 409 {
		t.Fatalf("home without robot: %d", code)
	}
	if code, _ := do(t, srv, "POST", "/sleep", ``); code != 409 {
		t.Fatalf("sleep without robot: %d", code)
	}
}

// A daemon without -camera has no camera surface at all, and one with it answers
// even without a robot on the bus.
func TestCameraRoutes(t *testing.T) {
	srv := newTestServer(&fake{})
	defer srv.Close()
	for _, p := range []string{"/camera/stream", "/camera/snapshot"} {
		if code, _ := do(t, srv, "GET", p, ""); code != 404 {
			t.Fatalf("%s without -camera: %d", p, code)
		}
	}

	camSrv := newTestServerCfg(&fake{}, Config{Camera: cam.Config{Device: "/dev/does-not-exist"}})
	defer camSrv.Close()
	code, body := do(t, camSrv, "GET", "/camera/snapshot", "")
	if code != 409 {
		t.Fatalf("snapshot with an unusable device: %d %s", code, body)
	}
	if code, _ := do(t, camSrv, "GET", "/camera/snapshot?fps=0", ""); code != 400 {
		t.Fatalf("bad fps: %d", code)
	}
	if code, _ := do(t, camSrv, "GET", "/health", ""); code != 200 {
		t.Fatalf("health with camera configured: %d", code)
	}
}

func TestCameraRequestParsing(t *testing.T) {
	parse := func(raw string) (cam.Request, error) {
		return cameraRequest(httptest.NewRequest("GET", "http://x/camera/stream"+raw, nil), "width", "height")
	}
	got, err := parse("")
	if err != nil || got != (cam.Request{Width: cam.DefaultWidth, Height: cam.DefaultHeight, FPS: cam.DefaultFPS}) {
		t.Fatalf("defaults: %+v %v", got, err)
	}
	got, err = parse("?width=1280&height=720&fps=30")
	if err != nil || got != (cam.Request{Width: 1280, Height: 720, FPS: 30}) {
		t.Fatalf("override: %+v %v", got, err)
	}
	for _, bad := range []string{"?width=0", "?width=abc", "?height=-1", "?fps=0", "?fps=9999", "?fps=x"} {
		if _, err := parse(bad); err == nil {
			t.Errorf("%s accepted", bad)
		}
	}
}

func TestShotRequestParsing(t *testing.T) {
	parse := func(raw string) (cam.Shot, error) {
		return shotRequest(httptest.NewRequest("GET", "http://x/camera/snapshot"+raw, nil))
	}
	got, err := parse("")
	if err != nil || got != (cam.Shot{Mode: cam.Request{Width: cam.DefaultWidth, Height: cam.DefaultHeight, FPS: cam.DefaultFPS}}) {
		t.Fatalf("defaults: %+v %v", got, err)
	}
	got, err = parse("?width=640&height=480&quality=60&capture_width=1280&capture_height=720&fps=30")
	want := cam.Shot{Mode: cam.Request{Width: 1280, Height: 720, FPS: 30}, Width: 640, Height: 480, Quality: 60}
	if err != nil || got != want {
		t.Fatalf("override: %+v %v", got, err)
	}
	for _, bad := range []string{"?width=0", "?width=abc", "?height=-1", "?quality=0", "?quality=101", "?quality=x", "?capture_width=0"} {
		if _, err := parse(bad); err == nil {
			t.Errorf("%s accepted", bad)
		}
	}
}
