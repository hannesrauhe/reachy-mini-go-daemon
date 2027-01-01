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

// neutralPose is the IK solution for the identity pose (golden case 0), where
// every head test starts.
var neutralPose = [7]float64{0, 0.626547, -0.626543, 0.62654, -0.626536, 0.626537, -0.626539}

// headAt is a head resting at neutral with its torso at bodyYaw.
func headAt(bodyYaw float64) *fake {
	p := neutralPose
	p[0] = bodyYaw
	return &fake{headPresent: p}
}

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

// TorqueEnabled reports the last command for a motor, so a post-write read
// reflects the bus the way the real one would.
func (f *fake) TorqueEnabled(id byte) (bool, error) {
	for i := len(f.torqued) - 1; i >= 0; i-- {
		if f.torqued[i].id == id {
			return f.torqued[i].on, nil
		}
	}
	return false, nil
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

func mustJSON(t *testing.T, body string, v any) {
	t.Helper()
	if err := json.Unmarshal([]byte(body), v); err != nil {
		t.Fatalf("decode %s: %v", body, err)
	}
}

// headReply is what a head move answers with, as a client reads it.
type headReply struct {
	TargetJoints []float64 `json:"target_joints"`
	Pose         struct {
		Pitch   float64 `json:"pitch"`
		Heading float64 `json:"heading"`
		Torso   float64 `json:"torso"`
	} `json:"pose"`
}

// swinging is a residual that never comes to rest.
func swinging() []int32 {
	var seq []int32
	for i := 0; i < 200; i++ {
		seq = append(seq, 400, 300)
	}
	return seq
}

// TestReadEndpoints covers the reads that need no robot state, and the camera
// surface a daemon without -camera does not have at all.
func TestReadEndpoints(t *testing.T) {
	f := &fake{}
	srv := newTestServer(f)
	defer srv.Close()

	if code, _ := do(t, srv, "GET", "/health", ""); code != 200 {
		t.Fatalf("health: %d", code)
	}
	code, body := do(t, srv, "GET", "/openapi.json", "")
	if code != 200 {
		t.Fatalf("openapi: %d", code)
	}
	var doc map[string]any
	mustJSON(t, body, &doc)
	if doc["openapi"] == nil || doc["paths"] == nil {
		t.Fatalf("openapi missing keys: %s", body[:80])
	}
	code, body = do(t, srv, "GET", "/motors", "")
	if code != 200 {
		t.Fatalf("scan: %d", code)
	}
	var states []robot.State
	mustJSON(t, body, &states)
	if len(states) != 1 || states[0].ID != 17 {
		t.Fatalf("scan body: %s", body)
	}

	for _, p := range []string{"/camera/stream", "/camera/snapshot"} {
		if code, _ := do(t, srv, "GET", p, ""); code != 404 {
			t.Fatalf("%s without -camera: %d", p, code)
		}
	}
	camSrv := newTestServerCfg(f, Config{Camera: cam.Config{Device: "/dev/does-not-exist"}})
	defer camSrv.Close()
	if code, body := do(t, camSrv, "GET", "/camera/snapshot", ""); code != 409 {
		t.Fatalf("snapshot with an unusable device: %d %s", code, body)
	}
	if code, _ := do(t, camSrv, "GET", "/camera/snapshot?fps=0", ""); code != 400 {
		t.Fatalf("bad fps: %d", code)
	}
}

func TestNoRobot(t *testing.T) {
	srv := newTestServer(nil)
	defer srv.Close()
	for _, r := range []struct{ method, path, body string }{
		{"GET", "/motors", ""},
		{"GET", "/watch", ""},
		{"POST", "/body", `{"torso":0.1}`},
		{"POST", "/antennas", `{"left":0.1}`},
		{"POST", "/home", ``},
		{"POST", "/sleep", ``},
	} {
		if code, _ := do(t, srv, r.method, r.path, r.body); code != 409 {
			t.Fatalf("%s %s: %d, want 409", r.method, r.path, code)
		}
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
	fileEq(t, out, "hello")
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

// TestBodyMove covers the speed knob: the profile velocity comes from the
// duration and the travel, and the reply reports what the move really took.
func TestBodyMove(t *testing.T) {
	f := &fake{settledAt: robot.RadToTicks(0.3), present: map[byte]int32{bodyID: robot.RadToTicks(0)}}
	srv := newTestServer(f)
	defer srv.Close()

	// 0.3 rad in 2 s is 0.15 rad/s = 6 units; the fake starts the motor at 0.
	code, body := do(t, srv, "POST", "/body", `{"torso":0.3,"duration":2}`)
	if code != 200 {
		t.Fatalf("body move: %d %s", code, body)
	}
	if len(f.moved) != 1 || f.moved[0].vel != 6 || f.moved[0].rad != 0.3 {
		t.Fatalf("body move not recorded: %+v", f.moved)
	}
	var out struct {
		Pose     struct{ Torso float64 } `json:"pose"`
		Duration float64                 `json:"duration"`
	}
	mustJSON(t, body, &out)
	if out.Pose.Torso == 0 {
		t.Fatalf("body move response: %s", body)
	}
	if d := out.Duration; d < 2.0 || d > 2.2 {
		t.Fatalf("effective duration not reported: %s", body)
	}

	// A duration slower than one velocity unit allows falls back silently to the
	// slowest speed, and the response says what it took.
	code, body = do(t, srv, "POST", "/body", `{"torso":0,"duration":1000}`)
	if code != 200 {
		t.Fatalf("slow body move: %d %s", code, body)
	}
	if f.moved[1].vel != 1 {
		t.Fatalf("velocity should clamp to the minimum, got %d", f.moved[1].vel)
	}
	mustJSON(t, body, &out)
	if d := out.Duration; d < 12.4 || d > 12.6 {
		t.Fatalf("clamped duration must be reported honestly, got %v", d)
	}
}

// TestAntennas covers a pair commanded together, an omitted antenna held in
// place, and a goal too near the motor to be worth writing.
func TestAntennas(t *testing.T) {
	// Positions round-trip through ticks, so one tick is as close as they can be.
	tick := 2 * math.Pi / 4096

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
	if code, _ := do(t, srv, "POST", "/antennas", `{}`); code != 400 {
		t.Fatalf("empty antennas request: %d", code)
	}

	// The reply carries both antennas, so moving one still tells the client where
	// the other is being held.
	held := &fake{present: map[byte]int32{leftAntenna: robot.RadToTicks(0.5)}}
	heldSrv := newTestServer(held)
	defer heldSrv.Close()
	code, body = do(t, heldSrv, "POST", "/antennas", `{"right":-0.4}`)
	if code != 200 {
		t.Fatalf("antennas: %d %s", code, body)
	}
	if len(held.moved) != 1 || held.moved[0].id != rightAntenna {
		t.Fatalf("an omitted antenna was written: %+v", held.moved)
	}
	var out struct {
		Pose     struct{ Left, Right float64 } `json:"pose"`
		Duration float64                       `json:"duration"`
	}
	mustJSON(t, body, &out)
	if math.Abs(out.Pose.Right+0.4) > tick {
		t.Errorf("moved antenna should echo its goal: %+v", out.Pose)
	}
	if math.Abs(out.Pose.Left-0.5) > tick {
		t.Errorf("held antenna should report its position: %+v", out.Pose)
	}

	// A goal within one tick of present cannot move the motor; writing it only
	// enables torque, and the servo hunts there.
	near := &fake{present: map[byte]int32{leftAntenna: robot.RadToTicks(0.4)}}
	nearSrv := newTestServer(near)
	defer nearSrv.Close()
	if code, body := do(t, nearSrv, "POST", "/antennas", `{"left":0.4,"right":0.4}`); code != 200 {
		t.Fatalf("near-goal antennas: %d %s", code, body)
	}
	if len(near.moved) != 1 || near.moved[0].id != rightAntenna {
		t.Fatalf("near-goal antenna must not be written: %+v", near.moved)
	}
}

// TestAntennaTorque covers the refusal that must not touch the bus, and a
// one-sided command leaving the other antenna limp.
func TestAntennaTorque(t *testing.T) {
	f := &fake{}
	srv := newTestServer(f)
	defer srv.Close()

	for _, body := range []string{`{}`, `{"on":false}`} {
		if code, _ := do(t, srv, "POST", "/antennas/torque", body); code != 400 {
			t.Fatalf("%s: %d, want 400", body, code)
		}
	}
	if len(f.torqued) != 0 {
		t.Fatalf("a refused request touched the bus: %v", f.torqued)
	}

	code, body := do(t, srv, "POST", "/antennas/torque", `{"left":true}`)
	if code != 200 {
		t.Fatalf("one-sided torque: %d %s", code, body)
	}
	if len(f.torqued) != 1 || f.torqued[0].id != leftAntenna || !f.torqued[0].on {
		t.Fatalf("torque reached the wrong motor: %v", f.torqued)
	}
	var out struct {
		Torque map[string]bool `json:"torque"`
	}
	mustJSON(t, body, &out)
	if !out.Torque["left"] || out.Torque["right"] {
		t.Fatalf("torque reply should report left on, right off: %s", body)
	}

	code, body = do(t, srv, "POST", "/antennas/torque", `{"left":false,"right":false}`)
	if code != 200 {
		t.Fatalf("both off: %d %s", code, body)
	}
	if len(f.torqued) != 3 || f.torqued[1].on || f.torqued[2].on {
		t.Fatalf("torque did not drop on both: %v", f.torqued)
	}
	mustJSON(t, body, &out)
	if out.Torque["left"] || out.Torque["right"] {
		t.Fatalf("torque reply should report both off: %s", body)
	}
}

// TestHead covers a commanded pose, the torso it holds, the two guards that
// refuse a target, and the two ways a move can end without reaching its goal.
func TestHead(t *testing.T) {
	f := &fake{headPresent: neutralPose}
	srv := newTestServer(f)
	defer srv.Close()

	code, body := do(t, srv, "POST", "/head", `{"z":0.02,"duration":2}`)
	if code != 200 {
		t.Fatalf("head: %d %s", code, body)
	}
	if len(f.headMoved) != 1 {
		t.Fatalf("head not moved: %v", f.headMoved)
	}
	for _, j := range f.headMoved[0] {
		if math.IsNaN(j) || math.IsInf(j, 0) {
			t.Fatalf("non-finite joint: %v", f.headMoved[0])
		}
	}
	if f.headInterp != 2*time.Second {
		t.Fatalf("duration not passed to the glide: %v", f.headInterp)
	}
	var out headReply
	mustJSON(t, body, &out)
	if out.Pose.Heading != 0 || out.Pose.Torso != 0 {
		t.Errorf("head should report the commanded pose: %+v", out.Pose)
	}

	// Omitting torso keeps it where it is.
	hold := headAt(0.3)
	holdSrv := newTestServer(hold)
	defer holdSrv.Close()
	code, body = do(t, holdSrv, "POST", "/head", `{"z":0.02}`)
	if code != 200 {
		t.Fatalf("hold-torso head: %d %s", code, body)
	}
	mustJSON(t, body, &out)
	if math.Abs(out.TargetJoints[0]-0.3) > 1e-6 {
		t.Errorf("torso should hold at 0.3, got %v", out.TargetJoints[0])
	}
	if math.Abs(out.Pose.Torso-0.3) > 1e-6 || math.Abs(out.Pose.Heading) > 1e-6 {
		t.Errorf("head should report the commanded pose: %+v", out.Pose)
	}

	// A pose far outside the workspace: IK reports unreachable -> 400.
	if code, _ := do(t, srv, "POST", "/head", `{"z":5.0}`); code != 400 {
		t.Fatalf("unreachable pose: %d, want 400", code)
	}

	// Present far from any reachable pose: the delta guard must refuse (409).
	far := &fake{headPresent: [7]float64{0, 4, -4, 4, -4, 4, -4}}
	farSrv := newTestServer(far)
	defer farSrv.Close()
	if code, _ := do(t, farSrv, "POST", "/head", `{"z":0.02}`); code != 409 {
		t.Fatalf("too-far head move: %d, want 409", code)
	}
	if len(far.headMoved) != 0 {
		t.Fatalf("head moved despite guard: %v", far.headMoved)
	}

	// A head holding short of goal under gravity is at rest, so the caller gets
	// the achieved residual and decides, not a timeout.
	sag := &fake{headPresent: neutralPose, headResidualSeq: []int32{44, 44, 44}}
	sagSrv := newTestServer(sag)
	defer sagSrv.Close()
	code, body = do(t, sagSrv, "POST", "/head", `{"z":0.02}`)
	if code != 200 {
		t.Fatalf("sagging head should report, not time out: %d %s", code, body)
	}
	var settled map[string]any
	mustJSON(t, body, &settled)
	if settled["settled"].(bool) {
		t.Errorf("44 ticks off must not report settled: %s", body)
	}
	if settled["residual_ticks"].(float64) != 44 {
		t.Errorf("residual not reported: %s", body)
	}

	// A residual that never settles is a real timeout, and the response still
	// carries the residual and target.
	cfg := DefaultConfig()
	cfg.SettleAllowance = 150 * time.Millisecond
	stall := &fake{headPresent: neutralPose, headResidualSeq: swinging()}
	stallSrv := newTestServerCfg(stall, cfg)
	defer stallSrv.Close()
	code, body = do(t, stallSrv, "POST", "/head", `{"z":0.02}`)
	if code != 504 {
		t.Fatalf("never-settling head should time out: %d %s", code, body)
	}
	var timeout map[string]any
	mustJSON(t, body, &timeout)
	if timeout["residual_ticks"] == nil || timeout["target_joints"] == nil || timeout["pose"] == nil {
		t.Errorf("timeout must report residual, target and pose: %s", body)
	}
}

// TestTurn covers the gaze endpoint: the neck/torso split, a relative turn, the
// duration defaults, and a turn that changes nothing.
func TestTurn(t *testing.T) {
	f := &fake{headPresent: neutralPose}
	srv := newTestServer(f)
	defer srv.Close()

	code, body := do(t, srv, "POST", "/turn", `{"heading":2,"pitch":0.2,"duration":1}`)
	if code != 200 {
		t.Fatalf("turn: %d %s", code, body)
	}
	var out headReply
	mustJSON(t, body, &out)
	if math.Abs(out.Pose.Heading-2) > 1e-3 || math.Abs(out.Pose.Pitch-0.2) > 1e-3 {
		t.Errorf("reported pose %+v, want heading 2 pitch 0.2", out.Pose)
	}
	// torsoFor(2) = 2 - min(0.7, 2*0.6): the neck keeps its 0.7, the torso the rest.
	if want := 2 - 0.7; math.Abs(out.Pose.Torso-want) > 1e-3 {
		t.Errorf("torso %.3f, want the overflow %.3f", out.Pose.Torso, want)
	}

	// A turn builds on the gaze just commanded, not on the encoders.
	code, body = do(t, srv, "POST", "/turn", `{"turn":-0.5,"duration":1}`)
	if code != 200 {
		t.Fatalf("turn: %d %s", code, body)
	}
	mustJSON(t, body, &out)
	if math.Abs(out.Pose.Heading-1.5) > 1e-3 {
		t.Errorf("after turn -0.5: heading %.3f, want 1.5", out.Pose.Heading)
	}

	// The glide runs on the effective duration: omitted means the daemon default,
	// an explicit 0 is as fast as the velocity cap allows.
	for _, tc := range []struct {
		body string
		want time.Duration
	}{
		{`{"heading":0.5}`, 2 * time.Second},
		{`{"heading":0.5,"duration":0}`, 0},
		{`{"heading":0.5,"duration":1}`, time.Second},
	} {
		if code, out := do(t, srv, "POST", "/turn", tc.body); code != 200 {
			t.Fatalf("turn %s: %d %s", tc.body, code, out)
		}
		if f.headInterp != tc.want {
			t.Errorf("turn %s: glide got %v, want %v", tc.body, f.headInterp, tc.want)
		}
	}

	// With nothing commanded yet, a turn that changes nothing must command the
	// pose the head is already in, which holds only if FK of the measured joints
	// and IK of that pose agree.
	hold := &fake{headPresent: neutralPose}
	holdSrv := newTestServer(hold)
	defer holdSrv.Close()
	code, body = do(t, holdSrv, "POST", "/turn", `{"duration":1}`)
	if code != 200 {
		t.Fatalf("turn holds: %d %s", code, body)
	}
	mustJSON(t, body, &out)
	for i, want := range neutralPose {
		if d := math.Abs(out.TargetJoints[i] - want); d > 1e-3 {
			t.Fatalf("joint %d: a holding turn moved it by %.4f rad (%v)", i, d, out.TargetJoints)
		}
	}
}

// TestMoveLock: a request arriving mid-move is refused immediately with the
// current positions, a snapshot waits rather than answering blurred, and
// everything runs normally once the lock is released.
func TestMoveLock(t *testing.T) {
	f := &fake{
		headPresent: neutralPose,
		block:       make(chan struct{}),
		started:     make(chan struct{}),
	}
	srv := newTestServerCfg(f, Config{Camera: cam.Config{Device: "/dev/does-not-exist"}})
	defer srv.Close()

	first := make(chan int, 1)
	go func() {
		code, _ := do(t, srv, "POST", "/head", `{"z":0.02,"duration":2}`)
		first <- code
	}()
	<-f.started // the glide is in flight, holding the move lock

	shot := make(chan int, 1)
	go func() {
		code, _ := do(t, srv, "GET", "/camera/snapshot", "")
		shot <- code
	}()

	code, body := do(t, srv, "POST", "/head", `{"z":0.01}`)
	if code != http.StatusLocked {
		t.Fatalf("concurrent move: %d %s", code, body)
	}
	var busy struct {
		Error  string        `json:"error"`
		Motors []robot.State `json:"motors"`
	}
	mustJSON(t, body, &busy)
	if busy.Error == "" || len(busy.Motors) == 0 {
		t.Fatalf("busy must report error and positions: %s", body)
	}
	if code, _ := do(t, srv, "POST", "/body", `{"torso":0.2}`); code != http.StatusLocked {
		t.Fatalf("body during head move: %d", code)
	}
	select {
	case code := <-shot:
		t.Fatalf("snapshot answered %d while the head was moving", code)
	case <-time.After(200 * time.Millisecond):
	}

	close(f.block)
	if code := <-first; code != 200 {
		t.Fatalf("blocked move after release: %d", code)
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
	if code, _ := do(t, srv, "POST", "/body", `{"torso":0.2}`); code != 200 {
		t.Fatalf("move after release: %d", code)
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
		t.Fatalf("home torso should be 0: %v", q)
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

// TestSleep covers the three ways down ends: routed through home when the guard
// would refuse, direct when the head is already near, and limp whatever a stall
// reports, so a failure cannot strand the robot powered.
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
	mustJSON(t, body, &out)
	if out["torque_on"].(bool) {
		t.Fatalf("response must report torque off: %s", body)
	}

	// A robot already near the sleep pose goes straight down, no home waypoint.
	direct := &fake{headPresent: [7]float64{0, -0.98, 1.26, -0.24, 0.2, -1.23, 1.0}}
	directSrv := newTestServer(direct)
	defer directSrv.Close()
	if code, body := do(t, directSrv, "POST", "/sleep", `{}`); code != 200 || len(direct.headMoved) != 1 {
		t.Fatalf("sleep direct: %d %s %v", code, body, direct.headMoved)
	}

	// A head that never comes to rest still ends limp.
	cfg := DefaultConfig()
	cfg.SettleAllowance = 150 * time.Millisecond
	stall := &fake{
		headPresent:     [7]float64{0, -0.98, 1.26, -0.24, 0.2, -1.23, 1.0},
		headResidualSeq: swinging(),
	}
	stallSrv := newTestServerCfg(stall, cfg)
	defer stallSrv.Close()
	if code, _ := do(t, stallSrv, "POST", "/sleep", `{}`); code != http.StatusGatewayTimeout {
		t.Fatalf("stalling head should report 504, got %d", code)
	}
	if len(stall.torqued) != 9 {
		t.Fatalf("torque must drop on all 9 motors despite the failure: %v", stall.torqued)
	}
	for _, tc := range stall.torqued {
		if tc.on {
			t.Fatalf("torque must go off, not on: %v", stall.torqued)
		}
	}
}

func TestCameraRequestParsing(t *testing.T) {
	mode := func(raw string) (cam.Request, error) {
		return cameraRequest(httptest.NewRequest("GET", "http://x/camera/stream"+raw, nil), "width", "height")
	}
	got, err := mode("")
	if err != nil || got != (cam.Request{Width: cam.DefaultWidth, Height: cam.DefaultHeight, FPS: cam.DefaultFPS}) {
		t.Fatalf("defaults: %+v %v", got, err)
	}
	got, err = mode("?width=1280&height=720&fps=30")
	if err != nil || got != (cam.Request{Width: 1280, Height: 720, FPS: 30}) {
		t.Fatalf("override: %+v %v", got, err)
	}
	for _, bad := range []string{"?width=0", "?width=abc", "?height=-1", "?fps=0", "?fps=9999", "?fps=x"} {
		if _, err := mode(bad); err == nil {
			t.Errorf("%s accepted", bad)
		}
	}

	shot := func(raw string) (cam.Shot, error) {
		return shotRequest(httptest.NewRequest("GET", "http://x/camera/snapshot"+raw, nil))
	}
	s, err := shot("")
	if err != nil || s != (cam.Shot{Mode: cam.Request{Width: cam.DefaultWidth, Height: cam.DefaultHeight, FPS: cam.DefaultFPS}}) {
		t.Fatalf("defaults: %+v %v", s, err)
	}
	s, err = shot("?width=640&height=480&quality=60&capture_width=1280&capture_height=720&fps=30")
	want := cam.Shot{Mode: cam.Request{Width: 1280, Height: 720, FPS: 30}, Width: 640, Height: 480, Quality: 60}
	if err != nil || s != want {
		t.Fatalf("override: %+v %v", s, err)
	}
	for _, bad := range []string{"?width=0", "?width=abc", "?height=-1", "?quality=0", "?quality=101", "?quality=x", "?capture_width=0"} {
		if _, err := shot(bad); err == nil {
			t.Errorf("%s accepted", bad)
		}
	}
}
