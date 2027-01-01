// Package api serves the REST surface over the motor bus.
package api

import (
	_ "embed"
	"encoding/json"
	"errors"
	"fmt"
	"io"
	"math"
	"net/http"
	"strconv"
	"sync"
	"time"

	"github.com/hannesrauhe/goreachable/internal/cam"
	"github.com/hannesrauhe/goreachable/motors/kin"
	"github.com/hannesrauhe/goreachable/motors/robot"
)

//go:embed openapi.json
var openapiJSON []byte

// Actuator is what the API needs from the bus; *robot.Robot implements it.
type Actuator interface {
	Scan() []robot.State
	SetTorque(id byte, on bool) error
	PresentPosition(id byte) (int32, error)
	MoveRad(id byte, rad float64, duration time.Duration) (time.Duration, error)
	WaitSettled(id byte, tol int32, timeout time.Duration) (int32, error)
	HeadPresent() ([7]float64, error)
	HeadMove(pose kin.Mat4, bodyYaw float64, duration time.Duration) ([7]float64, []robot.Nudge, error)
	SleepMove(duration time.Duration) ([7]float64, []robot.Nudge, error)
	HeadResidual(q [7]float64) (int32, error)
}

type Server struct {
	robot   Actuator
	camera  *cam.Camera
	cfg     Config
	watch   *watcher
	speaker *Speaker
	// moveMu is held for the full duration of a move, settle polling included.
	moveMu sync.Mutex
	// headGoal is the pose the last move was told to reach, the base
	// /head/moveby shifts. The legs sag, so FK of the measured joints is not that
	// pose and would tilt each relative move a little more. nil until a move is
	// commanded and again once torque is off. moveMu.
	headGoal *headPose
}

// headPose is a commanded head target: the platform pose plus the torso yaw it was
// solved with, which a pose matrix carries no separate room for.
type headPose struct {
	pose    kin.Mat4
	bodyYaw float64
}

func New(r Actuator, cfg Config) *Server {
	var c *cam.Camera
	if cfg.Camera.Enabled() {
		c = cam.New(cfg.Camera)
	}
	p, _ := r.(poller)
	return &Server{robot: r, camera: c, cfg: cfg, watch: newWatcher(p), speaker: newSpeaker(cfg.TTS)}
}

func (s *Server) Handler() http.Handler {
	mux := http.NewServeMux()
	mux.HandleFunc("GET /health", s.handleHealth)
	mux.HandleFunc("GET /openapi.json", func(w http.ResponseWriter, _ *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		w.Write(openapiJSON)
	})
	mux.HandleFunc("GET /motors", s.handleScan)
	mux.HandleFunc("GET /watch", s.handleWatch)
	mux.HandleFunc("POST /antennas", s.handleAntennas)
	mux.HandleFunc("POST /antennas/torque", s.handleAntennaTorque)
	mux.HandleFunc("POST /body", s.handleBody)
	mux.HandleFunc("POST /head/goto", s.handleHeadGoto)
	mux.HandleFunc("POST /head/moveby", s.handleHeadMoveBy)
	mux.HandleFunc("POST /home", s.handleHome)
	mux.HandleFunc("POST /sleep", s.handleSleep)
	mux.HandleFunc("POST /say", s.handleSay)
	mux.HandleFunc("POST /sound", s.handleSound)
	mux.HandleFunc("GET /sound/enabled", s.handleToggle(s.speaker.SoundEnabled, s.speaker.setSound))
	mux.HandleFunc("POST /sound/enabled", s.handleToggle(s.speaker.SoundEnabled, s.speaker.setSound))
	if s.camera != nil {
		mux.HandleFunc("GET /camera/stream", s.handleCameraStream)
		mux.HandleFunc("GET /camera/snapshot", s.handleCameraSnapshot)
	}
	return cors(mux)
}

// cors lets a page served from another origin drive the robot. It is open to
// every origin, so any page loaded in a browser that can reach this daemon can
// move it.
func cors(h http.Handler) http.Handler {
	return http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Access-Control-Allow-Origin", "*")
		w.Header().Set("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
		w.Header().Set("Access-Control-Allow-Headers", "Content-Type")
		if r.Method == http.MethodOptions {
			w.WriteHeader(http.StatusNoContent)
			return
		}
		h.ServeHTTP(w, r)
	})
}

func (s *Server) handleHealth(w http.ResponseWriter, _ *http.Request) {
	fmt.Fprintln(w, "ok")
}

func (s *Server) handleScan(w http.ResponseWriter, _ *http.Request) {
	if s.robot == nil {
		http.Error(w, "no robot", http.StatusConflict)
		return
	}
	writeJSON(w, s.robot.Scan())
}

// maxCameraFPS bounds the delivery rate a client may ask the camera for.
const maxCameraFPS = 240

// cameraRequest reads the capture mode from the query, defaulting whatever is
// absent. The snapshot names its mode parameters apart because there width and
// height are the size of the image served, which need not be a mode.
func cameraRequest(r *http.Request, widthKey, heightKey string) (cam.Request, error) {
	q := r.URL.Query()
	req := cam.Request{Width: cam.DefaultWidth, Height: cam.DefaultHeight, FPS: cam.DefaultFPS}
	if v := q.Get(widthKey); v != "" {
		n, err := strconv.ParseUint(v, 10, 32)
		if err != nil || n == 0 {
			return req, fmt.Errorf("bad %s %q", widthKey, v)
		}
		req.Width = uint32(n)
	}
	if v := q.Get(heightKey); v != "" {
		n, err := strconv.ParseUint(v, 10, 32)
		if err != nil || n == 0 {
			return req, fmt.Errorf("bad %s %q", heightKey, v)
		}
		req.Height = uint32(n)
	}
	if v := q.Get("fps"); v != "" {
		n, err := strconv.Atoi(v)
		if err != nil || n <= 0 || n > maxCameraFPS {
			return req, fmt.Errorf("bad fps %q, want 1..%d", v, maxCameraFPS)
		}
		req.FPS = n
	}
	return req, nil
}

// shotRequest reads the size and JPEG quality to serve a frame at. Absent ones
// leave the frame as the device produced it, so a plain snapshot is not
// re-encoded; a size is fitted to the frame's aspect ratio and never enlarged.
func shotRequest(r *http.Request) (cam.Shot, error) {
	mode, err := cameraRequest(r, "capture_width", "capture_height")
	shot := cam.Shot{Mode: mode}
	if err != nil {
		return shot, err
	}
	q := r.URL.Query()
	if v := q.Get("width"); v != "" {
		n, err := strconv.ParseUint(v, 10, 32)
		if err != nil || n == 0 {
			return shot, fmt.Errorf("bad width %q", v)
		}
		shot.Width = uint32(n)
	}
	if v := q.Get("height"); v != "" {
		n, err := strconv.ParseUint(v, 10, 32)
		if err != nil || n == 0 {
			return shot, fmt.Errorf("bad height %q", v)
		}
		shot.Height = uint32(n)
	}
	if v := q.Get("quality"); v != "" {
		n, err := strconv.Atoi(v)
		if err != nil || n < 1 || n > 100 {
			return shot, fmt.Errorf("bad quality %q, want 1..100", v)
		}
		shot.Quality = n
	}
	return shot, nil
}

func (s *Server) handleCameraStream(w http.ResponseWriter, r *http.Request) {
	req, err := cameraRequest(r, "width", "height")
	if err != nil {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	s.camera.Stream(r.Context(), w, req)
}

func (s *Server) handleCameraSnapshot(w http.ResponseWriter, r *http.Request) {
	shot, err := shotRequest(r)
	if err != nil {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	if s.robot != nil {
		// A move holds moveMu until the robot comes to rest, so waiting on it
		// is what keeps a frame free of motion blur.
		s.moveMu.Lock()
		defer s.moveMu.Unlock()
	}
	s.camera.Snapshot(r.Context(), w, shot)
}

// Joint groups the API commands as units: antennas swing freely and body yaw is
// a single DOF, so both are safe alone; the six stewart legs drive one rigid
// plate and move only together, via /head/goto.
const (
	bodyID       = 10
	rightAntenna = 17
	leftAntenna  = 18
)

const (
	settleTol       = 30 // ticks, ~0.046 rad; reported as "settled", never a failure on its own
	restStableTicks = 2  // residual drift this small between polls means the head is at rest
)

// Config bounds how fast the daemon moves and how long it waits for a move.
// A move's speed is derived from its duration; VelocityMax is the safety cap
// applied to the robot at startup.
type Config struct {
	VelocityMax     uint32
	DefaultDuration time.Duration
	SettleTolerance float64
	SettleAllowance time.Duration
	Camera          cam.Config
	TTS             TTSConfig
}

func DefaultConfig() Config {
	return Config{
		VelocityMax:     100,
		DefaultDuration: 2 * time.Second,
		SettleTolerance: 1.5,
		SettleAllowance: time.Second,
	}
}

// writeDeadline bounds the wait after a single-goal write, whose whole travel is
// still ahead of it when the write returns.
func (c Config) writeDeadline(teff time.Duration) time.Duration {
	return time.Duration(float64(teff)*c.SettleTolerance) + c.SettleAllowance
}

// settleDeadline bounds the rest-detection poll after an interpolated glide,
// which has already spent its travel time.
func (c Config) settleDeadline() time.Duration {
	return time.Duration(c.SettleTolerance * float64(c.SettleAllowance))
}

type moveRequest struct {
	Rad      float64 `json:"rad"`
	Duration float64 `json:"duration"`
}

// moveSingle drives a group of motors to absolute angles, each over dur. The
// speed is derived from each motor's travel and dur, capped at VelocityMax, so a
// long swing is not mistaken for a stall. It returns the duration the slowest
// motor actually took.
func (s *Server) moveSingle(w http.ResponseWriter, kind string, cmd map[byte]float64, dur time.Duration) (time.Duration, bool) {
	if dur <= 0 {
		dur = s.cfg.DefaultDuration
	}
	// A goal within one tick of present is not representable; writing it only
	// enables torque, and the firmware servo hunts around it until torque drops.
	type pending struct{ goal, present int32 }
	moves := map[byte]pending{}
	for id, rad := range cmd {
		p, err := s.robot.PresentPosition(id)
		if err != nil {
			http.Error(w, err.Error(), http.StatusInternalServerError)
			return 0, false
		}
		if goal := robot.RadToTicks(rad); abs32(goal-p) > 1 {
			moves[id] = pending{goal, p}
		}
	}
	var teff time.Duration
	for id := range moves {
		d, err := s.robot.MoveRad(id, cmd[id], dur)
		if err != nil {
			http.Error(w, err.Error(), http.StatusInternalServerError)
			return teff, false
		}
		if d > teff {
			teff = d
		}
	}
	if len(moves) > 0 {
		ids := make([]byte, 0, len(moves))
		goals := make(map[byte]float64, len(moves))
		for id, m := range moves {
			ids = append(ids, id)
			goals[id] = robot.TicksToRad(m.goal)
		}
		s.watch.powered(ids...)
		s.watch.command(kind, goals, teff)
	}
	deadline := s.cfg.writeDeadline(teff)
	for id := range moves {
		_, err := s.robot.WaitSettled(id, settleTol, deadline)
		if errors.Is(err, robot.ErrNotSettled) {
			http.Error(w, err.Error(), http.StatusGatewayTimeout)
			return teff, false
		} else if err != nil {
			http.Error(w, err.Error(), http.StatusInternalServerError)
			return teff, false
		}
	}
	return teff, true
}

func (s *Server) handleBody(w http.ResponseWriter, req *http.Request) {
	if s.robot == nil {
		http.Error(w, "no robot", http.StatusConflict)
		return
	}
	var body moveRequest
	if err := json.NewDecoder(req.Body).Decode(&body); err != nil {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	if !s.lockMove(w) {
		return
	}
	defer s.unlockMove()
	teff, ok := s.moveSingle(w, "body", map[byte]float64{bodyID: body.Rad}, time.Duration(body.Duration*float64(time.Second)))
	if !ok {
		return
	}
	now, err := s.robot.PresentPosition(bodyID)
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	if s.headGoal != nil {
		s.headGoal.bodyYaw = body.Rad
	}
	writeJSON(w, map[string]any{
		"present_ticks": now,
		"present_rad":   robot.TicksToRad(now),
		"duration":      teff.Seconds(),
	})
}

// antennaRequest moves either or both antennas; an omitted field leaves that
// antenna where it is.
type antennaRequest struct {
	Left     *float64 `json:"left"`
	Right    *float64 `json:"right"`
	Duration float64  `json:"duration"`
}

// antennaTorqueRequest powers either or both antennas; an omitted field leaves
// that antenna as it is.
type antennaTorqueRequest struct {
	Left  *bool `json:"left"`
	Right *bool `json:"right"`
}

func (s *Server) handleAntennas(w http.ResponseWriter, req *http.Request) {
	if s.robot == nil {
		http.Error(w, "no robot", http.StatusConflict)
		return
	}
	var body antennaRequest
	if err := json.NewDecoder(req.Body).Decode(&body); err != nil {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	if body.Left == nil && body.Right == nil {
		http.Error(w, "left or right required", http.StatusBadRequest)
		return
	}
	cmd := map[byte]float64{}
	if body.Right != nil {
		cmd[rightAntenna] = *body.Right
	}
	if body.Left != nil {
		cmd[leftAntenna] = *body.Left
	}
	if !s.lockMove(w) {
		return
	}
	defer s.unlockMove()
	// Both goals are written before settling is confirmed, so the pair starts together.
	dur := time.Duration(body.Duration * float64(time.Second))
	if _, ok := s.moveSingle(w, "antennas", cmd, dur); !ok {
		return
	}
	pose, err := s.antennaPose()
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	writeJSON(w, map[string]any{"pose": pose})
}

// antennaPose reports where both antennas are, in the terms a request uses, so a
// client that moved one of them can still track the pair.
func (s *Server) antennaPose() (map[string]any, error) {
	pose := make(map[string]any, 2)
	for name, id := range map[string]byte{"left": leftAntenna, "right": rightAntenna} {
		p, err := s.robot.PresentPosition(id)
		if err != nil {
			return nil, err
		}
		pose[name] = robot.TicksToRad(p)
	}
	return pose, nil
}

func (s *Server) handleAntennaTorque(w http.ResponseWriter, req *http.Request) {
	if s.robot == nil {
		http.Error(w, "no robot", http.StatusConflict)
		return
	}
	var body antennaTorqueRequest
	if err := json.NewDecoder(req.Body).Decode(&body); err != nil {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	cmd := map[byte]bool{}
	if body.Right != nil {
		cmd[rightAntenna] = *body.Right
	}
	if body.Left != nil {
		cmd[leftAntenna] = *body.Left
	}
	if len(cmd) == 0 {
		http.Error(w, "left or right required", http.StatusBadRequest)
		return
	}
	// Only a limp motor belongs in the polled set, so each antenna moves the
	// watcher on its own: powering one must not stop the other being watched.
	var on, off []byte
	for _, id := range []byte{rightAntenna, leftAntenna} {
		enable, ok := cmd[id]
		if !ok {
			continue
		}
		if err := s.robot.SetTorque(id, enable); err != nil {
			http.Error(w, err.Error(), http.StatusInternalServerError)
			return
		}
		if enable {
			on = append(on, id)
		} else {
			off = append(off, id)
		}
	}
	if len(on) > 0 {
		s.watch.powered(on...)
	}
	if len(off) > 0 {
		s.watch.setLimp(off...)
	}
	fmt.Fprintln(w, "ok")
}

// Body-yaw limits live in the library (robot.MaxRelYaw, robot.MaxBodyYaw).
const (
	maxHeadStep = 2.0 // rad; refuse a command that moves any leg further
	maxDuration = 10 * time.Second
)

var (
	kinOnce sync.Once
	kinInst *kin.Kin
	kinErr  error
)

func getKin() (*kin.Kin, error) {
	kinOnce.Do(func() { kinInst, kinErr = kin.New() })
	return kinInst, kinErr
}

type headRequest struct {
	X        float64  `json:"x"`
	Y        float64  `json:"y"`
	Z        float64  `json:"z"`
	Roll     float64  `json:"roll"`
	Pitch    float64  `json:"pitch"`
	Yaw      float64  `json:"yaw"`
	BodyYaw  *float64 `json:"body_yaw"`
	Duration float64  `json:"duration"`
}

// handleHeadGoto moves the whole head to an absolute pose. The library solves
// IK inside HeadMove, so the commanded joints are consistent by construction;
// the daemon solves it once more only to run the swing guard before committing.
// A per-leg delta guard refuses targets that would swing any leg more than
// maxHeadStep from where it is.
func (s *Server) handleHeadGoto(w http.ResponseWriter, req *http.Request) {
	if s.robot == nil {
		http.Error(w, "no robot", http.StatusConflict)
		return
	}
	var body headRequest
	if err := json.NewDecoder(req.Body).Decode(&body); err != nil {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	d := time.Duration(body.Duration * float64(time.Second))
	if d > maxDuration {
		http.Error(w, fmt.Sprintf("duration %s above cap %s", d, maxDuration), http.StatusBadRequest)
		return
	}
	if !s.lockMove(w) {
		return
	}
	defer s.unlockMove()

	present, err := s.robot.HeadPresent()
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	// body_yaw omitted means "keep the torso where it is", so a caller does not
	// have to read and echo the current yaw just to avoid spinning the body.
	bodyYaw := present[0]
	if body.BodyYaw != nil {
		bodyYaw = *body.BodyYaw
	}

	k, err := getKin()
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	pose := kin.PoseXYZRPY(body.X, body.Y, body.Z, body.Roll, body.Pitch, body.Yaw)
	want, err := k.IKSafe(pose, bodyYaw, robot.MaxRelYaw, robot.MaxBodyYaw)
	if errors.Is(err, kin.ErrUnreachable) {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	} else if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}

	if worst, bad := maxLegDelta(present, want); bad {
		http.Error(w, fmt.Sprintf("target swings a leg %.2f rad (cap %.2f); command a closer pose", worst, maxHeadStep), http.StatusConflict)
		return
	}

	goal := &headPose{pose: pose, bodyYaw: want[0]}
	q, nudges, residual, teff, moved := s.moveTo(w, "head/goto", want, goal, d, func() ([7]float64, []robot.Nudge, error) {
		return s.robot.HeadMove(pose, bodyYaw, d)
	})
	if !moved {
		return
	}
	// present_joints is read after the move so it says where the head ended up;
	// the pre-move reading is only what the guard was checked against.
	after, err := s.robot.HeadPresent()
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	writeJSON(w, headReport(q, present, after, nudges, residual, teff, goal))
}

// handleHeadMoveBy shifts the head by a pose delta, so a client never has to track
// the absolute pose. The base is the last commanded pose rather than a fresh FK of
// the encoders: the legs sag asymmetrically, and re-measuring it each press tilts
// every target a little more than the last. With nothing commanded yet it falls back
// to FK of the measured joints, which advances the shared kin seed, hence moveMu.
func (s *Server) handleHeadMoveBy(w http.ResponseWriter, req *http.Request) {
	if s.robot == nil {
		http.Error(w, "no robot", http.StatusConflict)
		return
	}
	var body headRequest
	if err := json.NewDecoder(req.Body).Decode(&body); err != nil {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}
	d := time.Duration(body.Duration * float64(time.Second))
	if d > maxDuration {
		http.Error(w, fmt.Sprintf("duration %s above cap %s", d, maxDuration), http.StatusBadRequest)
		return
	}
	if !s.lockMove(w) {
		return
	}
	defer s.unlockMove()

	present, err := s.robot.HeadPresent()
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	k, err := getKin()
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	base := s.headGoal
	if base == nil {
		base = &headPose{pose: k.PresentPose(present), bodyYaw: present[0]}
	}
	roll, pitch, yaw := kin.EulerXYZ(base.pose)
	target := kin.PoseXYZRPY(base.pose[3]+body.X, base.pose[7]+body.Y, base.pose[11]+body.Z,
		roll+body.Roll, pitch+body.Pitch, yaw+body.Yaw)

	bodyYaw := base.bodyYaw
	if body.BodyYaw != nil {
		bodyYaw += *body.BodyYaw
	}
	want, err := k.IKSafe(target, bodyYaw, robot.MaxRelYaw, robot.MaxBodyYaw)
	if errors.Is(err, kin.ErrUnreachable) {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	} else if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}

	if worst, bad := maxLegDelta(present, want); bad {
		http.Error(w, fmt.Sprintf("target swings a leg %.2f rad (cap %.2f); command a smaller delta", worst, maxHeadStep), http.StatusConflict)
		return
	}

	goal := &headPose{pose: target, bodyYaw: want[0]}
	q, nudges, residual, teff, moved := s.moveTo(w, "head/moveby", want, goal, d, func() ([7]float64, []robot.Nudge, error) {
		return s.robot.HeadMove(target, bodyYaw, d)
	})
	if !moved {
		return
	}
	after, err := s.robot.HeadPresent()
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	writeJSON(w, headReport(q, present, after, nudges, residual, teff, goal))
}

// moveTo glides the head with glide and waits for it to come to rest, writing
// the failure response itself: a bus error, or 504 when the head is still
// travelling at the deadline. moved=false means the caller must return. The
// glide is the clock, so dur is the effective duration. A head sagging a few
// ticks under gravity is at rest, and the caller decides whether that is close
// enough. goal is the pose q was solved for, remembered as the base of the next
// relative move; nil for a goal that is not an IK solution. want is the joint
// vector the glide is expected to command, announced before the glide so a
// watcher's claim on its own move has not expired by the time it lands.
func (s *Server) moveTo(w http.ResponseWriter, kind string, want [7]float64, goal *headPose, dur time.Duration, glide func() ([7]float64, []robot.Nudge, error)) ([7]float64, []robot.Nudge, int32, time.Duration, bool) {
	if dur <= 0 {
		dur = s.cfg.DefaultDuration
	}
	goals := make(map[byte]float64, len(robot.HeadIDs))
	for i, id := range robot.HeadIDs {
		goals[id] = want[i]
	}
	s.watch.powered(robot.HeadIDs[:]...)
	s.watch.command(kind, goals, dur)
	q, nudges, err := glide()
	if err != nil {
		s.headGoal = nil
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return q, nil, 0, dur, false
	}
	// The glide is done, so the head is commanded to q whatever the settle wait
	// reports, and a later relative move must build on q rather than on the pose
	// before it.
	s.headGoal = goal
	residual, atRest, err := s.waitRest(q, s.cfg.settleDeadline())
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return q, nudges, 0, dur, false
	}
	if !atRest && residual > settleTol {
		rep := map[string]any{
			"error": "head still moving at deadline", "residual_ticks": residual,
			"target_joints": q, "nudges": nudges,
		}
		if goal != nil {
			rep["pose"] = poseReport(goal.pose, q[0])
		}
		writeJSONStatus(w, http.StatusGatewayTimeout, rep)
		return q, nudges, residual, dur, false
	}
	return q, nudges, residual, dur, true
}

// waitRest polls until the residual stops changing (the head is at rest, possibly
// sagging short of goal), reaches the goal, or the deadline passes.
func (s *Server) waitRest(q [7]float64, budget time.Duration) (int32, bool, error) {
	deadline := time.Now().Add(budget)
	prev := int32(-1)
	stable := 0
	for {
		residual, err := s.robot.HeadResidual(q)
		if err != nil {
			return 0, false, err
		}
		if prev >= 0 && abs32(residual-prev) <= restStableTicks {
			stable++
		} else {
			stable = 0
		}
		atRest := stable >= 2
		if atRest || residual <= settleTol || time.Now().After(deadline) {
			return residual, atRest, nil
		}
		prev = residual
		time.Sleep(50 * time.Millisecond)
	}
}

// headReport is the body of a finished head move. goal is the pose q was solved
// for, echoed back so a relative client tracks the achieved pose; nil when q is
// not an IK solution (sleep).
func headReport(target, before, after [7]float64, nudges []robot.Nudge, residual int32, dur time.Duration, goal *headPose) map[string]any {
	rep := map[string]any{
		"target_joints": target, "present_joints": after,
		"present_before_joints": before, "nudges": nudges,
		"settled": residual <= settleTol, "residual_ticks": residual,
		"duration": dur.Seconds(),
	}
	if goal != nil {
		rep["pose"] = poseReport(goal.pose, target[0])
	}
	return rep
}

// poseReport is the achieved pose in request terms. The legs always reach the
// goal's orientation, so pitch/yaw are the goal's; only the torso can be pulled
// in by IKSafe, so torso is the commanded joint rather than the requested one.
func poseReport(pose kin.Mat4, torso float64) map[string]any {
	_, p, y := kin.EulerXYZ(pose)
	return map[string]any{"pitch": p, "yaw": y, "torso": torso}
}

// Predefined poses. Sleep's legs are the measured limp rest pose, owned by the
// library (robot.SleepJoints): holding it costs almost no torque, so cutting
// torque no longer lets the head drop the few degrees the preloaded official
// pose sprang back by. Home is the neutral IK solution and is computed.
// Antennas are [right, left].
var (
	sleepAntennas = [2]float64{-2.9, 2.9}
	homeAntennas  = [2]float64{-0.1745, 0.1745}
)

// homeJoints is the pose the official daemon calls INIT: IK of the identity head pose.
func homeJoints() ([7]float64, error) {
	k, err := getKin()
	if err != nil {
		return [7]float64{}, err
	}
	q, err := k.IK(kin.PoseXYZRPY(0, 0, 0, 0, 0, 0), 0)
	if err != nil {
		return [7]float64{}, err
	}
	return [7]float64{0, q[0], q[1], q[2], q[3], q[4], q[5]}, nil
}

// poseRequest is the optional body of the pose shortcuts.
type poseRequest struct {
	Duration float64 `json:"duration"`
}

func (s *Server) parsePoseDuration(w http.ResponseWriter, req *http.Request) (time.Duration, bool) {
	var body poseRequest
	if err := json.NewDecoder(req.Body).Decode(&body); err != nil && !errors.Is(err, io.EOF) {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return 0, false
	}
	d := time.Duration(body.Duration * float64(time.Second))
	if d == 0 {
		d = s.cfg.DefaultDuration
	}
	if d > maxDuration {
		http.Error(w, fmt.Sprintf("duration %s above cap %s", d, maxDuration), http.StatusBadRequest)
		return 0, false
	}
	return d, true
}

// handleHome stands the robot at the neutral pose. Every commanded leg position
// is within the swing guard of home, so one glide reaches it from anywhere.
func (s *Server) handleHome(w http.ResponseWriter, req *http.Request) {
	if s.robot == nil {
		http.Error(w, "no robot", http.StatusConflict)
		return
	}
	d, ok := s.parsePoseDuration(w, req)
	if !ok {
		return
	}
	home, err := homeJoints()
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	if !s.lockMove(w) {
		return
	}
	defer s.unlockMove()

	before, err := s.robot.HeadPresent()
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	if worst, bad := maxLegDelta(before, home); bad {
		http.Error(w, fmt.Sprintf("target swings a leg %.2f rad (cap %.2f)", worst, maxHeadStep), http.StatusConflict)
		return
	}
	goal := &headPose{pose: kin.Identity()}
	q, nudges, residual, teff, moved := s.moveTo(w, "home", home, goal, d, func() ([7]float64, []robot.Nudge, error) {
		return s.robot.HeadMove(kin.Identity(), 0, d)
	})
	if !moved {
		return
	}
	if late, _, err := s.parkAntennas("home", homeAntennas, d); err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	} else if late != "" {
		http.Error(w, late+" did not reach its goal", http.StatusGatewayTimeout)
		return
	}
	after, err := s.robot.HeadPresent()
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	writeJSON(w, headReport(q, before, after, nudges, residual, teff, goal))
}

// handleSleep lies the robot down and cuts torque, leaving it limp like a fresh
// boot. The sleep pose can sit further than the guard allows from a cranked
// head, so the move routes through home, which is always within reach. Once the
// move is committed, torque is cut on every exit path — a stall or a fold that
// stops short is reported, but never leaves the robot powered.
func (s *Server) handleSleep(w http.ResponseWriter, req *http.Request) {
	if s.robot == nil {
		http.Error(w, "no robot", http.StatusConflict)
		return
	}
	d, ok := s.parsePoseDuration(w, req)
	if !ok {
		return
	}
	if !s.lockMove(w) {
		return
	}
	defer s.unlockMove()

	before, err := s.robot.HeadPresent()
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	var home [7]float64
	if _, bad := maxLegDelta(before, robot.SleepJoints); bad {
		home, err = homeJoints()
		if err != nil {
			http.Error(w, err.Error(), http.StatusInternalServerError)
			return
		}
		if worst, bad := maxLegDelta(before, home); bad {
			http.Error(w, fmt.Sprintf("target swings a leg %.2f rad (cap %.2f)", worst, maxHeadStep), http.StatusConflict)
			return
		}
	}

	// Committed: from here the robot ends limp, whatever the moves report. A limp
	// head has no commanded pose for a relative move to build on.
	defer func() {
		s.headGoal = nil
		for _, m := range robot.Motors {
			_ = s.robot.SetTorque(m.ID, false)
		}
		s.watch.setLimp(allIDs()...)
	}()

	if home != ([7]float64{}) {
		if _, _, _, _, moved := s.moveTo(w, "sleep", home, &headPose{pose: kin.Identity()}, d, func() ([7]float64, []robot.Nudge, error) {
			return s.robot.HeadMove(kin.Identity(), 0, d)
		}); !moved {
			return
		}
		before, err = s.robot.HeadPresent()
		if err != nil {
			http.Error(w, err.Error(), http.StatusInternalServerError)
			return
		}
	}
	// The sleep pose is measured rather than solved, so it is not a pose a
	// relative move can build on.
	q, nudges, residual, teff, moved := s.moveTo(w, "sleep", robot.SleepJoints, nil, d, func() ([7]float64, []robot.Nudge, error) {
		return s.robot.SleepMove(d)
	})
	if !moved {
		return
	}
	late, _, err := s.parkAntennas("sleep", sleepAntennas, d)
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	after, err := s.robot.HeadPresent()
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	out := headReport(q, before, after, nudges, residual, teff, nil)
	out["torque_on"] = false
	if late != "" {
		out["antenna_warning"] = late + " stopped short of its folded goal"
	}
	writeJSON(w, out)
}

// parkAntennas drives both antennas to [right, left] over dur, then waits for
// the pair. It returns the name of an antenna that stopped short of goal (""
// when both settled), the duration the move takes, and a bus error.
func (s *Server) parkAntennas(kind string, rad [2]float64, dur time.Duration) (string, time.Duration, error) {
	if dur <= 0 {
		dur = s.cfg.DefaultDuration
	}
	ids := [2]byte{rightAntenna, leftAntenna}
	goals := map[byte]float64{rightAntenna: rad[0], leftAntenna: rad[1]}
	s.watch.powered(rightAntenna, leftAntenna)
	s.watch.command(kind, goals, dur)
	var teff time.Duration
	for i, id := range ids {
		d, err := s.robot.MoveRad(id, rad[i], dur)
		if err != nil {
			return "", teff, err
		}
		if d > teff {
			teff = d
		}
	}
	deadline := s.cfg.writeDeadline(teff)
	late := ""
	for _, id := range ids {
		_, err := s.robot.WaitSettled(id, settleTol, deadline)
		switch {
		case errors.Is(err, robot.ErrNotSettled):
			if late == "" {
				late, _ = robot.MotorName(id)
			}
		case err != nil:
			return "", teff, err
		}
	}
	return late, teff, nil
}

// lockMove takes the single move slot; a request arriving while another move is
// running is refused immediately, with the current positions to act on.
func (s *Server) lockMove(w http.ResponseWriter) bool {
	if s.moveMu.TryLock() {
		s.watch.busy.Add(1)
		return true
	}
	writeJSONStatus(w, http.StatusLocked, map[string]any{
		"error": "move in progress", "motors": s.robot.Scan(),
	})
	return false
}

func (s *Server) unlockMove() {
	s.watch.busy.Add(-1)
	s.moveMu.Unlock()
}

func abs32(v int32) int32 {
	if v < 0 {
		return -v
	}
	return v
}

func allIDs() []byte {
	ids := make([]byte, 0, len(robot.Motors))
	for _, m := range robot.Motors {
		ids = append(ids, m.ID)
	}
	return ids
}

func writeJSONStatus(w http.ResponseWriter, code int, v any) {
	w.Header().Set("Content-Type", "application/json")
	w.WriteHeader(code)
	_ = json.NewEncoder(w).Encode(v)
}

// maxLegDelta reports the largest stewart-leg swing between two joint vectors.
// Body yaw is excluded: the cap exists because the six legs drive one rigid
// plate and can bind, which does not apply to the single torso motor.
func maxLegDelta(from, to [7]float64) (float64, bool) {
	var worst float64
	for i := 1; i < len(from); i++ {
		if d := math.Abs(to[i] - from[i]); d > worst {
			worst = d
		}
	}
	return worst, worst > maxHeadStep
}

func writeJSON(w http.ResponseWriter, v any) {
	w.Header().Set("Content-Type", "application/json")
	json.NewEncoder(w).Encode(v)
}
