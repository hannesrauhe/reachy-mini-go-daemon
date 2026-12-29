package agent

import (
	"context"
	"encoding/base64"
	"fmt"
	"log"
	"math"
	"strconv"
	"time"
)

// Antenna geometry, derived rather than guessed. The antennas are mounted
// mirrored, so one physical swing is opposite signs on the two motors. Solving
// that from the daemon's own poses: home is (right -0.1745, left +0.1745) and
// sleep is (right -3.05, left +3.05), both of which are one shared deflection,
// and sleep's is negative and folded down. So a shared deflection d maps as
// below and positive d means up.
const (
	homeRightRad = -0.1745
	homeLeftRad  = +0.1745
	droopDeg     = -164.7 // both antennas folded, as /sleep leaves them
)

// antennaRad turns one shared up-deflection into the two motor angles. The
// antennas are mounted mirrored, so a shared physical swing is opposite signs:
// home is (right -0.1745, left +0.1745) and sleep is (right -3.05, left +3.05),
// both a single deflection, and sleep's is negative and folded down. So positive
// d means up. Returned in the order the request body is filled: left, right.
func antennaRad(upDeg float64) (left, right float64) {
	d := upDeg * math.Pi / 180
	return homeLeftRad - d, homeRightRad + d
}

// Tool is what the model can do. Everything it can say about the head is a
// delta: absolute head yaw is a world orientation the model has no way to track,
// and the daemon already owns the pose the deltas build on.
type Tools struct {
	client   *Client
	sense    *Sense
	notices  *Notices
	memory   *Memory
	log      *log.Logger
	lookWide int
	started  time.Time

	pose *poseState
}

type poseState struct {
	PitchDeg float64 `json:"pitch_deg"`
	YawDeg   float64 `json:"yaw_deg"`
	TorsoDeg float64 `json:"torso_deg"`
	Asleep   bool    `json:"asleep"`
}

func NewTools(client *Client, sense *Sense, notices *Notices, memory *Memory, logger *log.Logger, lookWide int) *Tools {
	return &Tools{client: client, sense: sense, notices: notices, memory: memory, log: logger,
		lookWide: lookWide, started: time.Now(), pose: &poseState{}}
}

// Result is a tool's answer plus an optional frame to show the model. A tool
// result message can only hold text, so an image travels as a follow-up user
// message instead.
type Result struct {
	Text  string
	Image []byte
	Pose  Fact // the heading a returned frame was taken from
}

func (t *Tools) Defs() []Tool {
	return []Tool{
		{
			Name: "say",
			Description: "Write one short line on the robot's screen. This is the only way to " +
				"communicate: there is no sound. One sentence, under 100 characters.",
			Params: obj(map[string]any{
				"text": str("What to show. Short."),
				"tone": map[string]any{"type": "string", "enum": []string{"ok", "warn", "bad"},
					"description": "Colour of the line. Default ok."},
			}, []string{"text"}),
		},
		{
			Name: "look",
			Description: "Take a photograph and see it. The camera is mounted on the head, so the " +
				"picture shows whatever the head is currently facing.",
			Params: obj(map[string]any{
				"question": str("What you want to work out from the picture."),
			}, nil),
		},
		{
			Name: "move_head",
			Description: "Tilt or turn the head and torso by an amount, in degrees. All values are " +
				"relative to where the head is now, so a positive yaw turns one way and a negative " +
				"the other; repeat the call to go further. The neck turns up to about 40 degrees on " +
				"its own and the torso carries the rest of a large turn.",
			Params: obj(map[string]any{
				"pitch_deg": map[string]any{"type": "number", "description": "Nose up is positive. About +/-20 is the range."},
				"yaw_deg":   map[string]any{"type": "number", "description": "Turning left is positive. About +/-180 total is reachable by turning the torso too."},
				"duration":  glide(),
			}, nil),
		},
		{
			Name: "antenna_pose",
			Description: "Move the two antennas. They are the two flexible whiskers on the sides of " +
				"the head and they express mood. Give either a named pose or an up angle.",
			Params: obj(map[string]any{
				"preset": map[string]any{"type": "string", "enum": []string{"up", "droop", "waggle"},
					"description": "up = raised, as after waking. droop = folded down, as in sleep. waggle = both tilted up about 44 degrees."},
				"up_deg":   map[string]any{"type": "number", "description": "Both antennas swung together, in degrees above neutral. 0 is neutral, 0 to -165 folds them down, positive raises them."},
				"duration": glide(),
			}, nil),
		},
		{
			Name:        "home",
			Description: "Stand the robot up at its neutral pose: torso straight, head level, antennas raised. Do this before moving a robot that is asleep.",
			Params:      obj(map[string]any{"duration": glide()}, nil),
		},
		{
			Name:        "sleep",
			Description: "Fold the robot into its resting pose and cut power to the motors, so it is limp and safe. It cannot move again until it goes home.",
			Params:      obj(map[string]any{"duration": glide()}, nil),
		},
		{
			Name:        "get_state",
			Description: "Read where every motor actually is, and whether the robot is powered.",
			Params:      obj(map[string]any{}, nil),
		},
		{
			Name: "clock",
			Description: "Read the current date and time. You have no other sense of time passing: " +
				"use this before saying anything about when something happened.",
			Params: obj(map[string]any{}, nil),
		},
		{
			Name: "remember",
			Description: "Write one short fact into a memory slot, overwriting whatever was there. " +
				"Slot numbers never change, so writing over one is how you correct it. Pass empty " +
				"fact to clear a slot. Each write is stamped with the time and the direction your " +
				"head was pointing.",
			Params: obj(map[string]any{
				"slot": map[string]any{"type": "integer",
					"description": "Which slot to write, counted from 1. Any slot you were given, or a free one."},
				"fact": str("One fact, one sentence. Who or what is where, what you learned."),
			}, []string{"slot", "fact"}),
		},
	}
}

func obj(props map[string]any, required []string) map[string]any {
	o := map[string]any{"type": "object", "properties": props, "additionalProperties": false}
	if len(required) > 0 {
		o["required"] = required
	}
	return o
}

func str(desc string) map[string]any {
	return map[string]any{"type": "string", "description": desc}
}

func glide() map[string]any {
	return map[string]any{"type": "number", "minimum": 0.1, "maximum": 10,
		"description": "Glide time in seconds; longer is slower. Omit for the default."}
}

// Run dispatches one call. An error here is a real fault; a refused move comes
// back as a Result carrying the daemon's own explanation.
func (t *Tools) Run(ctx context.Context, name string, args map[string]any) (Result, error) {
	switch name {
	case "say":
		return t.say(args), nil
	case "look":
		return t.look(ctx, args)
	case "move_head":
		return t.moveHead(ctx, args)
	case "antenna_pose":
		return t.antennas(ctx, args)
	case "home":
		return t.shortcut(ctx, "/home", args, false)
	case "sleep":
		return t.shortcut(ctx, "/sleep", args, true)
	case "get_state":
		return t.state(ctx)
	case "clock":
		return t.clock(), nil
	case "remember":
		fact, _ := args["fact"].(string)
		n, _ := num(args["slot"])
		return Result{Text: t.memory.Write(int(n), fact, t.whereIAm())}, nil
	}
	return Result{Text: `{"error":"unknown tool"}`}, nil
}

// whereIAm is the pose a memory is filed under: the last one commanded, the same
// base the daemon solves relative moves from.
func (t *Tools) whereIAm() Fact {
	return Fact{Pitch: t.pose.PitchDeg, Yaw: t.pose.YawDeg, Torso: t.pose.TorsoDeg}
}

func (t *Tools) clock() Result {
	now := time.Now() // time.Local, so the container's TZ is what the model hears
	return Result{Text: mustJSON(map[string]any{
		"local":      now.Format("2006-01-02 15:04:05 MST"),
		"weekday":    now.Format("Monday"),
		"utc":        time.Now().UTC().Format(time.RFC3339),
		"uptime_s":   int64(time.Since(t.started).Seconds()),
		"since_last": t.sense.SinceWake().String(),
	})}
}

func (t *Tools) say(args map[string]any) Result {
	text, _ := args["text"].(string)
	tone, _ := args["tone"].(string)
	if !t.notices.Set(text, tone) {
		return Result{Text: `{"shown":false,"reason":"too soon after the last message"}`}
	}
	return Result{Text: `{"shown":true}`}
}

func (t *Tools) look(ctx context.Context, args map[string]any) (Result, error) {
	frame, err := t.client.Snapshot(ctx, t.lookWide, 70)
	if err != nil {
		return Result{Text: fmt.Sprintf(`{"error":%q}`, err.Error())}, nil
	}
	q, _ := args["question"].(string)
	note := "the picture is attached"
	if q != "" {
		note = "answering: " + q
	}
	return Result{
		Text:  fmt.Sprintf(`{"taken":true,"note":%q}`, note),
		Image: frame,
		Pose:  t.whereIAm(),
	}, nil
}

func (t *Tools) moveHead(ctx context.Context, args map[string]any) (Result, error) {
	if t.pose.Asleep {
		return Result{Text: `{"moved":false,"reason":"the robot is asleep; call home first"}`}, nil
	}
	body := map[string]any{}
	for key, name := range map[string]string{"pitch_deg": "pitch", "yaw_deg": "yaw"} {
		if v, ok := num(args[key]); ok {
			body[name] = v * math.Pi / 180
		}
	}
	if len(body) == 0 {
		return Result{Text: `{"moved":false,"reason":"no angle given"}`}, nil
	}
	addDuration(body, args)

	t.sense.ExpectMove("head/moveby", 1)
	reply, err := t.client.Post(ctx, "/head/moveby", body)
	if err != nil {
		return Result{}, err
	}
	return t.reportMove("head", reply), nil
}

func (t *Tools) antennas(ctx context.Context, args map[string]any) (Result, error) {
	body := map[string]any{}
	switch preset, _ := args["preset"].(string); preset {
	case "up":
		body["left"], body["right"] = antennaRad(0)
	case "droop":
		body["left"], body["right"] = antennaRad(droopDeg)
	case "waggle":
		body["left"], body["right"] = antennaRad(44)
	case "":
		if up, ok := num(args["up_deg"]); ok {
			body["left"], body["right"] = antennaRad(up)
		}
	default:
		return Result{Text: fmt.Sprintf(`{"moved":false,"reason":%q}`, "unknown preset "+preset)}, nil
	}
	if _, ok := body["left"]; !ok {
		return Result{Text: `{"moved":false,"reason":"give preset or up_deg"}`}, nil
	}
	addDuration(body, args)

	t.sense.ExpectMove("antennas", 1)
	reply, err := t.client.Post(ctx, "/antennas", body)
	if err != nil {
		return Result{}, err
	}
	if !reply.OK() {
		return Result{Text: compact(reply)}, nil
	}
	return Result{Text: compact(reply)}, nil
}

func (t *Tools) shortcut(ctx context.Context, path string, args map[string]any, asleep bool) (Result, error) {
	body := map[string]any{}
	if d, ok := num(args["duration"]); ok {
		body["duration"] = d
	}
	// Home and Sleep each write the head and then the antennas, so each causes
	// two command events of the same kind.
	t.sense.ExpectMove(kindOf(path), 2)
	reply, err := t.client.Post(ctx, path, body)
	if err != nil {
		return Result{}, err
	}
	if reply.OK() {
		t.pose.Asleep = asleep
		if asleep {
			t.pose = &poseState{Asleep: true}
		}
	}
	return t.reportMove(path, reply), nil
}

func kindOf(path string) string {
	if path == "/home" {
		return "home"
	}
	return "sleep"
}

func (t *Tools) state(ctx context.Context) (Result, error) {
	reply, err := t.client.Get(ctx, "/motors")
	if err != nil {
		return Result{}, err
	}
	if reply.Status != 200 {
		return Result{Text: compact(reply)}, nil
	}
	type motor struct {
		Name   string  `json:"name"`
		Rad    float64 `json:"present_rad"`
		Torque bool    `json:"torque_on"`
		Online bool    `json:"online"`
	}
	var motors []motor
	if err := decode(reply.Raw, &motors); err != nil {
		return Result{Text: compact(reply)}, nil
	}
	out := map[string]any{"torque_on": false}
	list := make([]map[string]any, 0, len(motors))
	for _, m := range motors {
		if !m.Online {
			continue
		}
		if m.Torque {
			out["torque_on"] = true
		}
		// The stewart legs are one rigid plate; their angles mean nothing to a
		// reader that cannot solve the geometry, and they are most of the noise.
		if len(m.Name) > 7 && m.Name[:7] == "stewart" {
			continue
		}
		list = append(list, map[string]any{
			"name": m.Name, "deg": round1(m.Rad * 180 / math.Pi), "torque_on": m.Torque,
		})
	}
	out["motors"] = list
	return Result{Text: mustJSON(out)}, nil
}

// reportMove turns a daemon reply into what the model can use. The full reply
// carries seven joint angles and a nudge list, which is noise; the pose it ended
// up at and whether it stopped short are the whole story.
func (t *Tools) reportMove(what string, reply Reply) Result {
	if !reply.OK() {
		return Result{Text: compact(reply)}
	}
	out := map[string]any{"moved": true}
	if pose, ok := reply.Body["pose"].(map[string]any); ok {
		rad := func(k string) float64 { v, _ := pose[k].(float64); return v }
		t.pose = &poseState{
			PitchDeg: round1(rad("pitch") * 180 / math.Pi),
			YawDeg:   round1(rad("yaw") * 180 / math.Pi),
			TorsoDeg: round1(rad("torso") * 180 / math.Pi),
		}
		out["pose"] = t.pose
	}
	if v, ok := reply.Body["pose"].(map[string]any); ok && v["left"] != nil {
		out["antennas"] = v
	}
	if settled, ok := reply.Body["settled"].(bool); ok {
		out["settled"] = settled
		if !settled {
			out["residual_ticks"] = reply.Body["residual_ticks"]
			out["note"] = "it stopped short of the goal, which is normal under gravity"
		}
	}
	if reply.Status == 504 {
		out["note"] = "it was still moving when the daemon stopped waiting"
	}
	out["what"] = what
	return Result{Text: mustJSON(out)}
}

// ImagePart wraps a frame the way a chat endpoint expects an inline image.
func ImagePart(frame []byte) Part {
	return Part{Type: "image_url", ImageURL: &struct {
		URL string `json:"url"`
	}{URL: "data:image/jpeg;base64," + base64.StdEncoding.EncodeToString(frame)}}
}

func addDuration(body, args map[string]any) {
	if d, ok := num(args["duration"]); ok {
		body["duration"] = d
	}
}

func num(v any) (float64, bool) {
	switch n := v.(type) {
	case float64:
		return n, true
	case int:
		return float64(n), true
	case string:
		f, err := strconv.ParseFloat(n, 64)
		return f, err == nil
	}
	return 0, false
}

func round1(f float64) float64 { return math.Round(f*10) / 10 }

func abs(f float64) float64 {
	if f < 0 {
		return -f
	}
	return f
}
