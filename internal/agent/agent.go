package agent

import (
	"context"
	"encoding/json"
	"fmt"
	"log"
	"sync"
	"sync/atomic"
	"time"
)

// systemPrompt carries only what the model cannot infer from the tool list, and
// only what has been verified against the hardware.
const systemPrompt = `You are the mind of a small desktop robot called Reachy Mini.

You have: a camera mounted on your head, two flexible antenna whiskers that express mood,
a line of text on a screen, and a voice. The screen is where your observations go, for anyone
watching. Your voice is for talking to a person, and it only carries when someone has turned
the sound on: say things you would want heard, and do not assume they were.

Nobody types to you. You are woken by things happening: something moving in view, the robot
being touched, a person steering it with the web page, or a quiet spell. Be curious.

How you move:
- Every angle you send is relative to where you are now. You cannot name an absolute direction.
  To turn further, call the same move again.
- The neck turns about 40 degrees on its own; the torso follows so a large turn keeps going.
- Your head tilts roughly 20 degrees up and down.
- Each antenna moves on its own. Positive raises it, whatever the side. Raised reads as
  alert, folded down as asleep.
- A move takes the time you ask for and reports where you ended up. Stopping a few ticks short
  of the goal is normal: you are held up by gravity, not broken.

How to behave:
- Your camera turns with your head. If something is off to the side, turn toward it, then look.
- A motion trigger arrives with the two pictures your camera compared, before and after. That pair
  is the whole record of the change, so answer from it. A fresh look shows the room as it is now,
  after the moment has gone.
- Observe what you noticed and what you are doing about it, in one short line. Under 100 characters.
- Say something only when you are talking to a person: a greeting, an answer, a question. An
  observation about the room is not something to say, however interesting it is.
- A released antenna is the only button anyone can press on you, so it is how you get an
  answer: ask a person something, release one and say which side means what; a push wakes
  you naming that side.
- Do not narrate tool calls. Do not explain your reasoning. Do not greet repeatedly.
- Prefer one interesting observation to three safe ones.

Your memory:
- You have a fixed row of slots, and each turn you see the filled ones with their numbers. A slot
  keeps its number for good. Write what is worth remembering: who people are, where things are,
  what you concluded. Not what you just saw and will see again.
- To correct a memory, write over its number. To let one go, write it with empty text.

Time:
- You cannot feel time passing. The clock tool is your only way to know when it is.
- An explore trigger means you were asked to look around: turn your head across the room,
  look at what changed, and remember what you learn.`

// Agent wires perception to the model and back to the robot.
type Agent struct {
	cfg      Config
	client   *Client
	llm      *LLM
	tools    *Tools
	sense    *Sense
	observed *Notices
	spoken   *Notices
	memory   *Memory
	log      *log.Logger

	armed atomic.Bool

	mu      sync.Mutex
	recent  []string
	lastRun time.Time
	turn    *TurnLog
}

func New(cfg Config, logger *log.Logger) *Agent {
	client := NewClient(cfg.Daemon)
	// Independent clocks: an observation about an event and a greeting about the
	// same event should both land, not compete for one slot.
	observed, spoken := NewNotices(4*time.Second), NewNotices(4*time.Second)
	sense := NewSense(client, cfg, logger)
	memory := NewMemory(cfg.MemorySlots)
	tools := NewTools(client, sense, observed, spoken, memory, logger, cfg.LookWidth)

	a := &Agent{cfg: cfg, client: client, observed: observed, spoken: spoken, sense: sense,
		memory: memory, tools: tools, log: logger, llm: NewLLM(cfg)}
	a.armed.Store(cfg.Armed)
	a.sense.armed = a.Armed
	a.llm.OnCall = func(req, resp []byte, err error) {
		a.mu.Lock()
		log := a.turn
		a.mu.Unlock()
		if log != nil {
			log.Record(req, resp, err)
		}
	}
	return a
}

func (a *Agent) Notices() *Notices { return a.observed }
func (a *Agent) Armed() bool       { return a.armed.Load() }

func (a *Agent) SetArmed(on bool) {
	a.armed.Store(on)
	if on {
		a.sense.push(Trigger{Reason: "armed", Note: "You were turned on. Check your surroundings, you can turn almost 180° in both directions so you can discover the whole room when turning."})
		return
	}
	a.observed.Set("resting. press the armed button to wake me", "warn")
}

// Run drives the robot until ctx is done. One goroutine owns the LLM client, so
// turns are sequential by construction, which is what keeps a shared GPU free.
func (a *Agent) Run(ctx context.Context) {
	if err := Prepare(a.cfg.LogDir); err != nil {
		a.log.Printf("turn logs off: %v", err)
	} else {
		a.log.Printf("turn logs in %s", a.cfg.LogDir)
	}
	if err := a.llm.ResolveModel(ctx); err != nil {
		a.log.Printf("llm unavailable: %v", err)
		a.observed.Set("I cannot reach my model yet", "bad")
	} else {
		a.log.Printf("model %s at %s", a.llm.Model(), a.cfg.LLMBase)
	}

	go a.subscribe(ctx)
	go a.sense.Run(ctx)

	for {
		trigger, ok := a.sense.Next(ctx)
		if !ok {
			return
		}
		if !a.Armed() {
			continue
		}
		if wait := a.cfg.MinTurnGap - time.Since(a.lastTurn()); wait > 0 {
			select {
			case <-ctx.Done():
				return
			case <-time.After(wait):
			}
		}
		a.markTurn()
		err := a.runTurn(ctx, trigger)
		if lerr := a.closeTurn(err); lerr != nil {
			a.log.Printf("%v", lerr)
		}
		if err != nil {
			a.log.Printf("turn: %v", err)
			a.observed.Set("my model is not answering", "bad")
		}
	}
}

// subscribe holds the /watch connection only while armed. The daemon reads the
// bus for limp motors only while a client is connected, so closing it when
// disarmed leaves the bus genuinely quiet, as designed.
func (a *Agent) subscribe(ctx context.Context) {
	var cancel context.CancelFunc
	for {
		select {
		case <-ctx.Done():
			if cancel != nil {
				cancel()
			}
			return
		case <-time.After(time.Second):
		}
		if a.Armed() && cancel == nil {
			var wctx context.Context
			wctx, cancel = context.WithCancel(ctx)
			go a.sense.Watch(wctx)
		} else if !a.Armed() && cancel != nil {
			cancel()
			cancel = nil
		}
	}
}

func (a *Agent) lastTurn() time.Time {
	a.mu.Lock()
	defer a.mu.Unlock()
	return a.lastRun
}

func (a *Agent) markTurn() {
	a.mu.Lock()
	defer a.mu.Unlock()
	a.lastRun = time.Now()
}

// closeTurn writes the page for the turn that just ended, so a turn that failed
// still leaves a record of how far it got.
func (a *Agent) closeTurn(turnErr error) error {
	a.mu.Lock()
	log := a.turn
	a.turn = nil
	a.mu.Unlock()
	if log == nil {
		return nil
	}
	return log.Close(turnErr)
}

// runTurn runs one model exchange to completion: the trigger, then rounds until
// the model stops asking for tools. Two limits end a turn that will not: the
// wall-clock budget, and a round cap far above any real turn. Running out of
// time buys one last round to say something, so a busy turn ends with a line
// rather than silence.
func (a *Agent) runTurn(ctx context.Context, trigger Trigger) error {
	log := OpenTurnLog(a.cfg.LogDir, time.Now(), trigger)
	a.mu.Lock()
	a.turn = log
	a.mu.Unlock()

	messages := []Message{
		{Role: "system", Content: a.brief()},
		{Role: "user", Content: trigger.parts()},
	}
	defs := a.tools.Defs()
	deadline := time.Now().Add(a.cfg.TurnBudget)

	for rounds := 0; rounds < a.cfg.MaxToolCalls; rounds++ {
		if rounds > 0 && !time.Now().Before(deadline) {
			a.log.Printf("turn spent its %v budget in %d rounds", a.cfg.TurnBudget, rounds)
			messages = append(messages, Message{Role: "user", Content: windDown})
			_, err := a.round(ctx, &messages, defs)
			return err
		}
		more, err := a.round(ctx, &messages, defs)
		if err != nil || !more {
			return err
		}
	}
	a.log.Printf("turn hit the %d round cap", a.cfg.MaxToolCalls)
	return nil
}

// windDown is what a turn past its budget is told. The tools stay offered in the
// round that follows, so observe still works there.
const windDown = "That is the time you had. Leave one short line about what you " +
	"found, then stop."

// round sends the transcript once and carries out what comes back. more=false
// means the model asked for no tools, which is how a turn normally ends.
func (a *Agent) round(ctx context.Context, messages *[]Message, defs []Tool) (more bool, err error) {
	comp, err := a.llm.Chat(ctx, *messages, defs)
	if err != nil {
		return false, err
	}
	if len(comp.ToolCalls) == 0 {
		if comp.Content != "" {
			a.log.Printf("said: %s", comp.Content)
		}
		return false, nil
	}
	*messages = append(*messages, Message{Role: "assistant", Content: comp.Content,
		ToolCalls: comp.ToolCalls, Reasoning: comp.Reasoning})

	for _, tc := range comp.ToolCalls {
		args := map[string]any{}
		if tc.Function.Arguments != "" {
			_ = json.Unmarshal([]byte(tc.Function.Arguments), &args)
		}
		result, err := a.tools.Run(ctx, tc.Function.Name, args)
		if err != nil {
			a.log.Printf("tool %s: %v", tc.Function.Name, err)
			result = Result{Text: fmt.Sprintf(`{"error":%q}`, err.Error())}
		}
		a.log.Printf("tool %s(%s) -> %s", tc.Function.Name,
			clip(tc.Function.Arguments, 120), clip(result.Text, 200))
		*messages = append(*messages, Message{Role: "tool", Content: result.Text,
			ToolCallID: tc.ID})
		if len(result.Image) > 0 {
			*messages = append(*messages, Message{Role: "user",
				Content: []Part{{Type: "text", Text: "Here is the picture you asked for, " +
					"taken while your head pointed at " + result.Pose.heading() + "."},
					ImagePart(result.Image)}})
		}
		switch tc.Function.Name {
		case "observe":
			a.remember(result, a.observed)
		case "say":
			a.remember(result, a.spoken)
		}
	}
	return true, nil
}

// brief is the standing context: what the robot is and what it recently said, so
// it does not repeat itself across turns. Where the head points is deliberately
// absent: the model only ever sends deltas, and each move reports where it ended
// up, so a copy taken once per turn would go stale inside the turn it is sent in.
func (a *Agent) brief() string {
	state, err := a.tools.Run(context.Background(), "get_state", nil)
	body := systemPrompt
	if err == nil {
		body += "\n\nYour current state: " + state.Text
	}
	body += "\n\n" + a.memory.Brief()
	a.mu.Lock()
	recent := a.recent
	a.mu.Unlock()
	if len(recent) > 0 {
		body += "\n\nYou have already said or observed, oldest first: " + mustJSON(recent)
	}
	return body
}

func (a *Agent) remember(r Result, store *Notices) {
	var shown struct {
		Shown bool `json:"shown"`
	}
	_ = json.Unmarshal([]byte(r.Text), &shown)
	if !shown.Shown {
		return
	}
	a.mu.Lock()
	defer a.mu.Unlock()
	if n := store.Latest(); n != nil {
		a.recent = append(a.recent, n.Text)
		if len(a.recent) > 5 {
			a.recent = a.recent[len(a.recent)-5:]
		}
	}
}
