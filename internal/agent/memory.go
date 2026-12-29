package agent

import (
	"fmt"
	"strings"
	"sync"
	"time"
)

// factMax keeps one fact to about a line, so a full memory cannot crowd out the
// picture the model asked for.
const factMax = 120

// Fact is one memory. The angles are where the head pointed when it was stored:
// the camera rides the head, so that is the only position a memory can have.
type Fact struct {
	Text  string    `json:"text"`
	At    time.Time `json:"at"`
	Pitch float64   `json:"pitch_deg"`
	Yaw   float64   `json:"yaw_deg"`
	Torso float64   `json:"torso_deg"`
}

// heading is how the model is told where the head pointed: the same three angles
// a move reports back, so both read alike.
func (f Fact) heading() string {
	return fmt.Sprintf("pitch %.1f, yaw %.1f, torso %.1f", f.Pitch, f.Yaw, f.Torso)
}

// Memory is the model's short memory: a fixed row of slots, all empty to begin
// with. A slot keeps its number for the life of the process.
type Memory struct {
	mu    sync.Mutex
	slots []Fact
	now   func() time.Time
}

func NewMemory(max int) *Memory {
	if max < 1 {
		max = 10
	}
	return &Memory{slots: make([]Fact, max), now: time.Now}
}

// Write overwrites one numbered slot; empty text clears it. The answer names what
// stood there, so a wrong number shows up in the same turn.
func (m *Memory) Write(slot int, fact string, where Fact) string {
	fact = strings.Join(strings.Fields(fact), " ")
	if len(fact) > factMax {
		fact = strings.ToValidUTF8(fact[:factMax], "")
	}

	m.mu.Lock()
	defer m.mu.Unlock()
	if slot < 1 || slot > len(m.slots) {
		return fmt.Sprintf(`{"ok":false,"reason":"there is no slot %d, there are %d"}`, slot, len(m.slots))
	}
	out := map[string]any{"slot": slot, "was": m.slots[slot-1].Text}
	if fact == "" {
		m.slots[slot-1] = Fact{}
		out["cleared"] = true
	} else {
		where.Text = fact
		where.At = m.now()
		m.slots[slot-1] = where
	}
	out["used"], out["of"] = m.usedLocked(), len(m.slots)
	return mustJSON(out)
}

func (m *Memory) usedLocked() int {
	n := 0
	for _, f := range m.slots {
		if f.Text != "" {
			n++
		}
	}
	return n
}

// Slots answers every slot in order, empty ones included, so a fact's index is its
// number and never changes.
func (m *Memory) Slots() []Fact {
	m.mu.Lock()
	defer m.mu.Unlock()
	return append(make([]Fact, 0, len(m.slots)), m.slots...)
}

func (m *Memory) Max() int { return len(m.slots) }

// Brief is the memory as it stands at the start of every turn: every filled slot
// with its fixed number, when it was stored and where the head pointed.
func (m *Memory) Brief() string {
	slots := m.Slots()
	filled := make([]map[string]any, 0, len(slots))
	for i, f := range slots {
		if f.Text == "" {
			continue
		}
		filled = append(filled, map[string]any{
			"slot": i + 1, "text": f.Text, "at": f.At.Format("01-02 15:04"),
			"pitch": f.Pitch, "yaw": f.Yaw, "torso": f.Torso,
		})
	}
	if len(filled) == 0 {
		return fmt.Sprintf("Your memory is empty: %d slots, all free.", len(slots))
	}
	return fmt.Sprintf("Your memory, %d of %d slots used. A slot keeps its number for good, so writing "+
		"over one corrects it. Each carries when you stored it and where your head pointed: %s",
		len(filled), len(slots), mustJSON(filled))
}
