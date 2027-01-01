package agent

import (
	"context"
	"encoding/json"
	"strings"
	"testing"
	"time"
)

func decodeMap(t *testing.T, text string) map[string]any {
	t.Helper()
	var out map[string]any
	if err := json.Unmarshal([]byte(text), &out); err != nil {
		t.Fatalf("result %q is not JSON: %v", text, err)
	}
	return out
}

func equalTexts(facts []Fact, want []string) bool {
	if len(facts) != len(want) {
		return false
	}
	for i := range facts {
		if facts[i].Text != want[i] {
			return false
		}
	}
	return true
}

// TestMemoryWrite covers every way a write can land: filling, overwriting,
// clearing, refusing and clamping, each answered in the terms the model reads.
func TestMemoryWrite(t *testing.T) {
	t.Run("keeps slot numbers", func(t *testing.T) {
		m := NewMemory(3)
		for i, f := range m.Slots() {
			if f.Text != "" {
				t.Fatalf("slot %d starts filled with %q", i+1, f.Text)
			}
		}
		m.Write(3, "third", Fact{})
		m.Write(1, "first", Fact{})
		if want := []string{"first", "", "third"}; !equalTexts(m.Slots(), want) {
			t.Errorf("slots are %v, want %v", m.Slots(), want)
		}
	})

	t.Run("overwrite names the old fact", func(t *testing.T) {
		m := NewMemory(3)
		m.Write(2, "the mug is steel", Fact{})
		got := decodeMap(t, m.Write(2, "the mug is ceramic", Fact{Heading: 12}))
		if got["slot"] != float64(2) || got["was"] != "the mug is steel" || got["used"] != float64(1) {
			t.Errorf("answered %v, want slot 2, was the steel mug, still one fact", got)
		}
		if m.Slots()[1].Heading != 12 {
			t.Error("rewrite kept the old pose, want the new one")
		}
	})

	t.Run("empty text clears", func(t *testing.T) {
		m := NewMemory(3)
		m.Write(1, "the lamp is red", Fact{})
		m.Write(2, "the door is open", Fact{})
		got := decodeMap(t, m.Write(1, "   ", Fact{}))
		if got["cleared"] != true || got["was"] != "the lamp is red" || got["used"] != float64(1) {
			t.Errorf("clearing answered %v", got)
		}
		if want := []string{"", "the door is open", ""}; !equalTexts(m.Slots(), want) {
			t.Errorf("slots are %v, want %v", m.Slots(), want)
		}
	})

	t.Run("refuses slots that do not exist", func(t *testing.T) {
		m := NewMemory(3)
		for _, slot := range []int{0, -1, 4} {
			if got := decodeMap(t, m.Write(slot, "anything", Fact{})); got["ok"] != false {
				t.Errorf("slot %d answered %v, want a refusal", slot, got)
			}
		}
		if !equalTexts(m.Slots(), []string{"", "", ""}) {
			t.Errorf("refused writes left text behind: %v", m.Slots())
		}
	})

	t.Run("clamps length", func(t *testing.T) {
		m := NewMemory(3)
		m.Write(1, strings.Repeat("x", factMax+50), Fact{})
		if got := len(m.Slots()[0].Text); got != factMax {
			t.Errorf("fact length %d, want clamped to %d", got, factMax)
		}
	})
}

// TestMemoryBrief covers what the model is told about its memory: the counts, and
// the time and heading stamped on each fact.
func TestMemoryBrief(t *testing.T) {
	m := NewMemory(5)
	stamp := time.Date(2026, 12, 28, 14, 30, 0, 0, time.UTC)
	m.now = func() time.Time { return stamp }

	if empty := m.Brief(); !strings.Contains(empty, "5 slots, all free") {
		t.Errorf("empty brief reads %q", empty)
	}

	m.Write(4, "the mug is steel", Fact{Pitch: 5.2, Heading: -30.1})
	f := m.Slots()[3]
	if !f.At.Equal(stamp) || f.Pitch != 5.2 || f.Heading != -30.1 {
		t.Errorf("fact stored as %+v, want the stamp and pose it was written with", f)
	}

	brief := m.Brief()
	for _, want := range []string{"1 of 5 slots used", `"slot":4`, "12-28 14:30", "-30.1",
		"keeps its number for good"} {
		if !strings.Contains(brief, want) {
			t.Errorf("brief %q missing %q", brief, want)
		}
	}
	if strings.Contains(brief, `"slot":1`) {
		t.Errorf("brief %q lists a slot that was never written", brief)
	}
}

func TestClockReportsLocalTimeAndUptime(t *testing.T) {
	tools := NewTools(NewClient("http://unused"), NewSense(NewClient("http://unused"), Config{}, testLogger()),
		NewNotices(time.Second), NewNotices(time.Second), NewMemory(3), testLogger(), 100)
	res := decodeMap(t, tools.clock().Text)

	local, _ := res["local"].(string)
	if _, err := time.Parse("2006-01-02 15:04:05 MST", local); err != nil {
		t.Errorf("local time %q does not parse: %v", local, err)
	}
	if res["weekday"] != time.Now().Format("Monday") {
		t.Errorf("weekday %v, want %v", res["weekday"], time.Now().Format("Monday"))
	}
	if up, _ := res["uptime_s"].(float64); up < 0 {
		t.Errorf("uptime %v, want >= 0", up)
	}
}

// TestExploreTimer covers both settings of the idle timer: it fires on its own,
// and a zero timer means the loop exits on cancel instead of spinning.
func TestExploreTimer(t *testing.T) {
	t.Run("fires", func(t *testing.T) {
		s := NewSense(NewClient("http://unused"), Config{ExploreAfter: 20 * time.Millisecond}, testLogger())
		ctx, cancel := context.WithCancel(context.Background())
		defer cancel()
		go s.explore(ctx)

		trigger, ok := s.Next(ctx)
		if !ok {
			t.Fatal("no trigger before cancel")
		}
		if trigger.Reason != "explore" {
			t.Errorf("reason %q, want explore", trigger.Reason)
		}
	})

	t.Run("off when zero", func(t *testing.T) {
		s := NewSense(NewClient("http://unused"), Config{}, testLogger())
		ctx, cancel := context.WithCancel(context.Background())
		done := make(chan struct{})
		go func() { s.explore(ctx); close(done) }()
		cancel()
		select {
		case <-done:
		case <-time.After(time.Second):
			t.Fatal("explore kept running after cancel")
		}
	})
}
