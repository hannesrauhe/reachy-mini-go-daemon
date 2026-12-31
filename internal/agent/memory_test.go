package agent

import (
	"context"
	"encoding/json"
	"strings"
	"testing"
	"time"
)

func TestMemorySlotsStartEmptyAndKeepTheirNumber(t *testing.T) {
	m := NewMemory(3)
	if got := m.Slots(); len(got) != 3 {
		t.Fatalf("memory has %d slots, want 3", len(got))
	}
	for i, f := range m.Slots() {
		if f.Text != "" {
			t.Errorf("slot %d starts filled with %q", i+1, f.Text)
		}
	}

	m.Write(3, "third", Fact{})
	m.Write(1, "first", Fact{})
	want := []string{"first", "", "third"}
	if !equalTexts(m.Slots(), want) {
		t.Errorf("slots are %v, want %v", m.Slots(), want)
	}
}

func TestMemoryWriteOverwritesAndNamesTheOldFact(t *testing.T) {
	m := NewMemory(3)
	m.Write(2, "the mug is steel", Fact{})

	got := decodeMap(t, m.Write(2, "the mug is ceramic", Fact{Yaw: 12}))
	if got["slot"] != float64(2) {
		t.Errorf("answered slot %v, want 2", got["slot"])
	}
	if got["was"] != "the mug is steel" {
		t.Errorf("named %v as overwritten, want the text that was there", got["was"])
	}
	if got["used"] != float64(1) {
		t.Errorf("used %v, want 1: overwriting must not add a fact", got["used"])
	}
	if m.Slots()[1].Yaw != 12 {
		t.Errorf("rewrite kept the old pose, want the new one")
	}
	if equalTexts(m.Slots(), []string{"", "the mug is steel", ""}) {
		t.Error("the old text survived the write")
	}
}

func TestMemoryWriteClearsOnEmptyText(t *testing.T) {
	m := NewMemory(3)
	m.Write(1, "the lamp is red", Fact{})
	m.Write(2, "the door is open", Fact{})

	got := decodeMap(t, m.Write(1, "   ", Fact{}))
	if got["cleared"] != true {
		t.Errorf("clearing answered %v", got)
	}
	if got["was"] != "the lamp is red" {
		t.Errorf("named %v as cleared, want the text that was there", got["was"])
	}
	if got["used"] != float64(1) {
		t.Errorf("used %v, want 1", got["used"])
	}
	if want := []string{"", "the door is open", ""}; !equalTexts(m.Slots(), want) {
		t.Errorf("slots are %v, want %v", m.Slots(), want)
	}
}

func TestMemoryWriteRefusesSlotsThatDoNotExist(t *testing.T) {
	m := NewMemory(3)
	for _, slot := range []int{0, -1, 4} {
		if got := decodeMap(t, m.Write(slot, "anything", Fact{})); got["ok"] != false {
			t.Errorf("slot %d answered %v, want a refusal", slot, got)
		}
	}
	if used := m.Slots(); used[0].Text != "" || used[1].Text != "" || used[2].Text != "" {
		t.Errorf("refused writes left text behind: %v", used)
	}
}

func TestMemoryWriteClampsLength(t *testing.T) {
	m := NewMemory(3)
	m.Write(1, strings.Repeat("x", factMax+50), Fact{})
	if got := len(m.Slots()[0].Text); got != factMax {
		t.Errorf("fact length %d, want clamped to %d", got, factMax)
	}
}

func TestFactCarriesTimeAndHeadPose(t *testing.T) {
	m := NewMemory(5)
	stamp := time.Date(2026, 12, 28, 14, 30, 0, 0, time.UTC)
	m.now = func() time.Time { return stamp }
	m.Write(4, "the mug is steel", Fact{Pitch: 5.2, Yaw: -30.1, Torso: 12})

	f := m.Slots()[3]
	if !f.At.Equal(stamp) {
		t.Errorf("stored at %v, want %v", f.At, stamp)
	}
	if f.Pitch != 5.2 || f.Yaw != -30.1 || f.Torso != 12 {
		t.Errorf("pose kept as %v/%v/%v, want 5.2/-30.1/12", f.Pitch, f.Yaw, f.Torso)
	}
	brief := m.Brief()
	for _, want := range []string{"12-28 14:30", "-30.1", `"slot":4`, "where your head pointed"} {
		if !strings.Contains(brief, want) {
			t.Errorf("brief %q missing %q", brief, want)
		}
	}
}

func TestMemoryBriefCountsSlots(t *testing.T) {
	m := NewMemory(3)
	empty := m.Brief()
	if !strings.Contains(empty, "empty") || !strings.Contains(empty, "3 slots, all free") {
		t.Errorf("empty brief reads %q", empty)
	}
	m.Write(2, "one fact", Fact{})
	full := m.Brief()
	for _, want := range []string{"1 of 3 slots used", "one fact", "keeps its number for good"} {
		if !strings.Contains(full, want) {
			t.Errorf("brief %q missing %q", full, want)
		}
	}
	if strings.Contains(full, `"slot":1`) || strings.Contains(full, `"slot":3`) {
		t.Errorf("brief %q lists a slot that was never written", full)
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

func TestExploreTriggerFiresOnItsTimer(t *testing.T) {
	cfg := Config{ExploreAfter: 20 * time.Millisecond}
	s := NewSense(NewClient("http://unused"), cfg, testLogger())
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
}

func TestExploreOffWhenTimerZero(t *testing.T) {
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
}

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
