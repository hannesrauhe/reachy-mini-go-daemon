package agent

import (
	"context"
	"os"
	"strings"
	"testing"
	"time"
)

// Live probe: with the rephrased trigger message, does the model still reach for
// look before reading the pair? Gated so it only runs on demand.
func TestLiveMotionToolCalls(t *testing.T) {
	base := os.Getenv("LLM_BASE_URL")
	if base == "" || os.Getenv("RUN_LIVE") == "" {
		t.Skip("set LLM_BASE_URL and RUN_LIVE=1")
	}
	before, err := os.ReadFile(os.Getenv("BEFORE"))
	if err != nil {
		t.Fatal(err)
	}
	after, err := os.ReadFile(os.Getenv("AFTER"))
	if err != nil {
		t.Fatal(err)
	}

	trig := Trigger{Reason: "motion", Motion: &Motion{Change: 6.8, Before: before, After: after}}
	llm := NewLLM(Config{LLMBase: base, LLMModel: os.Getenv("LLM_MODEL")})
	ctx, cancel := context.WithTimeout(t.Context(), 8*time.Minute)
	defer cancel()

	tools := NewTools(nil, nil, nil, nil, nil, nil, 768).Defs()
	var first []string
	for range 10 {
		comp, err := llm.Chat(ctx, []Message{
			{Role: "system", Content: systemPrompt},
			{Role: "user", Content: trig.parts()},
		}, tools)
		if err != nil {
			t.Fatal(err)
		}
		var names []string
		for _, tc := range comp.ToolCalls {
			names = append(names, tc.Function.Name)
		}
		first = append(first, strings.Join(names, "+"))
		t.Logf("calls=%v content=%q", names, clip(comp.Content, 90))
	}
	looked := 0
	for _, n := range first {
		if strings.HasPrefix(n, "look") {
			looked++
		}
	}
	t.Logf("FIRST CALLS: %v | reached for look %d/10", first, looked)
}
