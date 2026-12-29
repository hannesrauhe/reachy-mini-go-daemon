package agent

import (
	"encoding/base64"
	"encoding/json"
	"fmt"
	"image/color"
	"net/http"
	"net/http/httptest"
	"os"
	"path/filepath"
	"strings"
	"testing"
	"time"
)

func TestPrepareWritesTheStylesheet(t *testing.T) {
	dir := filepath.Join(t.TempDir(), "logs")
	if err := Prepare(dir); err != nil {
		t.Fatalf("Prepare: %v", err)
	}
	css, err := os.ReadFile(filepath.Join(dir, "agent.css"))
	if err != nil {
		t.Fatalf("stylesheet: %v", err)
	}
	if !strings.Contains(string(css), ".shot") {
		t.Errorf("stylesheet has no .shot rule: %.80s", css)
	}
}

const firstTrip = `{"tools":[{"type":"function"}],"messages":[` +
	`{"role":"system","content":"you are a robot"},` +
	`{"role":"user","content":[{"type":"text","text":"look"},{"type":"image_url",` +
	`"image_url":{"url":"%s"}}]}]}`

const firstAnswer = `{"choices":[{"finish_reason":"tool_calls","message":{` +
	`"content":"","reasoning":"the hand is warm, so say hello",` +
	`"tool_calls":[{"id":"c1","function":{"name":"say","arguments":"{\"text\":\"hi\"}"}}]}}]}`

// The second request carries the first round trip inside it, which is the whole
// point of building the page from the transcript.
func secondTrip(dataURI string) string {
	return `{"messages":[` +
		`{"role":"system","content":"you are a robot"},` +
		`{"role":"user","content":[{"type":"text","text":"look"},{"type":"image_url",` +
		`"image_url":{"url":"` + dataURI + `"}}]},` +
		`{"role":"assistant","content":"","reasoning":"the hand is warm, so say hello",` +
		`"tool_calls":[{"id":"c1","function":{"name":"say","arguments":"{\"text\":\"hi\"}"}}]},` +
		`{"role":"tool","tool_call_id":"c1","content":"{\"ok\":true}"}]}`
}

func TestTurnLogShowsWhatWasSentAndAnswered(t *testing.T) {
	dir := filepath.Join(t.TempDir(), "logs")
	if err := Prepare(dir); err != nil {
		t.Fatalf("Prepare: %v", err)
	}

	frame := flatJPEG(t, 16, 12, color.RGBA{R: 200, A: 255}, nil)
	dataURI := "data:image/jpeg;base64," + base64.StdEncoding.EncodeToString(frame)

	log := OpenTurnLog(dir, time.Date(2026, 3, 4, 5, 6, 7, 0, time.UTC),
		Trigger{Reason: "touched", Note: "a hand on the antenna"})
	log.Record([]byte(fmt.Sprintf(firstTrip, dataURI)), []byte(firstAnswer), nil)
	if err := log.Close(nil); err != nil {
		t.Fatalf("Close: %v", err)
	}

	page, err := os.ReadFile(filepath.Join(dir, "20260304-050607-touched.html"))
	if err != nil {
		t.Fatalf("page: %v", err)
	}
	body := string(page)
	for _, want := range []string{
		"<link rel=stylesheet href=agent.css>",
		"you are a robot",
		"<pre>look</pre>",
		"<img class=shot src=20260304-050607-touched-",
		`<details class=think><summary>thinking &middot; 30 characters</summary>`,
		"the hand is warm, so say hello",
		"say({&#34;text&#34;:&#34;hi&#34;})",
		"what the model answered &middot; tool_calls",
		"<p class=meta>3 messages &middot; 1 frames</p>",
	} {
		if !strings.Contains(body, want) {
			t.Errorf("page is missing %q\n%s", want, body)
		}
	}
	// The transcript is the record, so anything the next request will carry has no
	// business being stated separately.
	for _, gone := range []string{"temperature", "max_tokens", "qwen", "it was told", "<script"} {
		if strings.Contains(body, gone) {
			t.Errorf("page still carries %q:\n%s", gone, body)
		}
	}
	if opens, ends := strings.Count(body, "<details"), strings.Count(body, "</details>"); opens != ends {
		t.Errorf("%d <details> but %d closed:\n%s", opens, ends, body)
	}

	frames, err := filepath.Glob(filepath.Join(dir, "*.jpg"))
	if err != nil || len(frames) != 1 {
		t.Fatalf("frames on disk: %v (%v)", frames, err)
	}
	saved, err := os.ReadFile(frames[0])
	if err != nil {
		t.Fatalf("frame: %v", err)
	}
	if string(saved) != string(frame) {
		t.Errorf("frame written as %d bytes, sent as %d", len(saved), len(frame))
	}
}

func TestTurnLogRewrittenFromTheNextRequest(t *testing.T) {
	dir := filepath.Join(t.TempDir(), "logs")
	if err := Prepare(dir); err != nil {
		t.Fatalf("Prepare: %v", err)
	}

	frame := flatJPEG(t, 16, 12, color.RGBA{R: 200, A: 255}, nil)
	dataURI := "data:image/jpeg;base64," + base64.StdEncoding.EncodeToString(frame)

	log := OpenTurnLog(dir, time.Date(2026, 3, 4, 5, 6, 7, 0, time.UTC), Trigger{Reason: "touched"})
	log.Record([]byte(fmt.Sprintf(firstTrip, dataURI)), []byte(firstAnswer), nil)
	log.Record([]byte(secondTrip(dataURI)),
		[]byte(`{"choices":[{"finish_reason":"stop","message":{"content":"hi"}}]}`), nil)
	if err := log.Close(nil); err != nil {
		t.Fatalf("Close: %v", err)
	}

	page, err := os.ReadFile(filepath.Join(dir, "20260304-050607-touched.html"))
	if err != nil {
		t.Fatalf("page: %v", err)
	}
	body := string(page)

	// Everything from the first round trip survives the rewrite, each exactly once,
	// and the tool result has arrived with them.
	for _, want := range []string{
		"the hand is warm, so say hello",
		"tool result for c1",
		"{&#34;ok&#34;:true}",
		"what the model answered &middot; stop",
		"<p class=meta>5 messages &middot; 1 frames</p>",
	} {
		if !strings.Contains(body, want) {
			t.Errorf("page is missing %q\n%s", want, body)
		}
	}
	for _, once := range []string{"the hand is warm, so say hello", "say({&#34;text&#34;:&#34;hi&#34;})"} {
		if n := strings.Count(body, once); n != 1 {
			t.Errorf("%q shown %d times, want once:\n%s", once, n, body)
		}
	}
	// The picture rode along in the second request and must not have been copied.
	frames, err := filepath.Glob(filepath.Join(dir, "*.jpg"))
	if err != nil || len(frames) != 1 {
		t.Errorf("frames on disk after a re-send: %v (%v), want one", frames, err)
	}
}

func TestTurnLogKeepsAFailedTurnReadable(t *testing.T) {
	dir := filepath.Join(t.TempDir(), "logs")
	if err := Prepare(dir); err != nil {
		t.Fatalf("Prepare: %v", err)
	}

	log := OpenTurnLog(dir, time.Unix(0, 0).UTC(), Trigger{Reason: "idle"})
	log.Record([]byte(`{"messages":[]}`), []byte(`{"error":{"message":"model busy"}}`),
		os.ErrPermission)
	if err := log.Close(nil); err != nil {
		t.Fatalf("Close: %v", err)
	}

	page, err := os.ReadFile(filepath.Join(dir, "19700101-000000-idle.html"))
	if err != nil {
		t.Fatalf("page: %v", err)
	}
	if body := string(page); !strings.Contains(body, `class=error>permission denied`) ||
		!strings.Contains(body, "model busy") {
		t.Errorf("failed turn does not say so:\n%s", body)
	}
}

func TestLLMReportsBytesAndReadsReasoning(t *testing.T) {
	srv := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		fmt.Fprint(w, `{"choices":[{"message":{"content":"hi","reasoning":"thinking hard"}}]}`)
	}))
	t.Cleanup(srv.Close)
	llm := NewLLM(Config{LLMBase: srv.URL, LLMModel: "test"})

	var gotReq, gotResp []byte
	llm.OnCall = func(req, resp []byte, err error) {
		gotReq, gotResp, _ = req, resp, err
	}

	out, err := llm.Chat(t.Context(), []Message{{Role: "user", Content: "hello"}}, nil)
	if err != nil {
		t.Fatalf("Chat: %v", err)
	}
	if out.Reasoning != "thinking hard" {
		t.Errorf("reasoning = %q, want the trace under the reasoning key", out.Reasoning)
	}
	if !strings.Contains(string(gotReq), `"messages"`) {
		t.Errorf("hook did not see the request: %s", gotReq)
	}
	if !strings.Contains(string(gotResp), "thinking hard") {
		t.Errorf("hook did not see the response: %s", gotResp)
	}
}

func TestTurnLogWritesAPageWhenNoRequestWentOut(t *testing.T) {
	dir := filepath.Join(t.TempDir(), "logs")
	if err := Prepare(dir); err != nil {
		t.Fatalf("Prepare: %v", err)
	}

	log := OpenTurnLog(dir, time.Unix(0, 0).UTC(), Trigger{Reason: "idle"})
	if err := log.Close(fmt.Errorf("model went away")); err != nil {
		t.Fatalf("Close: %v", err)
	}
	page, err := os.ReadFile(filepath.Join(dir, "19700101-000000-idle.html"))
	if err != nil {
		t.Fatalf("page: %v", err)
	}
	if !strings.Contains(string(page), "model went away") {
		t.Errorf("page does not say how the turn ended:\n%s", page)
	}
}

func TestAssistantCarriesItsTrace(t *testing.T) {
	with, err := json.Marshal(Message{Role: "assistant", Content: "hi",
		Reasoning: "because they asked"})
	if err != nil {
		t.Fatalf("marshal: %v", err)
	}
	if !strings.Contains(string(with), `"reasoning":"because they asked"`) {
		t.Errorf("trace is not on the wire: %s", with)
	}
	quiet, err := json.Marshal(Message{Role: "user", Content: "hi"})
	if err != nil {
		t.Fatalf("marshal: %v", err)
	}
	if strings.Contains(string(quiet), "reasoning") {
		t.Errorf("a message without a trace should not send the key: %s", quiet)
	}
}
