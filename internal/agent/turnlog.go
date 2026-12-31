package agent

import (
	"crypto/sha1"
	_ "embed"
	"encoding/base64"
	"encoding/json"
	"fmt"
	"html"
	"os"
	"path/filepath"
	"strings"
	"time"
)

//go:embed agentlog.css
var agentCSS string

// TurnLog writes one HTML page per model turn. Every round trip rewrites that
// page from the request that went out, because each request carries the whole
// transcript up to it: the last write is the entire turn, and the page is
// exactly what the model was given plus what it answered.
type TurnLog struct {
	dir    string
	prefix string
	head   string
	body   strings.Builder
	frames map[string]bool // frames on disk, keyed by name, which holds their hash
	msgs   int
	wrote  bool
	err    error
}

// OpenTurnLog names a turn after its start and what caused it, so a directory
// listing is already a timeline.
func OpenTurnLog(dir string, at time.Time, trigger Trigger) *TurnLog {
	safe := strings.Map(func(r rune) rune {
		if r >= 'a' && r <= 'z' || r >= '0' && r <= '9' || r == '_' {
			return r
		}
		return '-'
	}, strings.ToLower(trigger.Reason))
	return &TurnLog{
		dir:    dir,
		prefix: at.Format("20060102-150405") + "-" + safe,
		frames: map[string]bool{},
		head: fmt.Sprintf("<h1>%s &middot; %s</h1>\n<p class=meta>%s</p>\n",
			at.Format("2006-01-02 15:04:05 MST"), html.EscapeString(trigger.Reason),
			html.EscapeString(trigger.String())),
	}
}

func (t *TurnLog) writef(format string, args ...any) {
	fmt.Fprintf(&t.body, format, args...)
}

// Record rewrites the page from the bytes of one request and its response, so it
// cannot drift from the wire. Tool results need no special case: they reach the
// model inside the next request, which is rendered in full.
func (t *TurnLog) Record(req, resp []byte, callErr error) {
	t.body.Reset()
	t.msgs = 0

	var payload struct {
		Messages []rawMessage    `json:"messages"`
		Tools    json.RawMessage `json:"tools"`
	}
	if err := json.Unmarshal(req, &payload); err != nil {
		t.writef("<p class=error>request could not be read: %s</p>\n<pre>%s</pre>\n",
			html.EscapeString(err.Error()), html.EscapeString(string(req)))
		t.flush()
		return
	}

	if len(payload.Tools) > 0 {
		t.writef("<details class=in><summary>the tools it was offered</summary><pre>%s</pre></details>\n",
			html.EscapeString(prettyJSON(payload.Tools)))
	}
	for _, m := range payload.Messages {
		t.message(m, "", false)
	}
	if callErr != nil {
		t.writef("<p class=error>%s</p>\n", html.EscapeString(callErr.Error()))
		if len(resp) > 0 {
			t.writef("<pre>%s</pre>\n", html.EscapeString(string(resp)))
		}
	} else {
		t.answer(resp)
	}
	t.writef("<p class=meta>%d messages &middot; %d frames</p>\n", t.msgs, len(t.frames))
	t.flush()
}

// message renders one entry of the transcript. The answer to the request is
// marked as such because it is the one entry no later request repeats.
func (t *TurnLog) message(m rawMessage, finish string, answer bool) {
	t.msgs++
	label := html.EscapeString(m.Role)
	switch {
	case answer:
		label = "what the model answered"
		if finish != "" {
			label += " &middot; " + html.EscapeString(finish)
		}
	case m.ToolCallID != "":
		label = "tool result for " + html.EscapeString(m.ToolCallID)
	}
	open := " open"
	if m.Role == "system" {
		open = ""
	}
	t.writef("<details class=msg%s><summary><span class=role>%s</span></summary>\n",
		open, label)
	if trace := m.trace(); trace != "" {
		t.writef("<details class=think><summary>thinking &middot; %d characters</summary><pre>%s</pre></details>\n",
			len(trace), html.EscapeString(trace))
	}
	t.content(m)
	t.writef("</details>\n")
}

func (t *TurnLog) content(m rawMessage) {
	switch c := m.Content.(type) {
	case string:
		if c != "" {
			t.writef("<pre>%s</pre>\n", html.EscapeString(c))
		}
	case []any:
		for _, part := range c {
			t.part(part)
		}
	}
	for _, tc := range m.ToolCalls {
		t.writef("<div class=call><code>%s(%s)</code></div>\n",
			html.EscapeString(tc.Function.Name), html.EscapeString(tc.Function.Arguments))
	}
}

func (t *TurnLog) part(part any) {
	p, ok := part.(map[string]any)
	if !ok {
		return
	}
	if text, _ := p["text"].(string); text != "" {
		t.writef("<pre>%s</pre>\n", html.EscapeString(text))
	}
	img, _ := p["image_url"].(map[string]any)
	url := nestedString(img, "url")
	if url == "" {
		return
	}
	frame, err := decodeDataURI(url)
	if err != nil {
		t.writef("<p class=error>image: %s</p>\n", html.EscapeString(err.Error()))
		return
	}
	// Named by its bytes, so a picture re-sent in a later request lands on the
	// file it already wrote instead of adding a copy of itself.
	sum := sha1.Sum(frame)
	name := fmt.Sprintf("%s-%x.jpg", t.prefix, sum[:6])
	if !t.frames[name] {
		if err := os.WriteFile(filepath.Join(t.dir, name), frame, 0o644); err != nil {
			t.writef("<p class=error>image: %s</p>\n", html.EscapeString(err.Error()))
			if t.err == nil {
				t.err = err
			}
			return
		}
		t.frames[name] = true
	}
	t.writef("<figure><img class=shot src=%s>"+
		"<figcaption>%s &middot; %s kB, the picture the model was shown</figcaption></figure>\n",
		name, name, fmt.Sprintf("%.0f", float64(len(frame))/1000))
}

// answer renders the response, which is the only part of a round trip that no
// later request carries.
func (t *TurnLog) answer(resp []byte) {
	var out struct {
		Choices []struct {
			Message      rawMessage `json:"message"`
			FinishReason string     `json:"finish_reason"`
		} `json:"choices"`
		Error *struct {
			Message string `json:"message"`
		} `json:"error"`
	}
	if err := json.Unmarshal(resp, &out); err != nil {
		t.writef("<p class=error>response could not be read: %s</p>\n<pre>%s</pre>\n",
			html.EscapeString(err.Error()), html.EscapeString(string(resp)))
		return
	}
	if out.Error != nil {
		t.writef("<p class=error>%s</p>\n", html.EscapeString(out.Error.Message))
		return
	}
	if len(out.Choices) == 0 {
		t.writef("<p class=error>no choices</p>\n")
		return
	}
	t.message(out.Choices[0].Message, out.Choices[0].FinishReason, true)
}

func (t *TurnLog) flush() {
	page := "<!doctype html>\n<meta charset=utf-8>\n<title>" + t.prefix + "</title>\n" +
		"<link rel=stylesheet href=agent.css>\n" + t.head + t.body.String() + "\n"
	name := filepath.Join(t.dir, t.prefix+".html")
	// Written whole and renamed, so a browser open mid-turn never reads half a page.
	err := os.WriteFile(name+".tmp", []byte(page), 0o644)
	if err == nil {
		err = os.Rename(name+".tmp", name)
	}
	if err != nil && t.err == nil {
		t.err = err
	}
	t.wrote = true
}

// Close reports the first write failure it saw along the way rather than losing
// it, since a turn log that silently stops working is worse than one that says
// so. A turn that died before its first request leaves a page saying how.
func (t *TurnLog) Close(turnErr error) error {
	if !t.wrote && turnErr != nil {
		t.body.Reset()
		t.writef("<p class=error>turn ended: %s</p>\n", html.EscapeString(turnErr.Error()))
		t.flush()
	}
	if t.err != nil {
		return fmt.Errorf("turn log: %w", t.err)
	}
	return nil
}

// Prepare makes the directory and drops the stylesheet into it, so every page can
// link it by name and the directory stays self-contained when copied elsewhere.
func Prepare(dir string) error {
	if err := os.MkdirAll(dir, 0o755); err != nil {
		return err
	}
	return os.WriteFile(filepath.Join(dir, "agent.css"), []byte(agentCSS), 0o644)
}

type rawMessage struct {
	Role       string    `json:"role"`
	Content    any       `json:"content"`
	ToolCalls  []rawCall `json:"tool_calls"`
	ToolCallID string    `json:"tool_call_id"`
	Reasoning  string    `json:"reasoning"`
	// Older servers spell the trace reasoning_content; both are read.
	ReasoningContent string `json:"reasoning_content"`
}

func (m rawMessage) trace() string {
	if m.Reasoning != "" {
		return m.Reasoning
	}
	return m.ReasoningContent
}

type rawCall struct {
	ID       string `json:"id"`
	Function struct {
		Name      string `json:"name"`
		Arguments string `json:"arguments"`
	} `json:"function"`
}

func decodeDataURI(url string) ([]byte, error) {
	const prefix = "data:image/jpeg;base64,"
	if !strings.HasPrefix(url, prefix) {
		return nil, fmt.Errorf("not a jpeg data uri")
	}
	return base64.StdEncoding.DecodeString(url[len(prefix):])
}

func nestedString(m map[string]any, keys ...string) string {
	for i, k := range keys {
		v, ok := m[k]
		if !ok {
			return ""
		}
		if s, ok := v.(string); ok {
			return s
		}
		if i == len(keys)-1 {
			return ""
		}
		m, ok = v.(map[string]any)
		if !ok {
			return ""
		}
	}
	return ""
}

func prettyJSON(raw []byte) string {
	var v any
	if err := json.Unmarshal(raw, &v); err != nil {
		return string(raw)
	}
	pretty, err := json.MarshalIndent(v, "", "  ")
	if err != nil {
		return string(raw)
	}
	return string(pretty)
}
