package agent

import (
	"bytes"
	"context"
	"encoding/json"
	"fmt"
	"io"
	"net/http"
	"strings"
	"time"
)

// Tool is one function the model may call, in the shape the OpenAI chat API
// expects: a JSON Schema for the parameters.
type Tool struct {
	Name        string
	Description string
	Params      map[string]any
}

func (t Tool) openai() map[string]any {
	return map[string]any{
		"type": "function",
		"function": map[string]any{
			"name":        t.Name,
			"description": t.Description,
			"parameters":  t.Params,
		},
	}
}

// Part is one piece of a multimodal message content array.
type Part struct {
	Type     string `json:"type"`
	Text     string `json:"text,omitempty"`
	ImageURL *struct {
		URL string `json:"url"`
	} `json:"image_url,omitempty"`
}

// Message is one chat message. Content is a string, a []Part, or nil for a pure
// tool call.
type Message struct {
	Role       string     `json:"role"`
	Content    any        `json:"content,omitempty"`
	ToolCalls  []ToolCall `json:"tool_calls,omitempty"`
	ToolCallID string     `json:"tool_call_id,omitempty"`
	// Reasoning is a thinking model's trace for this turn. Qwen's templates
	// render it back into the assistant turn, so it travels with the transcript.
	Reasoning string `json:"reasoning,omitempty"`
}

type ToolCall struct {
	ID       string `json:"id"`
	Type     string `json:"type"`
	Function struct {
		Name      string `json:"name"`
		Arguments string `json:"arguments"`
	} `json:"function"`
}

// LLM is an OpenAI-compatible chat endpoint. It is not safe for concurrent use
// by design: the turn worker owns the only instance, which is what keeps the
// shared GPU sequential.
type LLM struct {
	base    string
	model   string
	token   string
	http    *http.Client
	MaxTok  int
	Temp    float64
	Timeout time.Duration

	// OnCall sees the exact bytes of every request and response. The turn log
	// uses it, so the page cannot drift from what went over the wire.
	OnCall func(req, resp []byte, err error)
}

func NewLLM(cfg Config) *LLM {
	return &LLM{
		base:    strings.TrimRight(cfg.LLMBase, "/"),
		model:   cfg.LLMModel,
		token:   cfg.LLMToken,
		http:    &http.Client{Timeout: 5 * time.Minute},
		MaxTok:  600,
		Temp:    0.4,
		Timeout: 5 * time.Minute,
	}
}

// ResolveModel fills in an unset model from the endpoint, so pointing at a new
// checkpoint is an env change and not an edit.
func (l *LLM) ResolveModel(ctx context.Context) error {
	if l.model != "" {
		return nil
	}
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, l.base+"/models", nil)
	if err != nil {
		return err
	}
	l.auth(req)
	res, err := l.http.Do(req)
	if err != nil {
		return fmt.Errorf("models: %w", err)
	}
	defer res.Body.Close()
	raw, _ := io.ReadAll(res.Body)
	if res.StatusCode != 200 {
		return fmt.Errorf("models %d: %s", res.StatusCode, strings.TrimSpace(string(raw)))
	}
	var list struct {
		Data []struct {
			ID string `json:"id"`
		} `json:"data"`
	}
	if err := json.Unmarshal(raw, &list); err != nil {
		return fmt.Errorf("models: %w", err)
	}
	if len(list.Data) == 0 {
		return fmt.Errorf("models: endpoint serves none")
	}
	l.model = list.Data[0].ID
	return nil
}

func (l *LLM) Model() string { return l.model }

func (l *LLM) auth(req *http.Request) {
	if l.token != "" {
		req.Header.Set("Authorization", "Bearer "+l.token)
	}
}

// Completion is one assistant turn.
type Completion struct {
	Content   string
	ToolCalls []ToolCall
	// Reasoning holds a reasoning model's chain of thought when the server
	// surfaces it separately. It travels back on the assistant message, which is
	// what Qwen's chat template expects.
	Reasoning string
}

// Chat sends the transcript and returns the assistant's turn.
func (l *LLM) Chat(ctx context.Context, messages []Message, tools []Tool) (Completion, error) {
	payload := map[string]any{
		"model":       l.model,
		"messages":    messages,
		"max_tokens":  l.MaxTok,
		"temperature": l.Temp,
		"stream":      false,
	}
	if len(tools) > 0 {
		openai := make([]map[string]any, 0, len(tools))
		for _, t := range tools {
			openai = append(openai, t.openai())
		}
		payload["tools"] = openai
	}
	buf, err := json.Marshal(payload)
	if err != nil {
		return Completion{}, err
	}

	ctx, cancel := context.WithTimeout(ctx, l.Timeout)
	defer cancel()
	req, err := http.NewRequestWithContext(ctx, http.MethodPost, l.base+"/chat/completions", bytes.NewReader(buf))
	if err != nil {
		return Completion{}, err
	}
	req.Header.Set("Content-Type", "application/json")
	l.auth(req)

	res, err := l.http.Do(req)
	if err != nil {
		l.report(buf, nil, err)
		return Completion{}, fmt.Errorf("chat: %w", err)
	}
	defer res.Body.Close()
	raw, err := io.ReadAll(res.Body)
	if err != nil {
		l.report(buf, nil, err)
		return Completion{}, err
	}
	if res.StatusCode != 200 {
		err := fmt.Errorf("chat %d: %s", res.StatusCode, clip(string(raw), 600))
		l.report(buf, raw, err)
		return Completion{}, err
	}

	var out struct {
		Choices []struct {
			Message struct {
				Content   any        `json:"content"`
				ToolCalls []ToolCall `json:"tool_calls"`
				// The trace arrives as "reasoning" here and as
				// "reasoning_content" on other servers, so both are read.
				Reasoning        string `json:"reasoning"`
				ReasoningContent string `json:"reasoning_content"`
			} `json:"message"`
			FinishReason string `json:"finish_reason"`
		} `json:"choices"`
		Error *struct {
			Message string `json:"message"`
		} `json:"error"`
	}
	if err := json.Unmarshal(raw, &out); err != nil {
		l.report(buf, raw, err)
		return Completion{}, fmt.Errorf("chat decode: %w", err)
	}
	if out.Error != nil {
		l.report(buf, raw, fmt.Errorf("chat: %s", out.Error.Message))
		return Completion{}, fmt.Errorf("chat: %s", out.Error.Message)
	}
	if len(out.Choices) == 0 {
		l.report(buf, raw, fmt.Errorf("chat: no choices"))
		return Completion{}, fmt.Errorf("chat: no choices")
	}
	l.report(buf, raw, nil)
	msg := out.Choices[0].Message
	reasoning := msg.Reasoning
	if reasoning == "" {
		reasoning = msg.ReasoningContent
	}
	return Completion{
		Content:   contentText(msg.Content),
		ToolCalls: msg.ToolCalls,
		Reasoning: reasoning,
	}, nil
}

func (l *LLM) report(req, resp []byte, err error) {
	if l.OnCall != nil {
		l.OnCall(req, resp, err)
	}
}

// contentText accepts either wire shape: some servers send a plain string,
// others an array of parts even for text.
func contentText(v any) string {
	switch c := v.(type) {
	case nil:
		return ""
	case string:
		return c
	case []any:
		var b strings.Builder
		for _, p := range c {
			m, ok := p.(map[string]any)
			if !ok {
				continue
			}
			if t, _ := m["text"].(string); t != "" {
				b.WriteString(t)
			}
		}
		return b.String()
	}
	return ""
}

func clip(s string, n int) string {
	if len(s) <= n {
		return s
	}
	return s[:n] + "..."
}
