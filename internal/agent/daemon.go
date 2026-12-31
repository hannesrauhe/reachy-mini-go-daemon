package agent

import (
	"bufio"
	"bytes"
	"context"
	"encoding/json"
	"fmt"
	"io"
	"net/http"
	"strconv"
	"strings"
	"time"
)

// Client talks to the daemon. Moves block until the robot comes to rest, so the
// timeout has to outlast the longest move the API allows (10s plus settling).
type Client struct {
	base   string
	http   *http.Client
	stream *http.Client
}

func NewClient(base string) *Client {
	base = strings.TrimRight(base, "/")
	return &Client{
		base:   base,
		http:   &http.Client{Timeout: 40 * time.Second},
		stream: &http.Client{},
	}
}

func (c *Client) URL(path string) string { return c.base + path }

// Reply is a daemon response, kept whole so a refusal can be handed to the model
// as the observation it is rather than flattened into a Go error.
type Reply struct {
	Status int
	Body   map[string]any
	Raw    []byte
}

// OK reports a response the agent should treat as a completed action. 504 means
// the robot was still travelling at the deadline, which the API documents as a
// report and not a failure.
func (r Reply) OK() bool { return r.Status == 200 || r.Status == 504 }

func (c *Client) Get(ctx context.Context, path string) (Reply, error) {
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, c.base+path, nil)
	if err != nil {
		return Reply{}, err
	}
	return c.do(req)
}

// Post sends a JSON body. A non-2xx status is returned, not turned into an error:
// 423 and 409 carry the robot's real state, which is what the model needs.
func (c *Client) Post(ctx context.Context, path string, body any) (Reply, error) {
	buf, err := json.Marshal(body)
	if err != nil {
		return Reply{}, err
	}
	req, err := http.NewRequestWithContext(ctx, http.MethodPost, c.base+path, bytes.NewReader(buf))
	if err != nil {
		return Reply{}, err
	}
	req.Header.Set("Content-Type", "application/json")
	return c.do(req)
}

// Say makes the daemon speak through its own speakers. It blocks until the
// sentence has finished playing, so the timeout has to outlast a long one.
func (c *Client) Say(ctx context.Context, text string) error {
	reply, err := c.Post(ctx, "/say", map[string]string{"text": text})
	if err != nil {
		return err
	}
	// 204 covers both a spoken sentence and one skipped because speech is off.
	if reply.Status != 200 && reply.Status != 204 {
		return fmt.Errorf("say %d: %s", reply.Status, strings.TrimSpace(string(reply.Raw)))
	}
	return nil
}

func (c *Client) do(req *http.Request) (Reply, error) {
	res, err := c.http.Do(req)
	if err != nil {
		return Reply{}, err
	}
	defer res.Body.Close()
	raw, err := io.ReadAll(res.Body)
	if err != nil {
		return Reply{}, err
	}
	reply := Reply{Status: res.StatusCode, Raw: raw}
	if len(raw) > 0 && json.Valid(raw) {
		_ = json.Unmarshal(raw, &reply.Body)
	} else {
		reply.Body = map[string]any{"error": strings.TrimSpace(string(raw))}
	}
	return reply, nil
}

// Snapshot fetches one frame at a size and quality chosen for the consumer, not
// for the device: the daemon re-encodes, so a small frame costs no more bandwidth
// than a large one is worth.
func (c *Client) Snapshot(ctx context.Context, width, quality int) ([]byte, error) {
	url := c.base + "/camera/snapshot?width=" + strconv.Itoa(width) + "&quality=" + strconv.Itoa(quality)
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, url, nil)
	if err != nil {
		return nil, err
	}
	res, err := c.http.Do(req)
	if err != nil {
		return nil, err
	}
	defer res.Body.Close()
	raw, err := io.ReadAll(res.Body)
	if err != nil {
		return nil, err
	}
	if res.StatusCode != 200 {
		return nil, fmt.Errorf("snapshot %d: %s", res.StatusCode, strings.TrimSpace(string(raw)))
	}
	return raw, nil
}

// Event is one message on the /watch stream.
type Event struct {
	Kind string
	Data []byte
}

// Watch streams /watch until ctx is done, reconnecting when the daemon drops it.
// onError lets the caller notice a stream that never comes up, which otherwise
// looks identical to a robot that never moves.
func (c *Client) Watch(ctx context.Context, handle func(Event), onError func(error)) {
	backoff := 500 * time.Millisecond
	for ctx.Err() == nil {
		start := time.Now()
		err := c.watchOnce(ctx, handle)
		if ctx.Err() != nil {
			return
		}
		if err != nil && onError != nil {
			onError(err)
		}
		if time.Since(start) > 30*time.Second {
			backoff = 500 * time.Millisecond
		}
		select {
		case <-ctx.Done():
			return
		case <-time.After(backoff):
		}
		if backoff *= 2; backoff > 10*time.Second {
			backoff = 10 * time.Second
		}
	}
}

func (c *Client) watchOnce(ctx context.Context, handle func(Event)) error {
	req, err := http.NewRequestWithContext(ctx, http.MethodGet, c.base+"/watch", nil)
	if err != nil {
		return err
	}
	res, err := c.stream.Do(req)
	if err != nil {
		return err
	}
	defer res.Body.Close()
	if res.StatusCode != 200 {
		raw, _ := io.ReadAll(res.Body)
		return fmt.Errorf("/watch %d: %s", res.StatusCode, strings.TrimSpace(string(raw)))
	}

	sc := bufio.NewScanner(res.Body)
	sc.Buffer(make([]byte, 0, 64<<10), 1<<20)
	var kind string
	var data []byte
	for sc.Scan() {
		line := sc.Text()
		switch {
		case line == "":
			if len(data) > 0 {
				handle(Event{Kind: kind, Data: append([]byte(nil), data...)})
			}
			kind, data = "", data[:0]
		case strings.HasPrefix(line, ":"): // heartbeat
		case strings.HasPrefix(line, "event:"):
			kind = strings.TrimSpace(line[len("event:"):])
		case strings.HasPrefix(line, "data:"):
			data = append(data, strings.TrimPrefix(strings.TrimPrefix(line, "data:"), " ")...)
			data = append(data, '\n')
		}
	}
	return sc.Err()
}
