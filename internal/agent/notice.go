package agent

import (
	"encoding/json"
	"fmt"
	"net/http"
	"strings"
	"sync"
	"time"
)

const noticeMax = 160

// Notices is one line of text the web UI shows, paced so a chatty model cannot
// strobe the screen. It holds the current message so a page opened later still
// says something. One instance per channel the robot has.
type Notices struct {
	mu      sync.Mutex
	latest  *Notice
	version int64
	gap     time.Duration
	lastSet time.Time
	changew chan struct{}
	now     func() time.Time
}

type Notice struct {
	Text string    `json:"text"`
	Tone string    `json:"tone"`
	At   time.Time `json:"at"`
}

func NewNotices(gap time.Duration) *Notices {
	return &Notices{gap: gap, changew: make(chan struct{}, 1), now: time.Now}
}

// Set publishes a message, dropping one that arrives inside the pacing gap.
func (n *Notices) Set(text, tone string) bool {
	text = strings.TrimSpace(text)
	if text == "" {
		return false
	}
	if len(text) > noticeMax {
		text = strings.ToValidUTF8(text[:noticeMax], "")
	}
	switch tone {
	case "ok", "warn", "bad":
	default:
		tone = "ok"
	}

	n.mu.Lock()
	defer n.mu.Unlock()
	now := n.now()
	if !n.lastSet.IsZero() && now.Sub(n.lastSet) < n.gap {
		return false
	}
	n.lastSet = now
	n.latest = &Notice{Text: text, Tone: tone, At: now}
	n.version++
	select {
	case n.changew <- struct{}{}:
	default:
	}
	return true
}

func (n *Notices) Latest() *Notice {
	n.mu.Lock()
	defer n.mu.Unlock()
	return n.latest
}

// Snapshot returns the current message with the version it was published at.
func (n *Notices) Snapshot() (*Notice, int64) {
	n.mu.Lock()
	defer n.mu.Unlock()
	return n.latest, n.version
}

// ServeHTTP answers the current message, for a client that is not streaming.
func (n *Notices) ServeHTTP(w http.ResponseWriter, _ *http.Request) {
	w.Header().Set("Content-Type", "application/json")
	if latest, _ := n.Snapshot(); latest != nil {
		_ = json.NewEncoder(w).Encode(latest)
		return
	}
	_ = json.NewEncoder(w).Encode(map[string]any{"text": "", "tone": "ok"})
}

// Stream pushes every new message as one SSE event named event, until the client
// leaves. The version is what makes each message arrive once: the change signal
// is buffered, so a signal left over from before this client connected would
// otherwise replay the current message a second time.
func (n *Notices) Stream(event string) http.HandlerFunc {
	return func(w http.ResponseWriter, r *http.Request) {
		flusher, ok := w.(http.Flusher)
		if !ok {
			http.Error(w, "streaming unsupported", http.StatusInternalServerError)
			return
		}
		w.Header().Set("Content-Type", "text/event-stream")
		w.Header().Set("Cache-Control", "no-store")
		w.Header().Set("X-Accel-Buffering", "no")
		w.WriteHeader(http.StatusOK)

		seen := int64(-1)
		send := func() {
			latest, version := n.Snapshot()
			if latest == nil || version == seen {
				return
			}
			seen = version
			body, _ := json.Marshal(latest)
			fmt.Fprintf(w, "event: %s\ndata: %s\n\n", event, body)
			flusher.Flush()
		}
		send()

		ticker := time.NewTicker(20 * time.Second)
		defer ticker.Stop()
		for {
			select {
			case <-r.Context().Done():
				return
			case <-n.changew:
				send()
			case <-ticker.C:
				send()
				fmt.Fprint(w, ":\n\n")
				flusher.Flush()
			}
		}
	}
}
