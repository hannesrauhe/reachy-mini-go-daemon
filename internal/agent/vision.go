package agent

import (
	"context"
	"log"
	"sync"
	"time"
)

// vision watches for change in what the camera sees. The poll rate follows the
// daemon: a snapshot answered from a running stream's latest frame is nearly
// free, while one that has to open the device pays for the auto-exposure settle,
// so polling that path quickly would only load the bus and the Pi.
type vision struct {
	client *Client
	cfg    Config
	log    *log.Logger

	// onFire reports a change worth waking the model, and whether the agent is
	// allowed to look at all right now.
	onFire func(Motion)
	armed  func() bool
	quiet  func() bool

	mu          sync.Mutex
	before      gray
	beforeFrame []byte
	warm        bool
}

// Big enough to show the model what changed, small enough to fetch every poll.
const (
	diffFrameWidth   = 320
	diffFrameQuality = 60
)

func newVision(client *Client, cfg Config, logger *log.Logger, onFire func(Motion), armed, quiet func() bool) *vision {
	return &vision{client: client, cfg: cfg, log: logger, onFire: onFire, armed: armed, quiet: quiet}
}

func (v *vision) Run(ctx context.Context) {
	t := time.NewTicker(time.Second)
	defer t.Stop()
	next := time.Now()
	for {
		select {
		case <-ctx.Done():
			return
		case <-t.C:
		}
		if time.Now().Before(next) || !v.armed() {
			continue
		}
		start := time.Now()
		frame, err := v.client.Snapshot(ctx, diffFrameWidth, diffFrameQuality)
		if err != nil {
			v.log.Printf("vision: %v", err)
			next = time.Now().Add(v.cfg.DiffEvery)
			continue
		}
		// A fast answer means a stream is publishing frames, which is the only
		// situation where watching at a few frames a second costs nothing.
		v.warm = time.Since(start) < v.cfg.DiffWarm
		now, err := thumbnail(frame)
		if err != nil {
			v.log.Printf("vision: %v", err)
			continue
		}
		v.mu.Lock()
		before, beforeFrame := v.before, v.beforeFrame
		v.before, v.beforeFrame = now, frame
		v.mu.Unlock()

		if len(before) == 0 {
			continue
		}
		// The agent's own moves sweep the whole image. Keep the baseline current so
		// the next real change is measured from here, but do not report this one.
		if d := before.change(now); d > v.cfg.DiffThresh && !(v.quiet != nil && v.quiet()) {
			v.onFire(Motion{Change: d, Before: beforeFrame, After: frame})
		}

		next = time.Now().Add(v.cfg.DiffEvery)
		if v.warm {
			next = time.Now().Add(v.cfg.DiffWarm)
		}
	}
}
