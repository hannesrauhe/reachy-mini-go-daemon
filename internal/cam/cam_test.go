package cam

import (
	"context"
	"errors"
	"fmt"
	"io"
	"net/http"
	"net/http/httptest"
	"strconv"
	"strings"
	"testing"
	"time"

	"github.com/blackjack/webcam"
)

func jpeg(n int) []byte {
	b := make([]byte, 0, n+2)
	b = append(b, 0xFF, 0xD8)
	for i := 0; i < n; i++ {
		b = append(b, byte('a'+i%26))
	}
	return append(b, 0xFF, 0xD9)
}

type fakeSource struct {
	frames [][]byte
	err    error // returned once frames is drained
	gap    time.Duration
	closed bool
}

func (f *fakeSource) NextFrame() ([]byte, error) {
	if len(f.frames) > 0 {
		if f.gap > 0 {
			time.Sleep(f.gap)
		}
		frame := f.frames[0]
		f.frames = f.frames[1:]
		return frame, nil
	}
	if f.err != nil {
		return nil, f.err
	}
	return jpeg(8), nil
}

func (f *fakeSource) Close() error { f.closed = true; return nil }

func newFake(cfg Config, src Source, err error) *Camera {
	return &Camera{cfg: cfg, open: func(string, Request) (Source, error) { return src, err }}
}

func streamHandler(c *Camera, req Request) http.Handler {
	return http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) { c.Stream(r.Context(), w, req) })
}

func snapshotHandler(c *Camera, shot Shot) http.Handler {
	return http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) { c.Snapshot(r.Context(), w, shot) })
}

func full() Request { return Request{DefaultWidth, DefaultHeight, DefaultFPS} }

func shot() Shot { return Shot{Mode: full()} }

func TestPickRate(t *testing.T) {
	// V4L2 advertises a frame interval, so 30 fps is 1/30 s.
	discrete := func(fps ...float64) []webcam.FrameRate {
		var out []webcam.FrameRate
		for _, f := range fps {
			out = append(out, webcam.FrameRate{MinNumerator: 1, MinDenominator: uint32(f)})
		}
		return out
	}
	// Stepwise: intervals from 1/60 s to 1/1 s in 1 s steps, so 1..60 fps.
	stepwise := webcam.FrameRate{MinNumerator: 1, MinDenominator: 60, MaxNumerator: 1, MaxDenominator: 1, StepNumerator: 1, StepDenominator: 1}

	if r, ok := pickRate(discrete(60, 30, 5), 30); !ok || r != 30 {
		t.Errorf("exact: %v %v", r, ok)
	}
	if r, ok := pickRate(discrete(60, 30, 5), 10); !ok || r != 5 {
		t.Errorf("below all: %v %v", r, ok)
	}
	if r, ok := pickRate(discrete(60, 30), 90); !ok || r != 60 {
		t.Errorf("above all: %v %v", r, ok)
	}
	if r, ok := pickRate([]webcam.FrameRate{stepwise}, 10); !ok || r != 10 {
		t.Errorf("continuous: %v %v", r, ok)
	}
	if r, ok := pickRate([]webcam.FrameRate{stepwise}, 1000); !ok || r != 60 {
		t.Errorf("continuous above range: %v %v", r, ok)
	}
	if _, ok := pickRate(nil, 10); ok {
		t.Error("no rates advertised should not pick one")
	}
}

func TestIsJPEG(t *testing.T) {
	if !isJPEG(jpeg(10)) {
		t.Error("valid jpeg rejected")
	}
	padded := append(jpeg(10), 0, 0, 0)
	if !isJPEG(padded) {
		t.Error("zero-padded jpeg rejected")
	}
	if isJPEG([]byte("not an image")) {
		t.Error("garbage accepted")
	}
	truncated := append(jpeg(10)[:len(jpeg(10))-2], 'x', 'y')
	if isJPEG(truncated) {
		t.Error("truncated jpeg accepted")
	}
}

func TestStreamFraming(t *testing.T) {
	// 6 ms between frames clears the 4.2 ms gap fps=240 asks for, so both frames
	// are written and the stream then ends on the device error.
	src := &fakeSource{frames: [][]byte{jpeg(20), jpeg(30)}, err: errors.New("device gone"), gap: 6 * time.Millisecond}
	c := newFake(Config{Device: "/dev/video9"}, src, nil)
	srv := httptest.NewServer(streamHandler(c, Request{DefaultWidth, DefaultHeight, 240}))
	defer srv.Close()

	resp, err := http.Get(srv.URL + "/")
	if err != nil {
		t.Fatal(err)
	}
	defer resp.Body.Close()
	if ct := resp.Header.Get("Content-Type"); ct != "multipart/x-mixed-replace; boundary=frame" {
		t.Errorf("content-type: %q", ct)
	}
	body, err := io.ReadAll(resp.Body)
	if err != nil {
		t.Fatal(err)
	}
	for _, want := range []string{
		"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 24\r\n\r\n",
		"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 34\r\n\r\n",
	} {
		if !strings.Contains(string(body), want) {
			t.Errorf("missing part header %q in %d bytes", want, len(body))
		}
	}
	if parts := strings.Count(string(body), "--frame"); parts != 2 {
		t.Errorf("parts: %d", parts)
	}
	if !src.closed {
		t.Error("source left open after the stream ended")
	}
}

func TestStreamThrottlesWrites(t *testing.T) {
	// Five frames 100 ms apart all fall inside the 1 s gap fps=1 asks for, so
	// only the first is worth writing.
	frames := [][]byte{jpeg(8), jpeg(8), jpeg(8), jpeg(8), jpeg(8)}
	src := &fakeSource{frames: frames, err: ErrNoFrame, gap: 100 * time.Millisecond}
	c := newFake(Config{Device: "/dev/video9"}, src, nil)
	srv := httptest.NewServer(streamHandler(c, Request{DefaultWidth, DefaultHeight, 1}))
	defer srv.Close()

	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	req, err := http.NewRequestWithContext(ctx, "GET", srv.URL+"/", nil)
	if err != nil {
		t.Fatal(err)
	}
	resp, err := http.DefaultClient.Do(req)
	if err != nil {
		t.Fatal(err)
	}
	defer resp.Body.Close()
	head := make([]byte, 64)
	if _, err := io.ReadFull(resp.Body, head); err != nil {
		t.Fatal(err)
	}
	if parts := strings.Count(string(head), "--frame"); parts != 1 {
		t.Errorf("fps=1 wrote %d parts in the first 64 bytes, want 1", parts)
	}
}

func TestStreamStopsWhenClientLeaves(t *testing.T) {
	src := &fakeSource{frames: [][]byte{jpeg(8)}, err: ErrNoFrame}
	c := newFake(Config{Device: "/dev/video9"}, src, nil)
	done := make(chan struct{})
	srv := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		c.Stream(r.Context(), w, Request{DefaultWidth, DefaultHeight, 240})
		close(done)
	}))
	defer srv.Close()

	ctx, cancel := context.WithCancel(context.Background())
	req, err := http.NewRequestWithContext(ctx, "GET", srv.URL+"/", nil)
	if err != nil {
		t.Fatal(err)
	}
	resp, err := http.DefaultClient.Do(req)
	if err != nil {
		t.Fatal(err)
	}
	defer resp.Body.Close()

	// The first part proves the stream is live; leaving then must end it even
	// though the device keeps reporting "no frame ready".
	head := make([]byte, 64)
	if _, err := io.ReadFull(resp.Body, head); err != nil {
		t.Fatal(err)
	}
	if !strings.Contains(string(head), "--frame") {
		t.Fatalf("no part written: %q", head)
	}
	cancel()
	select {
	case <-done:
	case <-time.After(2 * time.Second):
		t.Fatal("stream outlived the client")
	}
	if !src.closed {
		t.Error("source left open after the client left")
	}
}

func TestSnapshotFromRunningStream(t *testing.T) {
	// The stream drains the device forever, so a snapshot that opened the device
	// a second time would either fail or stall on this source.
	var opens int
	src := &fakeSource{frames: [][]byte{jpeg(44)}, err: ErrNoFrame}
	c := &Camera{cfg: Config{Device: "/dev/video9"}, open: func(string, Request) (Source, error) { opens++; return src, nil }}
	srv := httptest.NewServer(http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		if r.URL.Path == "/stream" {
			c.Stream(r.Context(), w, full())
			return
		}
		c.Snapshot(r.Context(), w, shot())
	}))
	defer srv.Close()

	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	req, err := http.NewRequestWithContext(ctx, "GET", srv.URL+"/stream", nil)
	if err != nil {
		t.Fatal(err)
	}
	resp, err := http.DefaultClient.Do(req)
	if err != nil {
		t.Fatal(err)
	}
	defer resp.Body.Close()
	head := make([]byte, 64)
	if _, err := io.ReadFull(resp.Body, head); err != nil {
		t.Fatal(err)
	}

	rec := httptest.NewRecorder()
	c.Snapshot(context.Background(), rec, shot())
	if rec.Code != http.StatusOK {
		t.Fatalf("code %d: %s", rec.Code, rec.Body)
	}
	if body := rec.Body.Bytes(); len(body) != 48 || !isJPEG(body) {
		t.Errorf("served %d bytes, want the stream's frame", len(body))
	}
	if opens != 1 {
		t.Errorf("device opened %d times, want the stream's frames only", opens)
	}
}

func TestSnapshotStreamWithoutFrames(t *testing.T) {
	c := newFake(Config{Device: "/dev/video9"}, &fakeSource{err: ErrNoFrame}, nil)
	c.busy.Store(true)
	ctx, cancel := context.WithTimeout(context.Background(), 100*time.Millisecond)
	defer cancel()
	rec := httptest.NewRecorder()
	c.Snapshot(ctx, rec, shot())
	if rec.Code != http.StatusGatewayTimeout {
		t.Fatalf("code %d: %s", rec.Code, rec.Body)
	}
}

func TestBusyIsConflict(t *testing.T) {
	c := newFake(Config{Device: "/dev/video9"}, &fakeSource{}, nil)
	c.mu.Lock()
	defer c.mu.Unlock()

	rec := httptest.NewRecorder()
	streamHandler(c, full()).ServeHTTP(rec, httptest.NewRequest("GET", "/camera/stream", nil))
	if rec.Code != http.StatusConflict {
		t.Fatalf("code %d: %s", rec.Code, rec.Body)
	}
	if !strings.Contains(rec.Body.String(), "/dev/video9") {
		t.Errorf("body does not name the device: %s", rec.Body)
	}
}

func TestOpenErrors(t *testing.T) {
	rec := httptest.NewRecorder()
	newFake(Config{Device: "/dev/video9"}, nil, &ModeError{Requested: "640x480", Modes: []string{"1920x1080 at 60 fps"}}).
		Snapshot(context.Background(), rec, Shot{Mode: Request{640, 480, DefaultFPS}})
	if rec.Code != http.StatusBadRequest {
		t.Fatalf("mode error: %d", rec.Code)
	}
	if !strings.Contains(rec.Body.String(), "1920x1080") {
		t.Errorf("modes not reported: %s", rec.Body)
	}

	rec = httptest.NewRecorder()
	newFake(Config{Device: "/dev/video9"}, nil, fmt.Errorf("/dev/video9 busy or unusable: device or resource busy")).
		Snapshot(context.Background(), rec, shot())
	if rec.Code != http.StatusConflict {
		t.Fatalf("busy: %d", rec.Code)
	}
	if c := newFake(Config{}, nil, nil); c.cfg.Enabled() {
		t.Error("empty device should not count as enabled")
	}
}

func TestSnapshot(t *testing.T) {
	src := &fakeSource{frames: [][]byte{jpeg(40), jpeg(44)}, err: io.EOF}
	rec := httptest.NewRecorder()
	newFake(Config{Device: "/dev/video9"}, src, nil).Snapshot(context.Background(), rec, shot())

	if rec.Code != http.StatusOK {
		t.Fatalf("code %d: %s", rec.Code, rec.Body)
	}
	if ct := rec.Header().Get("Content-Type"); ct != "image/jpeg" {
		t.Errorf("content-type: %q", ct)
	}
	body := rec.Body.Bytes()
	if len(body) != 48 || body[2] != 'a' {
		t.Errorf("served %d bytes, want the newest frame", len(body))
	}
	if n, _ := strconv.Atoi(rec.Header().Get("Content-Length")); n != len(body) {
		t.Errorf("content-length %s != %d bytes", rec.Header().Get("Content-Length"), len(body))
	}
	if !src.closed {
		t.Error("source left open after the snapshot")
	}
}

func TestSnapshotNoFrame(t *testing.T) {
	src := &fakeSource{err: ErrNoFrame}
	done := make(chan int, 1)
	c := newFake(Config{Device: "/dev/video9"}, src, nil)
	go func() {
		rec := httptest.NewRecorder()
		c.Snapshot(context.Background(), rec, shot())
		done <- rec.Code
	}()
	select {
	case code := <-done:
		if code != http.StatusGatewayTimeout {
			t.Fatalf("code %d", code)
		}
	case <-time.After(2 * time.Second):
		t.Fatal("snapshot did not give up")
	}
}
