// Package cam serves camera frames over HTTP.
package cam

import (
	"context"
	"errors"
	"fmt"
	"io"
	"math"
	"net/http"
	"strconv"
	"strings"
	"sync"
	"sync/atomic"
	"time"

	"github.com/blackjack/webcam"
)

// Config is the camera setup. Device doubles as the enable switch: an empty
// path means the daemon does not serve a camera at all.
type Config struct {
	Device string
}

func (c Config) Enabled() bool { return c.Device != "" }

// Defaults for a request that names no size or rate.
const (
	DefaultWidth   = 1920
	DefaultHeight  = 1080
	DefaultFPS     = 10
	DefaultQuality = 80 // re-encoding at all means the client wants a smaller file

	boundary        = "frame"
	frameWait       = 500 * time.Millisecond // re-check the client this often
	bufCount        = 8                      // the library default of 256 mmaps far more than we drain
	snapshotFrames  = 15                     // discarded so auto-exposure settles
	snapshotTimeout = 5 * time.Second
	// latestFrameWait bounds how long a snapshot waits for a stream to publish
	// its first frame; a stream that never does has already failed.
	latestFrameWait = 2 * time.Second
)

// ErrNoFrame means the device produced nothing within frameWait; polling it is
// how a disconnect gets noticed.
var ErrNoFrame = errors.New("no frame ready")

// Source is one open camera handing out JPEG frames. The returned slice is the
// caller's to keep.
type Source interface {
	NextFrame() ([]byte, error)
	Close() error
}

// Camera serves one exclusive device. A stream owns it and publishes its
// frames, so a snapshot can answer from those without opening the device.
type Camera struct {
	cfg    Config
	mu     sync.Mutex
	open   func(string, Request) (Source, error)
	busy   atomic.Bool
	latest atomic.Pointer[[]byte]
}

func New(cfg Config) *Camera { return &Camera{cfg: cfg, open: openDevice} }

// Request is what a client asks for. FPS is the rate frames are delivered at;
// the device captures at the closest supported rate at or below it.
type Request struct {
	Width  uint32
	Height uint32
	FPS    int
}

// Shot is one snapshot: the capture mode to read a frame from, plus the size
// and quality to hand it over at. A zero Size means the captured frame as is.
type Shot struct {
	Mode    Request
	Width   uint32
	Height  uint32
	Quality int
}

// ModeError is a size or rate the device does not offer, named alongside the
// modes it does.
type ModeError struct {
	Requested string
	Modes     []string
}

func (e *ModeError) Error() string {
	return fmt.Sprintf("%s not offered by this camera; modes: %s", e.Requested, strings.Join(e.Modes, ", "))
}

// Stream replaces the response with an MJPEG stream until ctx is done.
func (c *Camera) Stream(ctx context.Context, w http.ResponseWriter, req Request) {
	src, release, ok := c.acquire(w, req)
	if !ok {
		return
	}
	defer release()

	flusher, ok := w.(http.Flusher)
	if !ok {
		http.Error(w, "streaming unsupported", http.StatusInternalServerError)
		return
	}
	w.Header().Set("Content-Type", "multipart/x-mixed-replace; boundary="+boundary)
	w.Header().Set("Cache-Control", "no-store")
	w.Header().Set("X-Accel-Buffering", "no")
	w.WriteHeader(http.StatusOK)
	flusher.Flush()

	every := time.Duration(float64(time.Second) / float64(req.FPS))
	var last time.Time
	for {
		if ctx.Err() != nil {
			return
		}
		// Every frame is read because the driver's buffers must be drained; only
		// every nth one is worth the bandwidth, but all of them feed the snapshot.
		frame, err := src.NextFrame()
		if err != nil {
			if !errors.Is(err, ErrNoFrame) {
				return
			}
			continue
		}
		if !isJPEG(frame) {
			continue
		}
		c.latest.Store(&frame)
		if !last.IsZero() && time.Since(last) < every {
			continue
		}
		if err := writePart(w, frame); err != nil {
			return
		}
		flusher.Flush()
		last = time.Now()
	}
}

// Snapshot answers one JPEG frame: the newest one a running stream has
// published, or a fresh capture when the device is free.
func (c *Camera) Snapshot(ctx context.Context, w http.ResponseWriter, shot Shot) {
	if c.busy.Load() {
		c.serveLatest(ctx, w, shot)
		return
	}
	src, release, ok := c.acquire(w, shot.Mode)
	if !ok {
		return
	}
	defer release()

	frame, err := lastFrame(ctx, src, snapshotFrames, snapshotTimeout)
	if err != nil && frame == nil {
		http.Error(w, err.Error(), http.StatusConflict)
		return
	}
	if frame == nil {
		http.Error(w, "no frame from "+c.cfg.Device, http.StatusGatewayTimeout)
		return
	}
	c.serveFrame(w, frame, shot)
}

// serveLatest answers the frame a stream last published, waiting briefly for a
// stream that has only just started to publish one.
func (c *Camera) serveLatest(ctx context.Context, w http.ResponseWriter, shot Shot) {
	deadline := time.Now().Add(latestFrameWait)
	for {
		if p := c.latest.Load(); p != nil {
			c.serveFrame(w, *p, shot)
			return
		}
		if !c.busy.Load() || time.Now().After(deadline) || ctx.Err() != nil {
			http.Error(w, "no frame from "+c.cfg.Device+" yet", http.StatusGatewayTimeout)
			return
		}
		time.Sleep(20 * time.Millisecond)
	}
}

// serveFrame hands over a frame at the size and quality the client asked for.
func (c *Camera) serveFrame(w http.ResponseWriter, frame []byte, shot Shot) {
	out, err := encodeShot(frame, shot.Width, shot.Height, shot.Quality)
	if err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	writeJPEG(w, out)
}

func writeJPEG(w http.ResponseWriter, frame []byte) {
	w.Header().Set("Content-Type", "image/jpeg")
	w.Header().Set("Content-Length", strconv.Itoa(len(frame)))
	w.Write(frame)
}

// lastFrame returns the newest JPEG among the next n frames. The first frames
// after StartStreaming are the driver's stale buffers and predate the camera's
// auto-exposure settling, so the last one is the best picture worth the wait.
func lastFrame(ctx context.Context, src Source, n int, timeout time.Duration) ([]byte, error) {
	deadline := time.Now().Add(timeout)
	var frame []byte
	for seen := 0; seen < n; seen++ {
		if ctx.Err() != nil {
			break
		}
		f, err := src.NextFrame()
		switch {
		case err != nil && !errors.Is(err, ErrNoFrame):
			return frame, err
		case err == nil && isJPEG(f):
			frame = f
		}
		if time.Now().After(deadline) {
			break
		}
	}
	return frame, nil
}

// acquire opens the device for one request, reporting the failure itself. The
// returned release frees the camera, which is what lets another process have
// it as soon as this client is gone.
func (c *Camera) acquire(w http.ResponseWriter, req Request) (Source, func(), bool) {
	if req.FPS <= 0 {
		req.FPS = DefaultFPS
	}
	if !c.mu.TryLock() {
		http.Error(w, "camera "+c.cfg.Device+" is streaming to another client", http.StatusConflict)
		return nil, nil, false
	}
	src, err := c.open(c.cfg.Device, req)
	if err != nil {
		c.mu.Unlock()
		var me *ModeError
		if errors.As(err, &me) {
			http.Error(w, err.Error(), http.StatusBadRequest)
		} else {
			http.Error(w, err.Error(), http.StatusConflict)
		}
		return nil, nil, false
	}
	c.latest.Store(nil)
	c.busy.Store(true)
	return src, func() { src.Close(); c.latest.Store(nil); c.busy.Store(false); c.mu.Unlock() }, true
}

func writePart(w io.Writer, frame []byte) error {
	head := fmt.Sprintf("--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n", boundary, len(frame))
	if _, err := io.WriteString(w, head); err != nil {
		return err
	}
	if _, err := w.Write(frame); err != nil {
		return err
	}
	_, err := io.WriteString(w, "\r\n")
	return err
}

// isJPEG rejects the padding and truncation some UVC bridges put on a buffer,
// which a browser would render as a torn image.
func isJPEG(b []byte) bool {
	if len(b) < 4 || b[0] != 0xFF || b[1] != 0xD8 {
		return false
	}
	for len(b) > 2 && b[len(b)-1] == 0 {
		b = b[:len(b)-1]
	}
	return len(b) >= 4 && b[len(b)-2] == 0xFF && b[len(b)-1] == 0xD9
}

func fourcc(s string) webcam.PixelFormat {
	return webcam.PixelFormat(uint32(s[0]) | uint32(s[1])<<8 | uint32(s[2])<<16 | uint32(s[3])<<24)
}

// The Lite cam only reaches a usable framerate in MJPG; YUYV tops out at 5 fps.
var mjpegCode = fourcc("MJPG")

type v4l2 struct{ cam *webcam.Webcam }

func (d *v4l2) NextFrame() ([]byte, error) {
	if err := d.cam.WaitForFrame(uint32(frameWait / time.Millisecond)); err != nil {
		if _, ok := err.(*webcam.Timeout); ok {
			return nil, ErrNoFrame
		}
		return nil, err
	}
	frame, err := d.cam.ReadFrame()
	if err != nil {
		return nil, err
	}
	if len(frame) == 0 {
		return nil, ErrNoFrame
	}
	// ReadFrame requeues the buffer, so the driver may overwrite it at any time.
	return append([]byte(nil), frame...), nil
}

func (d *v4l2) Close() error { return d.cam.Close() }

// openDevice puts the camera into the requested MJPG mode. Opening succeeds
// even while another process streams from the device: the busy error surfaces
// at the first ioctl that changes state, so every step below can report it.
func openDevice(path string, req Request) (Source, error) {
	w, err := webcam.Open(path)
	if err != nil {
		return nil, fmt.Errorf("open %s: %w", path, err)
	}
	fail := func(err error) error {
		w.Close()
		return fmt.Errorf("%s busy or unusable: %w", path, err)
	}

	sizes := w.GetSupportedFrameSizes(mjpegCode)
	if len(sizes) == 0 {
		w.Close()
		var have []string
		for f, name := range w.GetSupportedFormats() {
			have = append(have, fmt.Sprintf("%s(%s)", name, fourccName(f)))
		}
		return nil, &ModeError{
			Requested: fmt.Sprintf("MJPG %dx%d", req.Width, req.Height),
			Modes:     []string{"no MJPG; formats: " + strings.Join(have, ", ")},
		}
	}
	if !offers(sizes, req.Width, req.Height) {
		w.Close()
		return nil, &ModeError{
			Requested: fmt.Sprintf("%dx%d", req.Width, req.Height),
			Modes:     describe(w, sizes),
		}
	}

	if _, _, _, err := w.SetImageFormat(mjpegCode, req.Width, req.Height); err != nil {
		return nil, fail(err)
	}
	// A driver that refuses S_PARM just keeps its own rate, which still streams.
	if rate, ok := pickRate(w.GetSupportedFramerates(mjpegCode, req.Width, req.Height), req.FPS); ok {
		_ = w.SetFramerate(float32(rate))
	}
	if err := w.SetBufferCount(bufCount); err != nil {
		return nil, fail(err)
	}
	if err := w.StartStreaming(); err != nil {
		return nil, fail(err)
	}
	return &v4l2{cam: w}, nil
}

func fourccName(f webcam.PixelFormat) string {
	v := uint32(f)
	return string([]byte{byte(v), byte(v >> 8), byte(v >> 16), byte(v >> 24)})
}

// offers reports whether any advertised size range admits the request.
func offers(sizes []webcam.FrameSize, width, height uint32) bool {
	for _, s := range sizes {
		in := width >= s.MinWidth && width <= s.MaxWidth && height >= s.MinHeight && height <= s.MaxHeight
		if in && aligns(width, s.MinWidth, s.StepWidth) && aligns(height, s.MinHeight, s.StepHeight) {
			return true
		}
	}
	return false
}

func aligns(v, min, step uint32) bool { return step == 0 || (v-min)%step == 0 }

func describe(w *webcam.Webcam, sizes []webcam.FrameSize) []string {
	out := make([]string, 0, len(sizes))
	for _, s := range sizes {
		var fps []string
		for _, r := range w.GetSupportedFramerates(mjpegCode, s.MaxWidth, s.MaxHeight) {
			lo, hi := fpsRange(r)
			switch {
			case lo <= 0 || math.IsInf(hi, 1):
			case lo == hi:
				fps = append(fps, strconv.Itoa(int(math.Round(lo))))
			default:
				fps = append(fps, fmt.Sprintf("%g-%g", round1(lo), round1(hi)))
			}
		}
		if len(fps) == 0 {
			fps = []string{"unknown"}
		}
		out = append(out, s.GetString()+" at "+strings.Join(fps, "/")+" fps")
	}
	return out
}

func round1(f float64) float64 { return math.Round(f*10) / 10 }

// fpsRange is the framerate span one advertised frame interval covers. V4L2
// reports intervals, so the fastest framerate comes from the shortest interval.
func fpsRange(r webcam.FrameRate) (lo, hi float64) {
	if r.MinNumerator == 0 || r.MinDenominator == 0 {
		return 0, 0
	}
	if r.StepNumerator == 0 && r.StepDenominator == 0 {
		f := float64(r.MinDenominator) / float64(r.MinNumerator)
		return f, f
	}
	if r.MaxNumerator == 0 || r.MaxDenominator == 0 {
		return 0, 0
	}
	return float64(r.MaxDenominator) / float64(r.MaxNumerator),
		float64(r.MinDenominator) / float64(r.MinNumerator)
}

// pickRate chooses the capture rate to ask the device for: the requested one
// when a continuous range admits it, else the highest discrete rate at or below
// it, else the slowest available. ok=false means the device advertised no rates
// at all and should be left alone.
func pickRate(rates []webcam.FrameRate, want int) (float64, bool) {
	w := float64(want)
	var discrete []float64
	var lo, hi float64
	var ranged bool
	for _, r := range rates {
		a, b := fpsRange(r)
		if a <= 0 || math.IsNaN(b) || math.IsInf(b, 1) {
			continue
		}
		if a == b {
			discrete = append(discrete, a)
			continue
		}
		if !ranged || a < lo {
			lo = a
		}
		if !ranged || b > hi {
			hi = b
		}
		ranged = true
	}
	if ranged {
		switch {
		case w < lo:
			return lo, true
		case w > hi:
			return hi, true
		default:
			return w, true
		}
	}
	var best, slowest float64
	for _, f := range discrete {
		if f < slowest || slowest == 0 {
			slowest = f
		}
		if f <= w && f > best {
			best = f
		}
	}
	if best > 0 {
		return best, true
	}
	if slowest > 0 {
		return slowest, true
	}
	return 0, false
}
