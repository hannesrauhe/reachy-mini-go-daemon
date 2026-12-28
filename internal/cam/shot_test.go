package cam

import (
	"bytes"
	"context"
	"image"
	"image/color"
	jpg "image/jpeg"
	"io"
	"net/http"
	"net/http/httptest"
	"strconv"
	"testing"
)

// photo is a real gradient JPEG: resizing has to see varying pixels to tell a
// fitted scale from a stretched one.
func photo(t *testing.T, w, h int) []byte {
	t.Helper()
	img := image.NewRGBA(image.Rect(0, 0, w, h))
	for y := 0; y < h; y++ {
		for x := 0; x < w; x++ {
			img.Set(x, y, color.RGBA{R: uint8(x), G: uint8(y), B: 128, A: 255})
		}
	}
	var buf bytes.Buffer
	if err := jpg.Encode(&buf, img, &jpg.Options{Quality: 95}); err != nil {
		t.Fatal(err)
	}
	return buf.Bytes()
}

func decodeSize(t *testing.T, b []byte) (int, int) {
	t.Helper()
	cfg, _, err := image.DecodeConfig(bytes.NewReader(b))
	if err != nil {
		t.Fatalf("undecodable response: %v", err)
	}
	return cfg.Width, cfg.Height
}

func TestEncodeShotResize(t *testing.T) {
	src := photo(t, 640, 480)
	for _, tc := range []struct {
		name         string
		width        uint32
		height       uint32
		wantW, wantH int
	}{
		{"width only fits height", 320, 0, 320, 240},
		{"height only fits width", 0, 240, 320, 240},
		{"both fit inside", 300, 240, 300, 225},
		{"tall box keeps width", 600, 480, 600, 450},
		{"never enlarges", 4000, 4000, 640, 480},
	} {
		out, err := encodeShot(src, tc.width, tc.height, 0)
		if err != nil {
			t.Errorf("%s: %v", tc.name, err)
			continue
		}
		if w, h := decodeSize(t, out); w != tc.wantW || h != tc.wantH {
			t.Errorf("%s: %dx%d, want %dx%d", tc.name, w, h, tc.wantW, tc.wantH)
		}
	}
}

func TestEncodeShotQuality(t *testing.T) {
	src := photo(t, 640, 480)
	// Quality alone re-encodes at full size, and a lower quality has to shrink
	// the file or it is not reaching the encoder.
	low, err := encodeShot(src, 0, 0, 5)
	if err != nil {
		t.Fatal(err)
	}
	if w, h := decodeSize(t, low); w != 640 || h != 480 {
		t.Errorf("quality-only resize: %dx%d", w, h)
	}
	high, err := encodeShot(src, 0, 0, 95)
	if err != nil {
		t.Fatal(err)
	}
	if len(low) >= len(high) {
		t.Errorf("quality=5 gave %d bytes, quality=95 gave %d", len(low), len(high))
	}
	if len(low) >= len(src) {
		t.Errorf("quality=5 gave %d bytes, source was %d", len(low), len(src))
	}
}

func TestEncodeShotPassthrough(t *testing.T) {
	// Asking for nothing must not re-encode: the untouched device frame is what
	// a plain snapshot costs.
	jpegBytes := photo(t, 64, 48)
	out, err := encodeShot(jpegBytes, 0, 0, 0)
	if err != nil {
		t.Fatal(err)
	}
	if !bytes.Equal(out, jpegBytes) {
		t.Error("frame re-encoded without being asked")
	}
}

func TestEncodeShotGarbage(t *testing.T) {
	if _, err := encodeShot(jpeg(20), 320, 0, 0); err == nil {
		t.Error("marker-only jpeg should fail to decode, not serve an error page as an image")
	}
}

func TestSnapshotServesResizedFrame(t *testing.T) {
	src := &fakeSource{frames: [][]byte{photo(t, 640, 480)}, err: io.EOF}
	rec := httptest.NewRecorder()
	newFake(Config{Device: "/dev/video9"}, src, nil).Snapshot(context.Background(), rec, Shot{Mode: full(), Width: 160})

	if rec.Code != http.StatusOK {
		t.Fatalf("code %d: %s", rec.Code, rec.Body)
	}
	if w, h := decodeSize(t, rec.Body.Bytes()); w != 160 || h != 120 {
		t.Errorf("served %dx%d, want 160x120", w, h)
	}
	if n, _ := strconv.Atoi(rec.Header().Get("Content-Length")); n != rec.Body.Len() {
		t.Errorf("content-length %s != %d bytes", rec.Header().Get("Content-Length"), rec.Body.Len())
	}
}
