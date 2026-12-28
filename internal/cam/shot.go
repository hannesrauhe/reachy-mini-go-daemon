package cam

import (
	"bytes"
	"fmt"
	"image"
	jpg "image/jpeg"
	"math"

	xdraw "golang.org/x/image/draw"
)

// encodeShot re-encodes a JPEG at the requested size and quality. A shot that
// asks for neither comes back as the untouched device frame.
func encodeShot(frame []byte, width, height uint32, quality int) ([]byte, error) {
	if width == 0 && height == 0 && quality <= 0 {
		return frame, nil
	}
	src, err := jpg.Decode(bytes.NewReader(frame))
	if err != nil {
		return nil, fmt.Errorf("decode frame: %w", err)
	}
	b := src.Bounds()
	out := src
	if w, h := fit(b.Dx(), b.Dy(), width, height); w != b.Dx() || h != b.Dy() {
		dst := image.NewRGBA(image.Rect(0, 0, w, h))
		xdraw.CatmullRom.Scale(dst, dst.Bounds(), src, b, xdraw.Src, nil)
		out = dst
	}
	if quality <= 0 {
		quality = DefaultQuality
	}
	var buf bytes.Buffer
	if err := jpg.Encode(&buf, out, &jpg.Options{Quality: quality}); err != nil {
		return nil, fmt.Errorf("encode frame: %w", err)
	}
	return buf.Bytes(), nil
}

// fit is the largest size with the source's aspect ratio that fits inside the
// box, never enlarged: upscaling a frame buys a reader nothing and costs memory.
// A zero edge leaves that edge unbounded.
func fit(srcW, srcH int, width, height uint32) (int, int) {
	if width == 0 && height == 0 {
		return srcW, srcH
	}
	scale := 1.0
	if width > 0 {
		scale = math.Min(scale, float64(width)/float64(srcW))
	}
	if height > 0 {
		scale = math.Min(scale, float64(height)/float64(srcH))
	}
	if scale >= 1 {
		return srcW, srcH
	}
	return max(int(math.Round(float64(srcW)*scale)), 1), max(int(math.Round(float64(srcH)*scale)), 1)
}
