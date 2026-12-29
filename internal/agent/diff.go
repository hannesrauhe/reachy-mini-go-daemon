package agent

import (
	"bytes"
	"fmt"
	"image"
	jpg "image/jpeg"

	xdraw "golang.org/x/image/draw"
)

// diffW/diffH is what a frame is reduced to before comparison. Small enough that
// a person shifting in their chair is noise and a new object in view is not, and
// small enough that the comparison itself costs nothing next to the fetch.
const (
	diffW = 32
	diffH = 18
)

// gray is a frame reduced to a thumbnail, which is all a change detector needs.
type gray []byte

func thumbnail(jpegBytes []byte) (gray, error) {
	src, err := jpg.Decode(bytes.NewReader(jpegBytes))
	if err != nil {
		return nil, fmt.Errorf("decode: %w", err)
	}
	dst := image.NewGray(image.Rect(0, 0, diffW, diffH))
	xdraw.CatmullRom.Scale(dst, dst.Bounds(), src, src.Bounds(), xdraw.Src, nil)
	return gray(dst.Pix), nil
}

// change is the mean absolute difference per pixel, on 0..255.
func (g gray) change(other gray) float64 {
	if len(g) != len(other) || len(g) == 0 {
		return 255
	}
	var sum int64
	for i := range g {
		d := int64(g[i]) - int64(other[i])
		if d < 0 {
			d = -d
		}
		sum += d
	}
	return float64(sum) / float64(len(g))
}
