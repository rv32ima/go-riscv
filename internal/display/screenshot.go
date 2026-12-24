package display

import (
	"image"
	"image/png"
	"os"
)

// CopyXRGB8888ToRGBA converts a little-endian XRGB8888 (B, G, R, X in memory)
// guest framebuffer into standard Go RGBA pixel bytes.
func CopyXRGB8888ToRGBA(dstRGBA, srcXRGB []byte) {
	n := len(srcXRGB)
	if len(dstRGBA) < n {
		n = len(dstRGBA)
	}
	n &^= 3
	for i := 0; i < n; i += 4 {
		dstRGBA[i+0] = srcXRGB[i+2] // R
		dstRGBA[i+1] = srcXRGB[i+1] // G
		dstRGBA[i+2] = srcXRGB[i+0] // B
		dstRGBA[i+3] = 0xff         // A
	}
}

// SavePNG writes an XRGB8888 framebuffer slice out as a PNG image.
func SavePNG(path string, fb []byte, width, height int) error {
	img := image.NewRGBA(image.Rect(0, 0, width, height))
	CopyXRGB8888ToRGBA(img.Pix, fb)
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer f.Close()
	return png.Encode(f, img)
}
