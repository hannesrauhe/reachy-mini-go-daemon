// Package dxl speaks Dynamixel protocol v2 over a serial bus.
//
// Packet: FF FF FD 00 | ID | LEN_L LEN_H | INSTR | PARAMS | CRC_L CRC_H.
// LEN counts INSTR, PARAMS and CRC. PARAMS (out) and the status body (in) are
// byte-stuffed: an extra FD follows every FF FF FD, and LEN/CRC cover the
// stuffed bytes. See reference/rustypot/src/dynamixel_protocol/v2.rs.
package dxl

import "fmt"

const (
	instrPing  = 0x01
	instrRead  = 0x02
	instrWrite = 0x03

	statusMarker = 0x55
	headerSize   = 7
)

// ErrBadPacket reports a status packet that fails header, length or CRC checks.
var ErrBadPacket = fmt.Errorf("dxl: malformed status packet")

func crc16(data []byte) uint16 {
	var crc uint16
	for _, b := range data {
		crc ^= uint16(b) << 8
		for i := 0; i < 8; i++ {
			if crc&0x8000 != 0 {
				crc = (crc << 1) ^ 0x8005
			} else {
				crc <<= 1
			}
		}
	}
	return crc
}

func stuff(params []byte) []byte {
	out := make([]byte, 0, len(params))
	run := 0
	for _, b := range params {
		out = append(out, b)
		switch {
		case (run == 0 || run == 1) && b == 0xFF:
			run++
		case run == 2 && b == 0xFF:
			run = 2
		case run == 2 && b == 0xFD:
			out = append(out, 0xFD)
			run = 0
		case b == 0xFF:
			run = 1
		default:
			run = 0
		}
	}
	return out
}

func unstuff(data []byte) []byte {
	out := make([]byte, 0, len(data))
	run := 0
	for _, b := range data {
		if run == 3 {
			run = 0
			if b == 0xFD {
				continue
			}
		}
		switch {
		case (run == 0 || run == 1) && b == 0xFF:
			run++
		case run == 2 && b == 0xFF:
			run = 2
		case run == 2 && b == 0xFD:
			run = 3
		case b == 0xFF:
			run = 1
		default:
			run = 0
		}
		out = append(out, b)
	}
	return out
}

func buildPacket(id, instr byte, params []byte) []byte {
	sp := stuff(params)
	pkt := []byte{0xFF, 0xFF, 0xFD, 0x00, id}
	n := uint16(len(sp) + 3)
	pkt = append(pkt, byte(n), byte(n>>8), instr)
	pkt = append(pkt, sp...)
	c := crc16(pkt)
	return append(pkt, byte(c), byte(c>>8))
}

// parseStatus decodes a complete status packet into its id, error byte and params.
func parseStatus(b []byte) (id, errByte byte, params []byte, err error) {
	if len(b) < headerSize+3 {
		return 0, 0, nil, ErrBadPacket
	}
	want := crc16(b[:len(b)-2])
	got := uint16(b[len(b)-2]) | uint16(b[len(b)-1])<<8
	if want != got {
		return 0, 0, nil, fmt.Errorf("dxl: crc mismatch: got %04x want %04x", got, want)
	}
	payload := uint16(b[5]) | uint16(b[6])<<8
	if b[0] != 0xFF || b[1] != 0xFF || b[2] != 0xFD || b[3] != 0x00 ||
		b[7] != statusMarker || int(payload) != len(b)-headerSize {
		return 0, 0, nil, ErrBadPacket
	}
	body := unstuff(b[8 : len(b)-2])
	return b[4], body[0], body[1:], nil
}
