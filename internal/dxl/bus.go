package dxl

import (
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"time"

	"go.bug.st/serial"
)

// Bus is one master on a half-duplex Dynamixel bus. It is not safe for
// concurrent use; callers hold a lock.
type Bus struct {
	port        serial.Port
	readTimeout time.Duration
}

// Open opens the serial port at baud (the Reachy Mini bus runs at 1_000_000).
func Open(path string, baud int) (*Bus, error) {
	p, err := serial.Open(path, &serial.Mode{BaudRate: baud})
	if err != nil {
		return nil, fmt.Errorf("dxl: open %s: %w", path, err)
	}
	const readTimeout = 100 * time.Millisecond
	if err := p.SetReadTimeout(readTimeout); err != nil {
		p.Close()
		return nil, err
	}
	return &Bus{port: p, readTimeout: readTimeout}, nil
}

func (b *Bus) Close() error { return b.port.Close() }

// ErrNoResponse means the motor did not answer within the read timeout.
var ErrNoResponse = errors.New("dxl: no motor answered; check the robot is powered on, or restart the daemon after a USB reconnect")

func (b *Bus) request(pkt []byte) (id, errByte byte, params []byte, err error) {
	if err = b.port.ResetInputBuffer(); err != nil {
		return
	}
	if _, err = b.port.Write(pkt); err != nil {
		return
	}
	hdr := make([]byte, headerSize)
	if err = b.readFull(hdr); err != nil {
		return
	}
	rest := make([]byte, uint16(hdr[5])|uint16(hdr[6])<<8)
	if err = b.readFull(rest); err != nil {
		return
	}
	return parseStatus(append(hdr, rest...))
}

// Port.Read returns (0, nil) when its timeout expires, so the loop needs its
// own deadline: bail out once readTimeout passes without a single new byte.
func (b *Bus) readFull(dst []byte) error {
	deadline := time.Now().Add(b.readTimeout)
	got := 0
	for got < len(dst) {
		n, err := b.port.Read(dst[got:])
		got += n
		if n > 0 {
			deadline = time.Now().Add(b.readTimeout)
		}
		if err != nil || time.Now().After(deadline) {
			if got == 0 {
				return ErrNoResponse
			}
			return io.ErrUnexpectedEOF
		}
	}
	return nil
}

// Ping checks that a motor with the given id answers.
func (b *Bus) Ping(id byte) error {
	_, eb, _, err := b.request(buildPacket(id, instrPing, nil))
	if err != nil {
		return err
	}
	return motorError(id, eb)
}

// Read reads n bytes starting at register reg.
func (b *Bus) Read(id byte, reg, n uint16) ([]byte, error) {
	params := []byte{byte(reg), byte(reg >> 8), byte(n), byte(n >> 8)}
	_, eb, p, err := b.request(buildPacket(id, instrRead, params))
	if err != nil {
		return nil, err
	}
	if err := motorError(id, eb); err != nil {
		return nil, err
	}
	if len(p) != int(n) {
		return nil, io.ErrUnexpectedEOF
	}
	return p, nil
}

// Write writes data to register reg.
func (b *Bus) Write(id byte, reg uint16, data []byte) error {
	params := append([]byte{byte(reg), byte(reg >> 8)}, data...)
	_, eb, _, err := b.request(buildPacket(id, instrWrite, params))
	if err != nil {
		return err
	}
	return motorError(id, eb)
}

func (b *Bus) ReadU8(id byte, reg uint16) (byte, error) {
	p, err := b.Read(id, reg, 1)
	if err != nil {
		return 0, err
	}
	return p[0], nil
}

func (b *Bus) ReadU16(id byte, reg uint16) (uint16, error) {
	p, err := b.Read(id, reg, 2)
	if err != nil {
		return 0, err
	}
	return binary.LittleEndian.Uint16(p), nil
}

func (b *Bus) ReadU32(id byte, reg uint16) (uint32, error) {
	p, err := b.Read(id, reg, 4)
	if err != nil {
		return 0, err
	}
	return binary.LittleEndian.Uint32(p), nil
}

func (b *Bus) ReadI32(id byte, reg uint16) (int32, error) {
	v, err := b.ReadU32(id, reg)
	return int32(v), err
}

func (b *Bus) WriteU8(id byte, reg uint16, v byte) error {
	return b.Write(id, reg, []byte{v})
}

func (b *Bus) WriteU32(id byte, reg uint16, v uint32) error {
	buf := make([]byte, 4)
	binary.LittleEndian.PutUint32(buf, v)
	return b.Write(id, reg, buf)
}

// Protocol v2 reports the error code as a number in bits 0-6 of the error byte;
// bit 7 is a latched hardware alert and does not mean the instruction failed.
var errorNames = map[byte]string{
	1: "result fail", 2: "instruction", 3: "checksum", 4: "range",
	5: "length", 6: "limit", 7: "access",
}

func motorError(id, eb byte) error {
	code := eb & 0x7F
	if code == 0 {
		return nil
	}
	name := errorNames[code]
	if name == "" {
		name = fmt.Sprintf("error byte %#x", eb)
	}
	return fmt.Errorf("dxl: motor %d: %s", id, name)
}
