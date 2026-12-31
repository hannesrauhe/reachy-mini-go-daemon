package robot

import (
	"encoding/binary"
)

// Sample is one motor's state registers, read in a single transaction.
type Sample struct {
	Name         string  `json:"name"`
	ID           byte    `json:"id"`
	Online       bool    `json:"online"`
	Moving       bool    `json:"moving"`
	GoalTicks    int32   `json:"goal_ticks"`
	PresentTicks int32   `json:"present_ticks"`
	PresentRad   float64 `json:"present_rad"`
	Current      int16   `json:"current_ma"`
	Velocity     int32   `json:"velocity"`
	Voltage      float64 `json:"voltage_v"`
	Temperature  byte    `json:"temperature_c"`
}

// The XL330 state registers are contiguous from goal_position to
// present_temperature, so one read carries both halves of a move.
const (
	stateReg   = RegGoalPosition // 116
	stateBytes = 147 - stateReg  // 31

	goalOffset      = 0
	movingOffset    = RegMoving - stateReg
	currentOffset   = 126 - stateReg
	velocityOffset  = 128 - stateReg
	positionOffset  = RegPresentPosition - stateReg
	voltageOffset   = 144 - stateReg
	temperatureByte = 146 - stateReg
)

// Poll reads the state block of each id, one transaction per motor. A motor
// that does not answer comes back offline rather than failing the sample.
func (r *Robot) Poll(ids []byte) []Sample {
	out := make([]Sample, 0, len(ids))
	for _, id := range ids {
		s := Sample{ID: id}
		s.Name, _ = MotorName(id)
		b, err := r.readState(id)
		if err != nil {
			out = append(out, s)
			continue
		}
		s.Online = true
		s.GoalTicks = int32(binary.LittleEndian.Uint32(b[goalOffset:]))
		s.Moving = b[movingOffset] != 0
		s.Current = int16(binary.LittleEndian.Uint16(b[currentOffset:]))
		s.Velocity = int32(binary.LittleEndian.Uint32(b[velocityOffset:]))
		s.PresentTicks = int32(binary.LittleEndian.Uint32(b[positionOffset:]))
		s.PresentRad = TicksToRad(s.PresentTicks)
		s.Voltage = float64(binary.LittleEndian.Uint16(b[voltageOffset:])) / 10
		s.Temperature = b[temperatureByte]
		out = append(out, s)
	}
	return out
}

func (r *Robot) readState(id byte) ([]byte, error) {
	r.mu.Lock()
	defer r.mu.Unlock()
	return r.bus.Read(id, stateReg, stateBytes)
}
