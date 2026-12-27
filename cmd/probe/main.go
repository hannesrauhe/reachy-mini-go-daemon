// Command probe dumps one motor's state registers. Usage: go run ./cmd/probe [id]
package main

import (
	"fmt"
	"os"

	"github.com/hannesrauhe/reachy-mini-go-daemon/internal/dxl"
	"github.com/hannesrauhe/reachy-mini-go-daemon/internal/robot"
)

func main() {
	id := byte(17)
	if len(os.Args) > 1 {
		fmt.Sscanf(os.Args[1], "%d", &id)
	}
	bus, err := dxl.Open("/dev/ttyACM0", robot.Baud)
	if err != nil {
		panic(err)
	}
	defer bus.Close()

	if err := bus.Ping(id); err != nil {
		fmt.Println("ping:", err)
		return
	}
	reg := func(name string, r uint16) {
		v, err := bus.ReadU8(id, r)
		fmt.Printf("%-22s %#04x = %d  err=%v\n", name, r, v, err)
	}
	reg32 := func(name string, r uint16) {
		v, err := bus.ReadI32(id, r)
		fmt.Printf("%-22s %#04x = %d  err=%v\n", name, r, v, err)
	}
	reg("operating_mode", 11)
	reg("shutdown", 63)
	reg("torque_enable", 64)
	reg("hardware_error", 70)
	reg32("max_position_limit", 48)
	reg32("min_position_limit", 52)
	reg("moving", 122)
	reg32("goal_position", 116)
	reg32("present_position", 132)
	reg32("profile_velocity", 112)
	reg32("present_current", 126)
	v, err := bus.ReadU16(id, 144)
	fmt.Printf("%-22s %#04x = %.1f V  err=%v\n", "present_voltage", 144, float64(v)/10, err)
}
