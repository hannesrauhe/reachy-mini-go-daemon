package robot

import (
	"math"
	"os"
	"testing"
	"time"
)

// Run against the real robot: REACHY_PORT=/dev/ttyACM0 go test -run TestSafeAntennaWiggle -v
// The official daemon must be stopped; the port is exclusive.
func port(t *testing.T) string {
	p := os.Getenv("REACHY_PORT")
	if p == "" {
		t.Skip("set REACHY_PORT=/dev/ttyACM0 to run against the robot")
	}
	return p
}

// TestSafeAntennaWiggle moves one antenna a small delta from wherever it is,
// slow profile, goal synced to present before torque-on.
func TestSafeAntennaWiggle(t *testing.T) {
	r, err := Open(port(t))
	if err != nil {
		t.Fatal(err)
	}
	defer r.Close()

	const antenna = 17 // right_antenna: free-swinging, no stewart linkage
	if err := r.Ping(antenna); err != nil {
		t.Fatalf("ping: %v", err)
	}

	start, err := r.PresentPosition(antenna)
	if err != nil {
		t.Fatalf("present position: %v", err)
	}
	t.Logf("antenna %d at %d ticks (%.3f rad)", antenna, start, TicksToRad(start))

	// End where we started, even if an assertion below fails.
	defer func() {
		if _, err := r.MoveRad(antenna, TicksToRad(start), time.Second); err != nil {
			t.Errorf("return: %v", err)
			return
		}
		back, _ := r.WaitSettled(antenna, 20, 5*time.Second)
		t.Logf("antenna back at %d ticks (%.3f rad)", back, TicksToRad(back))
	}()

	const delta = 0.2
	goal := RadToTicks(TicksToRad(start) + delta)
	if _, err := r.MoveRad(antenna, TicksToRad(start)+delta, time.Second); err != nil {
		t.Fatalf("move: %v", err)
	}

	now, err := r.WaitSettled(antenna, 20, 5*time.Second)
	t.Logf("antenna settled at %d ticks (%.3f rad), goal %d, err %v", now, TicksToRad(now), goal, err)

	moved := float64(now-start) * 2 * math.Pi / TicksPerRev
	if moved < delta/2 {
		t.Fatalf("antenna moved %.3f rad, expected at least %.3f", moved, delta/2)
	}
}
