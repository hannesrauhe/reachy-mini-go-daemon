// Command diag drives the robot through a scripted sequence and reports which
// motors oscillate (the audible rattle) while holding after each move.
package main

import (
	"flag"
	"fmt"
	"math"
	"os"
	"time"

	"github.com/hannesrauhe/goreachable/motors/dxl"
	"github.com/hannesrauhe/goreachable/motors/kin"
	"github.com/hannesrauhe/goreachable/motors/robot"
)

const (
	homeRight = -0.1745 // antennas parked at ±10°, as /home leaves them
	homeLeft  = +0.1745
	settleTol = 30 // ticks
)

func main() {
	port := flag.String("serial", "/dev/ttyACM0", "motor bus serial port")
	hold := flag.Duration("hold", 4*time.Second, "how long to watch the motors after each move")
	dur := flag.Duration("duration", 2*time.Second, "how long each move takes, head and antennas alike")
	maxVel := flag.Uint("max-velocity", robot.DefaultMaxVelocity, "cap on the profile velocity duration derives")
	target := flag.String("target", "both", "which motors to drive: antennas, head or both")
	probe := flag.Bool("probe", false, "dump motor registers and exit, without moving or writing gains")
	flag.Parse()

	var wantAnt, wantHead bool
	switch *target {
	case "antennas":
		wantAnt = true
	case "head":
		wantHead = true
	case "both":
		wantAnt, wantHead = true, true
	default:
		fmt.Fprintf(os.Stderr, "bad -target %q, want antennas, head or both\n", *target)
		os.Exit(1)
	}

	if *probe {
		runProbe(*port, flag.Args())
		return
	}

	r, err := robot.Open(*port)
	if err != nil {
		fmt.Fprintf(os.Stderr, "open %s: %v (is the daemon still running?)\n", *port, err)
		os.Exit(1)
	}
	defer r.Close()
	r.SetMaxVelocity(uint32(*maxVel))

	var k *kin.Kin
	var home [7]float64
	if wantHead {
		var err error
		if k, err = kin.New(); err != nil {
			fmt.Fprintln(os.Stderr, "kinematics:", err)
			os.Exit(1)
		}
		if home, err = homeJoints(k); err != nil {
			fmt.Fprintln(os.Stderr, "home pose:", err)
			os.Exit(1)
		}
	}

	ids := make([]byte, 0, 9)
	if wantAnt {
		ids = append(ids, 17, 18)
	}
	if wantHead {
		ids = append(ids, robot.HeadIDs[:]...)
	}

	fmt.Println("motor          P    I    D  (written by Open)")
	for _, m := range robot.Motors {
		p, i, d, err := r.PIDGains(m.ID)
		if err != nil {
			fmt.Printf("%-14s err %v\n", m.Name, err)
			continue
		}
		fmt.Printf("%-14s %4d %4d %4d\n", m.Name, p, i, d)
	}

	steps := []step{{"home", func() error { return goHome(r, home, *dur, wantAnt, wantHead) }}}
	if wantAnt {
		steps = append(steps,
			step{"antennas up", func() error { return moveAntennas(r, homeRight-0.5, homeLeft+0.5, *dur) }},
			step{"antennas droop", func() error { return moveAntennas(r, -2.9, 2.9, *dur) }},
			step{"antennas neutral", func() error { return moveAntennas(r, homeRight, homeLeft, *dur) }})
	}
	if wantHead {
		steps = append(steps,
			step{"head yaw left", func() error { return moveHeadYaw(r, k, 0.6, *dur) }},
			step{"head pitch up", func() error { return moveHeadPitch(r, k, 0.3, *dur) }})
	}
	steps = append(steps, step{"home", func() error { return goHome(r, home, *dur, wantAnt, wantHead) }})

	for _, s := range steps {
		fmt.Printf("\n== %s ==\n", s.name)
		if err := s.run(); err != nil {
			fmt.Println("move failed:", err)
			continue
		}
		diagnose(r, ids, *hold)
	}
}

// step is one scripted move followed by an observation window.
type step struct {
	name string
	run  func() error
}

func homeJoints(k *kin.Kin) ([7]float64, error) {
	q, err := k.IK(kin.PoseXYZRPY(0, 0, 0, 0, 0, 0), 0)
	if err != nil {
		return [7]float64{}, err
	}
	return [7]float64{0, q[0], q[1], q[2], q[3], q[4], q[5]}, nil
}

func goHome(r *robot.Robot, home [7]float64, dur time.Duration, ant, head bool) error {
	if ant {
		if err := moveAntennas(r, homeRight, homeLeft, dur); err != nil {
			return err
		}
	}
	if head {
		_, err := r.HeadMove(home, dur)
		return err
	}
	return nil
}

func moveAntennas(r *robot.Robot, right, left float64, dur time.Duration) error {
	var teff time.Duration
	for _, m := range []struct {
		id  byte
		rad float64
	}{{17, right}, {18, left}} {
		d, err := r.MoveRad(m.id, m.rad, dur)
		if err != nil {
			return err
		}
		if d > teff {
			teff = d
		}
	}
	_, _ = r.WaitSettled(17, settleTol, teff+3*time.Second)
	_, _ = r.WaitSettled(18, settleTol, teff+3*time.Second)
	return nil
}

func moveHeadYaw(r *robot.Robot, k *kin.Kin, yaw float64, dur time.Duration) error {
	q, err := k.IKSafe(kin.Identity(), yaw, 65*math.Pi/180, 160*math.Pi/180)
	if err != nil {
		return err
	}
	_, err = r.HeadMove(q, dur)
	return err
}

func moveHeadPitch(r *robot.Robot, k *kin.Kin, pitch float64, dur time.Duration) error {
	q6, err := k.IK(kin.PoseXYZRPY(0, 0, 0, 0, pitch, 0), 0)
	if err != nil {
		return err
	}
	_, err = r.HeadMove([7]float64{0, q6[0], q6[1], q6[2], q6[3], q6[4], q6[5]}, dur)
	return err
}

// diagnose watches every motor for hold and counts velocity sign reversals: a
// settled servo is still, a hunting one flips many times a second.
func diagnose(r *robot.Robot, ids []byte, hold time.Duration) {
	peak := map[byte]int32{}
	vel := map[byte]int32{}
	flips := map[byte]int{}
	signed := map[byte]int32{}
	deadline := time.Now().Add(hold)
	for time.Now().Before(deadline) {
		for _, s := range r.Poll(ids) {
			if a := abs(int32(s.Current)); a > peak[s.ID] {
				peak[s.ID] = a
			}
			if a := abs(s.Velocity); a > vel[s.ID] {
				vel[s.ID] = a
			}
			if s.Velocity != 0 {
				if p := signed[s.ID]; p != 0 && (s.Velocity > 0) != (p > 0) {
					flips[s.ID]++
				}
				signed[s.ID] = s.Velocity
			}
		}
		time.Sleep(20 * time.Millisecond)
	}

	fmt.Printf("%-15s %9s %8s %6s\n", "motor", "peak_load", "peak_vel", "flips")
	for _, id := range ids {
		name, _ := robot.MotorName(id)
		mark := ""
		if flips[id] >= 5 {
			mark = "  <-- hunting"
		}
		fmt.Printf("%-15s %9d %8d %6d%s\n", name, peak[id], vel[id], flips[id], mark)
	}
}

func abs(v int32) int32 {
	if v < 0 {
		return -v
	}
	return v
}

// runProbe dumps registers for the given motor ids (all by default). It opens
// the raw bus rather than robot.Open, so it reads the gains the servo really
// has without Open overwriting them.
func runProbe(port string, args []string) {
	bus, err := dxl.Open(port, robot.Baud)
	if err != nil {
		fmt.Fprintln(os.Stderr, err)
		os.Exit(1)
	}
	defer bus.Close()

	if len(args) == 0 {
		for _, m := range robot.Motors {
			fmt.Printf("\n== %s (%d) ==\n", m.Name, m.ID)
			dump(bus, m.ID)
		}
		return
	}
	for _, a := range args {
		var id int
		fmt.Sscanf(a, "%d", &id)
		name, _ := robot.MotorName(byte(id))
		fmt.Printf("\n== %s (%d) ==\n", name, id)
		dump(bus, byte(id))
	}
}

func dump(bus *dxl.Bus, id byte) {
	if err := bus.Ping(id); err != nil {
		fmt.Println("ping:", err)
		return
	}
	reg := func(name string, r uint16) {
		v, err := bus.ReadU8(id, r)
		fmt.Printf("  %-20s %#04x = %d  err=%v\n", name, r, v, err)
	}
	reg16 := func(name string, r uint16) {
		v, err := bus.ReadU16(id, r)
		fmt.Printf("  %-20s %#04x = %d  err=%v\n", name, r, v, err)
	}
	reg32 := func(name string, r uint16) {
		v, err := bus.ReadI32(id, r)
		fmt.Printf("  %-20s %#04x = %d  err=%v\n", name, r, v, err)
	}
	reg16("model_number", 0)
	reg("operating_mode", 11)
	reg("torque_enable", 64)
	reg("hardware_error", 70)
	reg16("position_p_gain", 84)
	reg16("position_i_gain", 82)
	reg16("position_d_gain", 80)
	reg32("max_position_limit", 48)
	reg32("min_position_limit", 52)
	reg("moving", 122)
	reg32("goal_position", 116)
	reg32("present_position", 132)
	reg32("profile_velocity", 112)
	reg16("present_load", 126)
	v, err := bus.ReadU16(id, 144)
	fmt.Printf("  %-20s %#04x = %.1f V  err=%v\n", "present_voltage", 144, float64(v)/10, err)
}
