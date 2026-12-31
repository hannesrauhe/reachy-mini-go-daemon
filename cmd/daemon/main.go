package main

import (
	"flag"
	"log"
	"net/http"
	"strings"

	"github.com/hannesrauhe/goreachable/internal/api"
	"github.com/hannesrauhe/goreachable/internal/cam"
	"github.com/hannesrauhe/goreachable/motors/robot"
)

func main() {
	port := flag.String("port", "8080", "HTTP listen port")
	serial := flag.String("serial", "/dev/ttyACM0", "motor bus serial port")
	noRobot := flag.Bool("no-robot", false, "serve without opening the serial port")
	camera := flag.String("camera", "", "camera device to serve at /camera/*, empty to disable it")

	def := api.DefaultConfig()
	velocityMin := flag.Uint64("velocity-min", uint64(def.VelocityMin), "slowest profile velocity, motor units")
	velocityMax := flag.Uint64("velocity-max", uint64(def.VelocityMax), "fastest profile velocity, motor units")
	poseDuration := flag.Duration("duration", def.DefaultDuration, "move duration when a request omits one")
	tolerance := flag.Float64("settle-tolerance", def.SettleTolerance, "multiplier on a move's expected travel time")
	settleAllowance := flag.Duration("settle-allowance", def.SettleAllowance, "time allowed for a motor to come to rest after arriving")
	synthCmd := flag.String("tts-cmd", "piper", "synthesiser command: text on stdin, audio on stdout. Empty disables /say")
	ttsModel := flag.String("tts-model", "", "voice model handed to the synthesiser as --model")
	ttsRaw := flag.Bool("tts-raw", false, "the synthesiser writes raw s16le mono PCM, which gets a WAV header")
	ttsRate := flag.Int("tts-rate", 22050, "sample rate of raw synthesiser output")
	playCmd := flag.String("play-cmd", "aplay -q", "player command: audio on stdin. Empty disables playback")
	soundOn := flag.Bool("sound-enabled", true, "start with the robot able to make sound")
	flag.Parse()

	cfg := api.Config{
		VelocityMin:     uint32(*velocityMin),
		VelocityMax:     uint32(*velocityMax),
		DefaultDuration: *poseDuration,
		SettleTolerance: *tolerance,
		SettleAllowance: *settleAllowance,
		Camera:          cam.Config{Device: *camera},
		TTS: api.TTSConfig{
			SynthCmd:  strings.Fields(*synthCmd),
			Model:     *ttsModel,
			SynthRaw:  *ttsRaw,
			Rate:      *ttsRate,
			PlayerCmd: strings.Fields(*playCmd),
			SoundOn:   *soundOn,
		},
	}

	var r *robot.Robot
	if !*noRobot {
		var err error
		r, err = robot.Open(*serial)
		if err != nil {
			log.Fatalf("open %s: %v (is the official daemon still running?)", *serial, err)
		}
		defer r.Close()
		log.Printf("motor bus open on %s", *serial)
	}

	var act api.Actuator
	if r != nil {
		act = r
	}
	addr := ":" + *port
	log.Printf("listening on %s", addr)
	if *camera == "" {
		log.Printf("camera off; enable with -camera /dev/video4")
	}
	log.Fatal(http.ListenAndServe(addr, api.New(act, cfg).Handler()))
}
