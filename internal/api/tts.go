package api

import (
	"bytes"
	"encoding/binary"
	"encoding/json"
	"errors"
	"io"
	"net/http"
	"os/exec"
	"strings"
	"sync"
)

// TTSConfig configures the /say and /sound endpoints. Both go through external
// commands so the daemon itself stays free of audio libraries: the synth writes
// audio to stdout, the player reads it from stdin.
type TTSConfig struct {
	SynthCmd  []string // text on stdin, audio on stdout; empty disables /say
	Model     string   // voice model, passed to the synth as --model
	SynthRaw  bool     // the synth writes raw s16le mono PCM, which gets a WAV header
	Rate      int      // sample rate of raw synth output
	PlayerCmd []string // audio on stdin; empty disables playback
	SoundOn   bool     // whether the robot makes sound by default
}

// Speaker produces sound on this machine, one sound at a time.
type Speaker struct {
	cfg TTSConfig
	// playMu is held for the whole duration of a sound: the audio device takes
	// one stream at a time and overlapping sounds read as garbled output.
	playMu  sync.Mutex
	mu      sync.Mutex
	soundOn bool
}

func newSpeaker(cfg TTSConfig) *Speaker {
	return &Speaker{cfg: cfg, soundOn: cfg.SoundOn}
}

func (s *Speaker) SoundEnabled() bool {
	s.mu.Lock()
	defer s.mu.Unlock()
	return s.soundOn
}
func (s *Speaker) setSound(on bool) { s.mu.Lock(); s.soundOn = on; s.mu.Unlock() }

// Speak synthesises text and plays the result through the player.
func (s *Speaker) Speak(text string) error {
	if len(s.cfg.SynthCmd) == 0 {
		return errors.New("no synthesiser configured")
	}
	synth := exec.Command(s.cfg.SynthCmd[0], s.cfg.SynthCmd[1:]...)
	if s.cfg.Model != "" {
		synth.Args = append(synth.Args, "--model", s.cfg.Model)
	}
	synth.Stdin = strings.NewReader(text)
	audio, err := synth.StdoutPipe()
	if err != nil {
		return err
	}
	var src io.Reader = audio
	if s.cfg.SynthRaw {
		rate := s.cfg.Rate
		if rate <= 0 {
			rate = 22050
		}
		src = io.MultiReader(bytes.NewReader(wavHeader(rate)), audio)
	}
	return s.play(src, synth)
}

// wavHeader is a streaming WAV header: both sizes are set to nearly the largest
// value a uint32 holds, which players treat as "length unknown, read to EOF".
func wavHeader(rate int) []byte {
	h := make([]byte, 44)
	copy(h, "RIFF")
	binary.LittleEndian.PutUint32(h[4:], 0x7FF00000)
	copy(h[8:], "WAVEfmt ")
	binary.LittleEndian.PutUint32(h[16:], 16) // fmt chunk size
	binary.LittleEndian.PutUint16(h[20:], 1)  // PCM
	binary.LittleEndian.PutUint16(h[22:], 1)  // mono
	binary.LittleEndian.PutUint32(h[24:], uint32(rate))
	binary.LittleEndian.PutUint32(h[28:], uint32(rate*2)) // byte rate: s16le mono
	binary.LittleEndian.PutUint16(h[32:], 2)              // block align
	binary.LittleEndian.PutUint16(h[34:], 16)             // bits
	copy(h[36:], "data")
	binary.LittleEndian.PutUint32(h[40:], 0x7FF00000)
	return h
}

// Play sends an uploaded audio file straight to the player.
func (s *Speaker) Play(r io.Reader) error {
	if len(s.cfg.PlayerCmd) == 0 {
		return errors.New("no player configured")
	}
	return s.play(r, nil)
}

// play pipes src into the player, optionally fed by a synth that has to be
// started and reaped around it.
func (s *Speaker) play(src io.Reader, synth *exec.Cmd) error {
	if len(s.cfg.PlayerCmd) == 0 {
		return errors.New("no player configured")
	}
	s.playMu.Lock()
	defer s.playMu.Unlock()
	player := exec.Command(s.cfg.PlayerCmd[0], s.cfg.PlayerCmd[1:]...)
	player.Stdin = src
	player.Stderr = io.Discard
	if synth != nil {
		synth.Stderr = io.Discard
		if err := synth.Start(); err != nil {
			return err
		}
	}
	err := player.Run()
	if synth != nil {
		if err != nil {
			synth.Process.Kill() // the player is gone, the synth has nothing left to do
		}
		io.Copy(io.Discard, src) // unblock a synth still writing into a dead pipe
		synth.Wait()
	}
	return err
}

// maxSoundBytes caps an uploaded sound file.
const maxSoundBytes = 20 << 20

func (s *Server) handleSay(w http.ResponseWriter, r *http.Request) {
	var body struct {
		Text string `json:"text"`
	}
	if err := json.NewDecoder(http.MaxBytesReader(w, r.Body, 1<<16)).Decode(&body); err != nil {
		http.Error(w, "expected {\"text\":...}: "+err.Error(), http.StatusBadRequest)
		return
	}
	if body.Text == "" {
		http.Error(w, "text is empty", http.StatusBadRequest)
		return
	}
	if !s.speaker.SoundEnabled() {
		w.WriteHeader(http.StatusNoContent)
		return
	}
	if err := s.speaker.Speak(body.Text); err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	w.WriteHeader(http.StatusNoContent)
}

func (s *Server) handleSound(w http.ResponseWriter, r *http.Request) {
	if !s.speaker.SoundEnabled() {
		io.Copy(io.Discard, io.LimitReader(r.Body, maxSoundBytes))
		w.WriteHeader(http.StatusNoContent)
		return
	}
	r.Body = http.MaxBytesReader(w, r.Body, maxSoundBytes)
	if err := s.speaker.Play(r.Body); err != nil {
		http.Error(w, err.Error(), http.StatusInternalServerError)
		return
	}
	w.WriteHeader(http.StatusNoContent)
}

// handleToggle serves GET and POST of /sound/enabled.
func (s *Server) handleToggle(get func() bool, set func(bool)) http.HandlerFunc {
	return func(w http.ResponseWriter, r *http.Request) {
		if r.Method == http.MethodGet {
			writeJSON(w, map[string]bool{"on": get()})
			return
		}
		var body struct {
			On bool `json:"on"`
		}
		if err := json.NewDecoder(r.Body).Decode(&body); err != nil {
			http.Error(w, "expected {\"on\":...}: "+err.Error(), http.StatusBadRequest)
			return
		}
		set(body.On)
		writeJSON(w, map[string]bool{"on": body.On})
	}
}
