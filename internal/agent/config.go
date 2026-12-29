// Package agent watches the robot, decides when something is worth an LLM's
// attention, and carries out what the model asks for.
package agent

import (
	"os"
	"strconv"
	"time"
)

// Config comes entirely from the environment so the container needs no flags.
type Config struct {
	LLMBase      string
	LLMModel     string
	LLMToken     string
	Daemon       string
	Port         int
	Armed        bool
	MinTurnGap   time.Duration
	IdleAfter    time.Duration
	ExploreAfter time.Duration
	TurnBudget   time.Duration
	MaxToolCalls int
	MemorySlots  int
	DiffEvery    time.Duration
	DiffWarm     time.Duration
	DiffThresh   float64
	LookWidth    int
	LogDir       string
	Debug        bool
}

// ConfigFromEnv reports whether an LLM was configured at all: without one the
// container runs the daemon alone, as it did before the agent existed.
func ConfigFromEnv() (Config, bool) {
	cfg := Config{
		LLMBase:      env("LLM_BASE_URL", ""),
		LLMModel:     env("LLM_MODEL", ""),
		LLMToken:     env("LLM_API_KEY", ""),
		Daemon:       env("AGENT_DAEMON", "http://127.0.0.1:8080"),
		Port:         envInt("AGENT_PORT", 8090),
		Armed:        env("AGENT_ARMED", "1") != "0",
		MinTurnGap:   time.Duration(envInt("AGENT_MIN_TURN_GAP_S", 10)) * time.Second,
		IdleAfter:    time.Duration(envInt("AGENT_IDLE_AFTER_S", 300)) * time.Second,
		ExploreAfter: time.Duration(envInt("AGENT_EXPLORE_AFTER_S", 300)) * time.Second,
		TurnBudget:   time.Duration(envInt("AGENT_TURN_BUDGET_S", 60)) * time.Second,
		MaxToolCalls: envInt("AGENT_MAX_TOOL_CALLS", 24),
		MemorySlots:  envInt("AGENT_MEMORY_SLOTS", 10),
		DiffEvery:    time.Duration(envInt("AGENT_VISION_S", 8)) * time.Second,
		DiffWarm:     time.Duration(envInt("AGENT_VISION_WARM_MS", 250)) * time.Millisecond,
		DiffThresh:   envFloat("AGENT_VISION_THRESH", 6),
		LookWidth:    envInt("AGENT_LOOK_WIDTH", 768),
		LogDir:       env("AGENT_LOG_DIR", "agent-log"),
		Debug:        env("AGENT_LOG", "") == "debug",
	}
	return cfg, cfg.LLMBase != ""
}

func env(key, def string) string {
	if v := os.Getenv(key); v != "" {
		return v
	}
	return def
}

func envInt(key string, def int) int {
	if v, err := strconv.Atoi(os.Getenv(key)); err == nil && v > 0 {
		return v
	}
	return def
}

func envFloat(key string, def float64) float64 {
	if v, err := strconv.ParseFloat(os.Getenv(key), 64); err == nil && v > 0 {
		return v
	}
	return def
}
