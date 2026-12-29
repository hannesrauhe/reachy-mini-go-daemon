// Command agent gives an LLM a body: it watches the robot, wakes the model when
// something is worth noticing, and carries out what the model asks for. It runs
// beside the daemon and talks to it over HTTP, so the daemon stays a thin driver.
package main

import (
	"context"
	"errors"
	"log"
	"net/http"
	"os"
	"os/signal"
	"syscall"

	"github.com/hannesrauhe/reachy-mini-go-daemon/internal/agent"
)

func main() {
	cfg, ok := agent.ConfigFromEnv()
	if !ok {
		log.SetPrefix("reachy-go-agent: ")
		log.Fatal("LLM_BASE_URL is not set, so there is nothing to talk to. " +
			"Unset AGENT in the entrypoint or point LLM_BASE_URL at an OpenAI-compatible endpoint.")
	}

	ctx, stop := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer stop()

	logger := log.New(os.Stderr, "agent: ", log.Ltime|log.Lmsgprefix)
	a := agent.New(cfg, logger)

	srv := &http.Server{Addr: cfg.Addr(), Handler: a.Handler()}
	go func() {
		logger.Printf("listening on %s, daemon %s, llm %s", cfg.Addr(), cfg.Daemon, cfg.LLMBase)
		if err := srv.ListenAndServe(); err != nil && !errors.Is(err, http.ErrServerClosed) {
			logger.Printf("http: %v", err)
			stop()
		}
	}()

	a.Run(ctx)

	srv.Close()
	logger.Printf("stopped")
}
