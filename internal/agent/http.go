package agent

import (
	"encoding/json"
	"net/http"
	"strconv"
)

// Handler is the agent's own interface, which nginx exposes under /agent/.
// It is deliberately small: the web UI reads notices and flips the armed flag,
// and nothing else is meant to be called by a person.
func (a *Agent) Handler() http.Handler {
	mux := http.NewServeMux()
	mux.HandleFunc("GET /health", func(w http.ResponseWriter, _ *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		_ = json.NewEncoder(w).Encode(map[string]any{
			"armed": a.Armed(), "model": a.llm.Model(),
		})
	})
	mux.Handle("GET /last", a.notices)
	mux.HandleFunc("GET /notice", a.notices.StreamHTTP)
	mux.HandleFunc("GET /memory", func(w http.ResponseWriter, _ *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		_ = json.NewEncoder(w).Encode(map[string]any{
			"slots": a.memory.Slots(), "max": a.memory.Max(),
		})
	})
	mux.HandleFunc("POST /arm", func(w http.ResponseWriter, r *http.Request) {
		var body struct {
			On *bool `json:"on"`
		}
		if err := json.NewDecoder(r.Body).Decode(&body); err != nil || body.On == nil {
			http.Error(w, `{"error":"body needs {on: true|false}"}`, http.StatusBadRequest)
			return
		}
		a.SetArmed(*body.On)
		w.Header().Set("Content-Type", "application/json")
		_ = json.NewEncoder(w).Encode(map[string]any{"armed": a.Armed()})
	})
	mux.HandleFunc("GET /arm", func(w http.ResponseWriter, _ *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		_ = json.NewEncoder(w).Encode(map[string]any{"armed": a.Armed()})
	})
	return cors(mux)
}

// cors lets the page talk to the agent the same way it talks to the daemon, which
// matters when the UI is served from a different port than the container's proxy.
func cors(h http.Handler) http.Handler {
	return http.HandlerFunc(func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Access-Control-Allow-Origin", "*")
		w.Header().Set("Access-Control-Allow-Headers", "Content-Type")
		w.Header().Set("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
		if r.Method == http.MethodOptions {
			w.WriteHeader(http.StatusNoContent)
			return
		}
		h.ServeHTTP(w, r)
	})
}

// Addr is what http.Server wants for the configured port.
func (c Config) Addr() string { return ":" + strconv.Itoa(c.Port) }
