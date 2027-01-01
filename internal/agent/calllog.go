package agent

import (
	"encoding/csv"
	"encoding/json"
	"os"
	"path/filepath"
	"sync"
	"time"
)

// CallLog appends one CSV row per tool call to a file in the log directory.
type CallLog struct {
	mu   sync.Mutex
	path string
}

// OpenCallLog names the file; a nil log from an empty dir records nothing.
func OpenCallLog(dir string) *CallLog {
	if dir == "" {
		return nil
	}
	return &CallLog{path: filepath.Join(dir, "tool-calls.csv")}
}

// Record notes a call before it runs, so the file shows intent even when the
// tool never returns. The args stay JSON inside their column.
func (c *CallLog) Record(name string, args map[string]any) error {
	if c == nil {
		return nil
	}
	a, err := json.Marshal(args)
	if err != nil {
		return err
	}
	c.mu.Lock()
	defer c.mu.Unlock()
	if err := os.MkdirAll(filepath.Dir(c.path), 0o755); err != nil {
		return err
	}
	_, statErr := os.Stat(c.path)
	f, err := os.OpenFile(c.path, os.O_APPEND|os.O_CREATE|os.O_WRONLY, 0o644)
	if err != nil {
		return err
	}
	defer f.Close()
	rows := [][]string{{time.Now().Format(time.RFC3339Nano), name, string(a)}}
	if os.IsNotExist(statErr) {
		rows = append([][]string{{"time", "tool", "args"}}, rows...)
	}
	w := csv.NewWriter(f)
	if err := w.WriteAll(rows); err != nil {
		return err
	}
	return w.Error()
}
