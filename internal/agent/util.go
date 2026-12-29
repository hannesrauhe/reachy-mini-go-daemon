package agent

import (
	"encoding/json"
	"fmt"
)

// compact renders a daemon reply for the model. A 423 body carries every motor on
// the bus, which is useful information and also the one reply big enough to be
// worth trimming; a cut body is no longer valid JSON, so it goes inside an object.
func compact(r Reply) string {
	if len(r.Raw) == 0 {
		return fmt.Sprintf(`{"error":"daemon returned %d"}`, r.Status)
	}
	if len(r.Raw) > 1200 {
		return mustJSON(map[string]any{
			"status": r.Status, "body": clip(string(r.Raw), 1200), "truncated": true,
		})
	}
	return string(r.Raw)
}

func mustJSON(v any) string {
	buf, err := json.Marshal(v)
	if err != nil {
		return `{"error":"encode failed"}`
	}
	return string(buf)
}

func decode(raw []byte, v any) error { return json.Unmarshal(raw, v) }
