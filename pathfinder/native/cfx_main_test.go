package main

import (
	"bufio"
	"encoding/json"
	"fmt"
	"net/http"
	"net/http/httptest"
	"strings"
	"testing"
	"time"
)

func TestNextSteps(t *testing.T) {
	for _, tc := range []struct {
		speed float64
		want  [4]int
	}{
		{0.25, [4]int{0, 0, 0, 1}},
		{0.50, [4]int{0, 1, 0, 1}},
		{0.75, [4]int{0, 1, 1, 1}},
		{1.25, [4]int{1, 1, 1, 2}},
		{2.75, [4]int{2, 3, 3, 3}},
		{32, [4]int{32, 32, 32, 32}},
	} {
		sv := server{speed: tc.speed}
		for i, want := range tc.want {
			if got := sv.nextSteps(); got != want {
				t.Errorf("%gx tick %d: got %d steps, want %d", tc.speed, i+1, got, want)
			}
		}
	}

	sv := server{speed: 0.25, speedAccum: 0.75, paused: true, uncapped: true}
	if sv.nextSteps() != 0 || sv.speedAccum != 0.75 {
		t.Fatal("pause must take priority and preserve fractional steps")
	}
	sv.paused = false
	if sv.nextSteps() != 8 || sv.speedAccum != 0.75 {
		t.Fatal("uncapped mode consumed the fractional remainder")
	}
	sv.uncapped = false
	if sv.nextSteps() != 1 || sv.speedAccum != 0 {
		t.Fatal("resuming normal speed lost fractional steps")
	}
}

func testFrame(tick, version int, bitmap string) streamFrame {
	body := fmt.Sprintf(`{"t":%d,"mapVer":%d}`, tick, version)
	return streamFrame{body: []byte(body), mapVer: version, bitmap: bitmap}
}

func TestHubSlowClientKeepsLatestMap(t *testing.T) {
	h := newHub()
	slow, fast := h.add(), h.add()
	for _, frame := range []streamFrame{
		testFrame(1, 1, "AA=="), testFrame(2, 2, "AQ=="), testFrame(3, 2, "AQ=="),
	} {
		h.broadcast(frame)
		if got := <-fast; string(got.body) != string(frame.body) || got.bitmap != frame.bitmap {
			t.Fatalf("fast client got %+v, want %+v", got, frame)
		}
	}
	got := <-slow
	if got.mapVer != 2 || got.bitmap != "AQ==" || string(got.body) != `{"t":3,"mapVer":2}` || len(slow) != 0 {
		t.Fatalf("slow client retained stale state or bitmap: %+v", got)
	}
}

func TestIdleHub(t *testing.T) {
	h := newHub()
	if h.needsFrame(true) {
		t.Fatal("snapshot without subscribers")
	}
	c := h.add()
	if !h.needsFrame(false) || h.needsFrame(false) || !h.needsFrame(true) {
		t.Fatal("paused simulation should publish only on join or edits")
	}
	h.del(c)
}

func TestStreamMapPerConnection(t *testing.T) {
	sv := server{hub: newHub()}
	mux := http.NewServeMux()
	sv.routes(mux)
	ts := httptest.NewServer(mux)
	t.Cleanup(ts.Close)
	client := ts.Client()
	client.Timeout = 10 * time.Second

	waitClients := func(want int) {
		t.Helper()
		deadline := time.Now().Add(3 * time.Second)
		for {
			sv.hub.mu.Lock()
			n := len(sv.hub.clients)
			sv.hub.mu.Unlock()
			if n == want {
				return
			}
			if time.Now().After(deadline) {
				t.Fatalf("got %d stream clients, want %d", n, want)
			}
			time.Sleep(time.Millisecond)
		}
	}
	// The handler flushes HTTP headers with the first frame. Register the
	// listener before broadcasting so this test needs no simulation ticker.
	open := func(n int, first streamFrame) *http.Response {
		t.Helper()
		type result struct {
			resp *http.Response
			err  error
		}
		done := make(chan result, 1)
		go func() {
			resp, err := client.Get(ts.URL + "/stream")
			done <- result{resp, err}
		}()
		waitClients(n)
		sv.hub.broadcast(first)
		r := <-done
		if r.err != nil {
			t.Fatal(r.err)
		}
		t.Cleanup(func() { r.resp.Body.Close() })
		if r.resp.StatusCode != http.StatusOK || r.resp.Header.Get("Content-Type") != "text/event-stream" {
			t.Fatalf("unexpected stream response: %s %v", r.resp.Status, r.resp.Header)
		}
		return r.resp
	}
	check := func(r *bufio.Reader, tick, version int, bitmap string) {
		t.Helper()
		line, err := r.ReadString('\n')
		if err != nil || !strings.HasPrefix(line, "data: ") {
			t.Fatalf("bad SSE data line %q: %v", line, err)
		}
		if blank, err := r.ReadString('\n'); err != nil || blank != "\n" {
			t.Fatalf("bad SSE terminator %q: %v", blank, err)
		}
		var msg map[string]any
		if err := json.Unmarshal([]byte(strings.TrimPrefix(line, "data: ")), &msg); err != nil {
			t.Fatal(err)
		}
		m, sent := msg["map"]
		if msg["t"] != float64(tick) || msg["mapVer"] != float64(version) ||
			sent != (bitmap != "") || sent && m != bitmap {
			t.Fatalf("got %s, want tick %d version %d bitmap %q", line, tick, version, bitmap)
		}
	}

	a := open(1, testFrame(1, 1, "AA=="))
	ra := bufio.NewReader(a.Body)
	check(ra, 1, 1, "AA==")
	b := open(2, testFrame(2, 1, "AA=="))
	rb := bufio.NewReader(b.Body)
	check(ra, 2, 1, "")
	check(rb, 2, 1, "AA==")
	sv.hub.broadcast(testFrame(3, 2, "AQ=="))
	check(ra, 3, 2, "AQ==")
	check(rb, 3, 2, "AQ==")
	a.Body.Close()
	waitClients(1)
	sv.hub.broadcast(testFrame(4, 2, "AQ=="))
	check(rb, 4, 2, "")
	b.Body.Close()
	waitClients(0)
}
