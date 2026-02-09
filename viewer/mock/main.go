package main

import (
	"encoding/json"
	"fmt"
	"log"
	"math"
	"net/http"
	"sync"
	"time"
)

type NodeTransform struct {
	Pos  [3]float64 `json:"pos"`
	Quat [4]float64 `json:"quat"`
}

type ModelNode struct {
	ID       int           `json:"id"`
	Name     *string       `json:"name"`
	NodeType string        `json:"node_type"`
	Previous *int          `json:"previous"`
	Transform NodeTransform `json:"transform"`
}

type ModelVariable struct {
	ID     int     `json:"id"`
	Name   string  `json:"name"`
	Status string  `json:"status"`
	Value  float64 `json:"value"`
}

type OutputSection struct {
	Type      string          `json:"type"`
	Content   string          `json:"content,omitempty"`
	Nodes     []ModelNode     `json:"nodes,omitempty"`
	Variables []ModelVariable `json:"variables,omitempty"`
}

var (
	mu       sync.Mutex
	tick     int
	sseChans []chan struct{}
)

func ptr(s string) *string { return &s }
func iptr(i int) *int      { return &i }

func buildOutput() []OutputSection {
	mu.Lock()
	t := tick
	mu.Unlock()

	angle := float64(t) * 0.3
	x := math.Cos(angle) * 2
	z := math.Sin(angle) * 2

	return []OutputSection{
		{
			Type:    "text",
			Content: fmt.Sprintf("Dekal compiler v0.1 — mock backend\ntick: %d\nstatus: solved", t),
		},
		{
			Type: "3d",
			Nodes: []ModelNode{
				{ID: 0, Name: ptr("origin"), NodeType: "position", Previous: nil, Transform: NodeTransform{Pos: [3]float64{0, 0, 0}, Quat: [4]float64{0, 0, 0, 1}}},
				{ID: 1, Name: ptr("joint_a"), NodeType: "position", Previous: iptr(0), Transform: NodeTransform{Pos: [3]float64{x, 1, z}, Quat: [4]float64{0, 0, 0, 1}}},
				{ID: 2, Name: ptr("effector"), NodeType: "position", Previous: iptr(1), Transform: NodeTransform{Pos: [3]float64{x + 1, 2, z}, Quat: [4]float64{0, 0, 0, 1}}},
			},
			Variables: []ModelVariable{
				{ID: 0, Name: "theta", Status: "solved", Value: angle},
				{ID: 1, Name: "length", Status: "const", Value: 2.0},
			},
		},
		{
			Type:    "text",
			Content: fmt.Sprintf("  theta = %.4f rad\n  length = 2.0000\n  effector = (%.4f, 2.0000, %.4f)", angle, x+1, z),
		},
	}
}

func cors(w http.ResponseWriter) {
	w.Header().Set("Access-Control-Allow-Origin", "*")
	w.Header().Set("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
	w.Header().Set("Access-Control-Allow-Headers", "Content-Type")
}

func main() {
	// Tick every 2 seconds and notify SSE clients
	go func() {
		for {
			time.Sleep(2 * time.Second)
			mu.Lock()
			tick++
			chans := append([]chan struct{}{}, sseChans...)
			mu.Unlock()
			for _, ch := range chans {
				select {
				case ch <- struct{}{}:
				default:
				}
			}
		}
	}()

	http.HandleFunc("/output", func(w http.ResponseWriter, r *http.Request) {
		cors(w)
		if r.Method == "OPTIONS" {
			return
		}
		w.Header().Set("Content-Type", "application/json")
		json.NewEncoder(w).Encode(buildOutput())
	})

	http.HandleFunc("/updates", func(w http.ResponseWriter, r *http.Request) {
		cors(w)
		w.Header().Set("Content-Type", "text/event-stream")
		w.Header().Set("Cache-Control", "no-cache")
		w.Header().Set("Connection", "keep-alive")

		flusher, ok := w.(http.Flusher)
		if !ok {
			http.Error(w, "streaming not supported", http.StatusInternalServerError)
			return
		}

		ch := make(chan struct{}, 1)
		mu.Lock()
		sseChans = append(sseChans, ch)
		mu.Unlock()

		defer func() {
			mu.Lock()
			for i, c := range sseChans {
				if c == ch {
					sseChans = append(sseChans[:i], sseChans[i+1:]...)
					break
				}
			}
			mu.Unlock()
		}()

		// Send initial ping
		fmt.Fprintf(w, "data: ping:{\"remaining\":0}\n\n")
		flusher.Flush()

		for {
			select {
			case <-ch:
				fmt.Fprintf(w, "data: update\n\n")
				flusher.Flush()
			case <-r.Context().Done():
				return
			}
		}
	})

	log.Println("Mock backend on :2014")
	log.Fatal(http.ListenAndServe(":2014", nil))
}
