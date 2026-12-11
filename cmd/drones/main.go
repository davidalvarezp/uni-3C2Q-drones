// Comando drones: punto de entrada del proyecto.
//
//	drones gen   -out instances           genera las instancias n10..n25
//	drones solve -algo bb|geo|sa -in X    resuelve una instancia y escribe JSON
//	drones bench -dir instances -reps 5   lanza todos los experimentos
//
// Ver README.md para los detalles.
package main

import (
	"encoding/json"
	"flag"
	"fmt"
	"os"
	"time"

	exactbb "github.com/davidalvarezp/uni-3C2Q-drones/exact_bb"
	geoheuristic "github.com/davidalvarezp/uni-3C2Q-drones/geo_heuristic"
	"github.com/davidalvarezp/uni-3C2Q-drones/metaheuristic"
	"github.com/davidalvarezp/uni-3C2Q-drones/model"
)

func main() {
	if len(os.Args) < 2 {
		usage()
	}
	var err error
	switch os.Args[1] {
	case "gen":
		err = cmdGen(os.Args[2:])
	case "solve":
		err = cmdSolve(os.Args[2:])
	case "bench":
		err = cmdBench(os.Args[2:])
	default:
		usage()
	}
	if err != nil {
		fmt.Fprintln(os.Stderr, "error:", err)
		os.Exit(1)
	}
}

func usage() {
	fmt.Fprintln(os.Stderr, `uso:
  drones gen   [-out instances]
  drones solve -algo bb|geo|sa -in instancia.json [-seed 1] [-limit 20s] [-out frontera.json]
  drones bench [-dir instances] [-reps 5] [-limit 20s] [-out results]`)
	os.Exit(2)
}

// cmdGen genera las cuatro instancias del enunciado (N = 10, 15, 20, 25)
// con 3, 4, 4 y 5 zonas no-fly y semilla fija.
func cmdGen(args []string) error {
	fs := flag.NewFlagSet("gen", flag.ExitOnError)
	out := fs.String("out", "instances", "carpeta de salida")
	fs.Parse(args)
	if err := os.MkdirAll(*out, 0o755); err != nil {
		return err
	}
	for _, c := range []struct{ n, polys int }{{10, 3}, {15, 4}, {20, 4}, {25, 5}} {
		in, err := model.Generate(c.n, c.polys, int64(2026+c.n))
		if err != nil {
			return err
		}
		path := fmt.Sprintf("%s/n%d.json", *out, c.n)
		if err := in.Save(path); err != nil {
			return err
		}
		fmt.Println("generada", path)
	}
	return nil
}

// RunOutput es lo que escribe "solve" (y lee "bench").
type RunOutput struct {
	Algo        string           `json:"algo"`
	Instance    string           `json:"instance"`
	N           int              `json:"n"`
	Seed        int64            `json:"seed"`
	CPUms       float64          `json:"cpu_ms"`
	WallMs      float64          `json:"wall_ms"`
	RSSBeforeKB int64            `json:"rss_before_kb"` // pico antes del algoritmo (instancia + grafo)
	PeakKB      int64            `json:"peak_kb"`       // pico al terminar
	Complete    bool             `json:"complete"`
	Nodes       int64            `json:"nodes"`
	Front       []model.Solution `json:"front"`
}

func cmdSolve(args []string) error {
	fs := flag.NewFlagSet("solve", flag.ExitOnError)
	algo := fs.String("algo", "sa", "bb, geo o sa")
	inPath := fs.String("in", "", "instancia .json")
	seed := fs.Int64("seed", 1, "semilla (solo afecta a sa)")
	limit := fs.Duration("limit", 20*time.Second, "límite de tiempo del B&B")
	outPath := fs.String("out", "", "si se indica, guarda aquí la frontera")
	fs.Parse(args)
	if *inPath == "" {
		return fmt.Errorf("falta -in")
	}
	in, err := model.Load(*inPath)
	if err != nil {
		return err
	}
	g, err := model.Build(in)
	if err != nil {
		return err
	}
	out, err := solve(g, *algo, *seed, *limit)
	if err != nil {
		return err
	}
	out.Instance = in.Name
	data, _ := json.Marshal(out)
	if *outPath != "" {
		if err := os.WriteFile(*outPath, data, 0o644); err != nil {
			return err
		}
	}
	_, err = os.Stdout.Write(append(data, '\n'))
	return err
}

// solve ejecuta un algoritmo midiendo solo el algoritmo (no la lectura del
// JSON ni el grafo de visibilidad, que es común a los tres).
func solve(g *model.Graph, algo string, seed int64, limit time.Duration) (*RunOutput, error) {
	out := &RunOutput{Algo: algo, N: g.N, Seed: seed}
	_, out.RSSBeforeKB = cpuAndRSS()
	cpu0, _ := cpuAndRSS()
	t0 := time.Now()
	switch algo {
	case "geo":
		r := geoheuristic.Solve(g)
		out.Front, out.Complete, out.Nodes = r.Front, true, int64(r.Tours)
	case "sa":
		start := geoheuristic.Solve(g).Front // el recocido refina estas rutas
		r := metaheuristic.Solve(g, start, metaheuristic.Options{Seed: seed})
		out.Front, out.Complete, out.Nodes = r.Front, true, r.Evaluations
	case "bb":
		start := geoheuristic.Solve(g).Front // archivo inicial para podar
		r := exactbb.Solve(g, exactbb.Options{TimeLimit: limit, Seed: start})
		out.Front, out.Complete, out.Nodes = r.Front, r.Complete, r.Nodes
	default:
		return nil, fmt.Errorf("algoritmo desconocido %q", algo)
	}
	out.WallMs = float64(time.Since(t0).Microseconds()) / 1000
	cpu1, _ := cpuAndRSS()
	out.CPUms = cpu1 - cpu0
	_, out.PeakKB = cpuAndRSS()
	return out, nil
}
