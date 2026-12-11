package main

import (
	"bytes"
	"encoding/csv"
	"encoding/json"
	"flag"
	"fmt"
	"os"
	"os/exec"
	"path/filepath"
	"sort"
	"strconv"
	"time"

	"github.com/davidalvarezp/uni-3C2Q-drones/geom"
	"github.com/davidalvarezp/uni-3C2Q-drones/model"
)

var algos = []string{"geo", "sa", "bb"}

// run es una ejecución de un algoritmo sobre una instancia.
type run struct {
	inst, algo string
	rep        int
	out        RunOutput
	peakKB     int64
}

// cmdBench lanza todos los experimentos. Cada ejecución va en un proceso
// hijo nuevo para que la memoria pico sea solo la de esa ejecución y no se
// mezcle con las anteriores (en Go la memoria liberada no siempre vuelve al
// sistema, así que medir todo en el mismo proceso daría picos acumulados).
func cmdBench(args []string) error {
	fs := flag.NewFlagSet("bench", flag.ExitOnError)
	dir := fs.String("dir", "instances", "carpeta con las instancias .json")
	reps := fs.Int("reps", 5, "réplicas por algoritmo e instancia")
	limit := fs.Duration("limit", 20*time.Second, "límite de tiempo del B&B")
	outDir := fs.String("out", "results", "carpeta de resultados")
	fs.Parse(args)

	files, _ := filepath.Glob(filepath.Join(*dir, "*.json"))
	if len(files) == 0 {
		return fmt.Errorf("no hay instancias en %s (ejecuta: drones gen)", *dir)
	}
	var insts []*model.Instance
	for _, f := range files {
		in, err := model.Load(f)
		if err != nil {
			return err
		}
		insts = append(insts, in)
	}
	sort.Slice(insts, func(i, j int) bool { return len(insts[i].Destinations) < len(insts[j].Destinations) })
	sort.Slice(files, func(i, j int) bool { return nOf(files[i]) < nOf(files[j]) })
	os.MkdirAll(filepath.Join(*outDir, "fronts"), 0o755)
	self, err := os.Executable()
	if err != nil {
		return err
	}

	runsCSV := [][]string{{"instance", "n", "algo", "rep", "cpu_ms", "wall_ms", "peak_rss_kb", "rss_before_kb", "front_size", "complete", "nodes"}}
	var runs []run
	for i, f := range files {
		for _, algo := range algos {
			for rep := 1; rep <= *reps; rep++ {
				cmd := exec.Command(self, "solve", "-algo", algo, "-in", f,
					"-seed", strconv.Itoa(rep), "-limit", limit.String())
				var stdout bytes.Buffer
				cmd.Stdout = &stdout
				cmd.Stderr = os.Stderr
				if err := cmd.Run(); err != nil {
					return fmt.Errorf("%s %s rep %d: %w", f, algo, rep, err)
				}
				var o RunOutput
				if err := json.Unmarshal(stdout.Bytes(), &o); err != nil {
					return err
				}
				peak := o.PeakKB
				runs = append(runs, run{insts[i].Name, algo, rep, o, peak})
				runsCSV = append(runsCSV, []string{o.Instance, strconv.Itoa(o.N), algo, strconv.Itoa(rep),
					ff(o.CPUms), ff(o.WallMs), strconv.FormatInt(peak, 10), strconv.FormatInt(o.RSSBeforeKB, 10),
					strconv.Itoa(len(o.Front)), strconv.FormatBool(o.Complete), strconv.FormatInt(o.Nodes, 10)})
				data, _ := json.Marshal(o.Front)
				os.WriteFile(filepath.Join(*outDir, "fronts", fmt.Sprintf("%s_%s_%d.json", o.Instance, algo, rep)), data, 0o644)
				fmt.Printf("%-4s %-3s rep %d  cpu %10.1f ms  pico %7d KB  frontera %3d  completo=%v\n",
					o.Instance, algo, rep, o.CPUms, peak, len(o.Front), o.Complete)
			}
		}
	}
	if err := writeCSV(filepath.Join(*outDir, "runs.csv"), runsCSV); err != nil {
		return err
	}

	// Métricas de calidad. Para cada instancia normalizo con el ideal y el
	// nadir de TODAS las fronteras (las de los tres algoritmos y réplicas)
	// y uso como referencia del hipervolumen el punto (1.1, 1.1, 1.1).
	metCSV := [][]string{{"instance", "n", "algo", "rep", "hv", "diversity", "front_size"}}
	ref := model.Objectives{1.1, 1.1, 1.1}
	for _, in := range insts {
		var all []model.Objectives
		for _, r := range runs {
			if r.inst == in.Name {
				for _, s := range r.out.Front {
					all = append(all, s.Obj)
				}
			}
		}
		norm := model.NewNormalizer(all)
		for _, r := range runs {
			if r.inst != in.Name {
				continue
			}
			var pts []model.Objectives
			for _, s := range r.out.Front {
				pts = append(pts, norm.Apply(s.Obj))
			}
			metCSV = append(metCSV, []string{in.Name, strconv.Itoa(len(in.Destinations)), r.algo, strconv.Itoa(r.rep),
				ff(model.Hypervolume3D(pts, ref)), ff(model.Diversity(pts)), strconv.Itoa(len(pts))})
		}
		// Para la figura del mapa: las rutas extremas (más corta y más segura)
		// de entre todas las encontradas, con su polilínea real.
		if err := writeRoutes(filepath.Join(*outDir, "rutas_"+in.Name+".json"), in, runs2sols(runs, in.Name)); err != nil {
			return err
		}
	}
	if err := writeCSV(filepath.Join(*outDir, "metricas.csv"), metCSV); err != nil {
		return err
	}
	fmt.Println("resultados en", *outDir)
	return nil
}

// runs2sols junta las soluciones de todas las ejecuciones de una instancia.
func runs2sols(runs []run, name string) []model.Solution {
	var out []model.Solution
	for _, r := range runs {
		if r.inst == name {
			out = append(out, r.out.Front...)
		}
	}
	return out
}

func nOf(path string) int {
	var n int
	fmt.Sscanf(filepath.Base(path), "n%d.json", &n)
	return n
}

func ff(x float64) string { return strconv.FormatFloat(x, 'f', 4, 64) }

func writeCSV(path string, rows [][]string) error {
	f, err := os.Create(path)
	if err != nil {
		return err
	}
	defer f.Close()
	w := csv.NewWriter(f)
	w.WriteAll(rows)
	return w.Error()
}

// writeRoutes guarda la instancia y las polilíneas de la ruta más corta y la
// más segura para dibujar el mapa con Python.
func writeRoutes(path string, in *model.Instance, sols []model.Solution) error {
	g, err := model.Build(in)
	if err != nil {
		return err
	}
	pick := func(k int) *model.Solution {
		var best *model.Solution
		for i := range sols {
			if best == nil || sols[i].Obj[k] < best.Obj[k] {
				best = &sols[i]
			}
		}
		return best
	}
	type route struct {
		Label string           `json:"label"`
		Obj   model.Objectives `json:"obj"`
		Seq   []int            `json:"seq"`
		Line  []geom.Point     `json:"line"`
	}
	var routes []route
	for k, lab := range []string{"más corta", "menos riesgo"} {
		s := pick(k)
		if s == nil {
			continue
		}
		var line []geom.Point
		for i := 0; i+1 < len(s.Seq); i++ {
			p := g.Path[s.Seq[i]][s.Seq[i+1]]
			if i > 0 {
				p = p[1:]
			}
			line = append(line, p...)
		}
		routes = append(routes, route{lab, s.Obj, s.Seq, line})
	}
	data, _ := json.MarshalIndent(map[string]any{"instance": in, "routes": routes, "n": g.N}, "", " ")
	return os.WriteFile(path, data, 0o644)
}
