package exactbb

import (
	"math"
	"sort"
	"testing"

	geoheuristic "github.com/davidalvarezp/uni-3C2Q-drones/geo_heuristic"
	"github.com/davidalvarezp/uni-3C2Q-drones/model"
)

// bruteForce enumera TODAS las rutas (todos los órdenes y todas las formas de
// recargar) sin ninguna poda y se queda con las no dominadas. Solo sirve para
// N muy pequeño, pero es la referencia para comprobar que el B&B es exacto.
func bruteForce(g *model.Graph) ([]model.Objectives, int64) {
	var arch model.Archive
	var nodes int64
	var rec func(cur int, bat float64, mask uint64, cost model.Objectives, depth int)
	rec = func(cur int, bat float64, mask uint64, cost model.Objectives, depth int) {
		nodes++
		if depth == g.N {
			for _, l := range g.LegOptions(cur, bat, 0) {
				arch.Add(model.Solution{Obj: add(cost, l)})
			}
			return
		}
		for v := 1; v <= g.N; v++ {
			if mask&(1<<uint(v-1)) == 0 {
				for _, l := range g.LegOptions(cur, bat, v) {
					rec(v, l.BatteryAfter, mask|1<<uint(v-1), add(cost, l), depth+1)
				}
			}
		}
	}
	rec(0, g.Inst.Battery, 0, model.Objectives{}, 0)
	var out []model.Objectives
	for _, s := range arch.Sols {
		out = append(out, s.Obj)
	}
	return out, nodes
}

func sortObjs(o []model.Objectives) {
	sort.Slice(o, func(i, j int) bool {
		for k := 0; k < 3; k++ {
			if math.Abs(o[i][k]-o[j][k]) > 1e-9 {
				return o[i][k] < o[j][k]
			}
		}
		return false
	})
}

func TestBBMatchesBruteForce(t *testing.T) {
	tested := 0
	for _, seed := range []int64{1, 2, 3, 4} {
		in, err := model.Generate(6, 3, seed)
		if err != nil {
			t.Fatal(err)
		}
		in.Battery = 80 // menos batería para que haya varias recargas en juego
		g, err := model.Build(in)
		if err != nil || g.CheckFeasible() != nil {
			continue
		}
		want, bfNodes := bruteForce(g)
		res := Solve(g, Options{Seed: geoheuristic.Solve(g).Front})
		if !res.Complete {
			t.Fatal("sin límite de tiempo debería terminar")
		}
		var got []model.Objectives
		for _, s := range res.Front {
			got = append(got, s.Obj)
			// Cada ruta devuelta tiene que ser válida y valer lo que dice.
			obj, ok := g.Evaluate(s.Seq)
			if !ok {
				t.Fatalf("seed %d: ruta no válida %v", seed, s.Seq)
			}
			for k := 0; k < 3; k++ {
				if math.Abs(obj[k]-s.Obj[k]) > 1e-6 {
					t.Fatalf("seed %d: objetivos no cuadran %v vs %v", seed, obj, s.Obj)
				}
			}
		}
		sortObjs(want)
		sortObjs(got)
		if len(got) != len(want) {
			t.Fatalf("seed %d: B&B da %d puntos y fuerza bruta %d", seed, len(got), len(want))
		}
		for i := range got {
			for k := 0; k < 3; k++ {
				if math.Abs(got[i][k]-want[i][k]) > 1e-6 {
					t.Fatalf("seed %d: frontera distinta en %d: %v vs %v", seed, i, got[i], want[i])
				}
			}
		}
		tested++
		t.Logf("seed %d: frontera exacta de %d puntos; B&B %d nodos, fuerza bruta %d nodos", seed, len(got), res.Nodes, bfNodes)
	}
	if tested < 2 {
		t.Fatalf("solo se han podido probar %d instancias", tested)
	}
}

// La cota no puede pasarse nunca del coste real (si no, podaría de más).
func TestBoundIsAdmissible(t *testing.T) {
	in, _ := model.Load("../instances/n10.json")
	g, _ := model.Build(in)
	s := &solver{g: g}
	lb := s.bound(0, g.Inst.Battery, 0)
	res := Solve(g, Options{})
	for _, sol := range res.Front {
		for k := 0; k < 3; k++ {
			if lb[k] > sol.Obj[k]+1e-9 {
				t.Fatalf("cota %v mayor que una solución real %v", lb, sol.Obj)
			}
		}
	}
}
