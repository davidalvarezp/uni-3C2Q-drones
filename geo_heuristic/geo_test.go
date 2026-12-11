package geoheuristic

import (
	"math"
	"sort"
	"testing"

	"github.com/davidalvarezp/uni-3C2Q-drones/geom"
	"github.com/davidalvarezp/uni-3C2Q-drones/model"
)

func graph(t *testing.T, name string, noFly bool) *model.Graph {
	t.Helper()
	in, err := model.Load("../instances/" + name + ".json")
	if err != nil {
		t.Fatal(err)
	}
	if !noFly {
		in.NoFly = nil
	}
	g, err := model.Build(in)
	if err != nil {
		t.Fatal(err)
	}
	return g
}

// El orden angular tiene que coincidir con ordenar por atan2.
func TestAngularOrder(t *testing.T) {
	g := graph(t, "n25", true)
	got := AngularOrder(g)
	want := make([]int, g.N)
	for i := range want {
		want[i] = i + 1
	}
	ang := func(v int) float64 {
		a := math.Atan2(g.Pos[v].Y-g.Pos[0].Y, g.Pos[v].X-g.Pos[0].X)
		if a < 0 {
			a += 2 * math.Pi
		}
		return a
	}
	sort.Slice(want, func(i, j int) bool { return ang(want[i]) < ang(want[j]) })
	for i := range got {
		if got[i] != want[i] {
			t.Fatalf("orden angular distinto en %d: %v vs %v", i, got, want)
		}
	}
}

// Sin zonas no-fly las aristas son rectas, así que tras Uncross no puede
// quedar ningún cruce entre tramos de la ruta.
func TestUncrossRemovesAllCrossings(t *testing.T) {
	g := graph(t, "n25", false)
	order := AngularOrder(g)
	order[3], order[15] = order[15], order[3] // meto cruces a propósito
	order[7], order[20] = order[20], order[7]
	if Uncross(g, order) == 0 {
		t.Fatal("debería haber quitado algún cruce")
	}
	tour := append(append([]int{0}, order...), 0)
	for i := 0; i+1 < len(tour); i++ {
		for j := i + 2; j+1 < len(tour); j++ {
			if geom.SegmentsProperlyIntersect(g.Pos[tour[i]], g.Pos[tour[i+1]], g.Pos[tour[j]], g.Pos[tour[j+1]]) {
				t.Fatalf("siguen cruzándose los tramos %d y %d", i, j)
			}
		}
	}
}

func TestSolveGivesValidNonDominatedRoutes(t *testing.T) {
	for _, name := range []string{"n10", "n15", "n20", "n25"} {
		g := graph(t, name, true)
		res := Solve(g)
		if len(res.Front) == 0 {
			t.Fatalf("%s: frontera vacía", name)
		}
		for _, a := range res.Front {
			if _, ok := g.Evaluate(a.Seq); !ok {
				t.Fatalf("%s: ruta no válida", name)
			}
			for _, b := range res.Front {
				if model.Dominates(a.Obj, b.Obj) {
					t.Fatalf("%s: hay soluciones dominadas en la frontera", name)
				}
			}
		}
	}
}
