package metaheuristic

import (
	"math"
	"testing"

	geoheuristic "github.com/davidalvarezp/uni-3C2Q-drones/geo_heuristic"
	"github.com/davidalvarezp/uni-3C2Q-drones/model"
)

func graph(t *testing.T, name string) *model.Graph {
	t.Helper()
	in, err := model.Load("../instances/" + name + ".json")
	if err != nil {
		t.Fatal(err)
	}
	g, err := model.Build(in)
	if err != nil {
		t.Fatal(err)
	}
	return g
}

func TestWeights(t *testing.T) {
	ws := Weights(4)
	if len(ws) != 15 {
		t.Fatalf("con 4 divisiones salen 15 vectores, no %d", len(ws))
	}
	for _, w := range ws {
		if math.Abs(w[0]+w[1]+w[2]-1) > 1e-12 {
			t.Fatal("los pesos tienen que sumar 1")
		}
	}
}

func TestSAValidAndReproducible(t *testing.T) {
	g := graph(t, "n15")
	start := geoheuristic.Solve(g).Front
	a := Solve(g, start, Options{Seed: 7, ItersPerWeight: 3000})
	b := Solve(g, start, Options{Seed: 7, ItersPerWeight: 3000})
	if len(a.Front) != len(b.Front) {
		t.Fatal("con la misma semilla tiene que salir lo mismo")
	}
	for i := range a.Front {
		if a.Front[i].Obj != b.Front[i].Obj {
			t.Fatal("con la misma semilla tiene que salir lo mismo")
		}
		obj, ok := g.Evaluate(a.Front[i].Seq)
		if !ok {
			t.Fatal("ruta no válida")
		}
		for k := 0; k < 3; k++ {
			if math.Abs(obj[k]-a.Front[i].Obj[k]) > 1e-6 {
				t.Fatal("los objetivos no cuadran con la ruta")
			}
		}
	}
}

// El recocido nunca puede empeorar el punto de partida: lo que sale tiene
// que dominar o igualar a cada solución del heurístico geométrico.
func TestSAImprovesStart(t *testing.T) {
	g := graph(t, "n20")
	start := geoheuristic.Solve(g).Front
	res := Solve(g, start, Options{Seed: 1, ItersPerWeight: 5000})
	for _, s := range start {
		covered := false
		for _, r := range res.Front {
			if model.WeaklyDominates(r.Obj, s.Obj) {
				covered = true
			}
		}
		if !covered {
			t.Fatal("se ha perdido una solución de partida")
		}
	}
	if len(res.Front) <= len(start) {
		t.Fatal("el recocido debería encontrar más soluciones que el heurístico")
	}
}
