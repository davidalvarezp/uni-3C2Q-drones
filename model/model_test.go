package model

import (
	"math"
	"math/rand"
	"testing"

	"github.com/davidalvarezp/uni-3C2Q-drones/geom"
)

func loadGraph(t *testing.T, name string) *Graph {
	t.Helper()
	in, err := Load("../instances/" + name + ".json")
	if err != nil {
		t.Fatal(err)
	}
	g, err := Build(in)
	if err != nil {
		t.Fatal(err)
	}
	return g
}

// Ningún camino del grafo puede entrar en una zona no-fly.
func TestPathsAvoidNoFly(t *testing.T) {
	for _, name := range []string{"n10", "n15", "n20", "n25"} {
		g := loadGraph(t, name)
		for u := 0; u < g.K; u++ {
			for v := 0; v < g.K; v++ {
				if u == v {
					continue
				}
				path := g.Path[u][v]
				for i := 0; i+1 < len(path); i++ {
					for _, poly := range g.Inst.NoFly {
						if geom.SegmentCrossesPolygon(path[i], path[i+1], poly) {
							t.Fatalf("%s: el camino %d->%d entra en una zona no-fly", name, u, v)
						}
					}
				}
				// El camino nunca es más corto que la línea recta.
				if g.Dist[u][v] < geom.Dist(g.Pos[u], g.Pos[v])-1e-9 {
					t.Fatalf("%s: distancia %d->%d menor que la recta", name, u, v)
				}
			}
		}
		if err := g.CheckFeasible(); err != nil {
			t.Fatalf("%s: %v", name, err)
		}
	}
}

// El grafo es dirigido: por el viento, ir y volver no cuesta lo mismo.
func TestConsumptionIsAsymmetric(t *testing.T) {
	g := loadGraph(t, "n10")
	asym := 0
	for u := 0; u < g.K; u++ {
		for v := u + 1; v < g.K; v++ {
			if math.Abs(g.Cons[u][v]-g.Cons[v][u]) > 1e-6 {
				asym++
			}
			if math.Abs(g.Dist[u][v]-g.Dist[v][u]) > 1e-9 {
				t.Fatal("la distancia debería ser simétrica")
			}
		}
	}
	if asym == 0 {
		t.Fatal("el consumo debería ser asimétrico")
	}
}

// Lo que dice Decode tiene que coincidir con recalcular la ruta desde cero.
func TestDecodeMatchesEvaluate(t *testing.T) {
	g := loadGraph(t, "n20")
	r := rand.New(rand.NewSource(1))
	for k := 0; k < 300; k++ {
		order := r.Perm(g.N)
		for i := range order {
			order[i]++
		}
		force := make([]bool, g.N+1)
		for i := range force {
			force[i] = r.Intn(5) == 0
		}
		sol, ok := g.Decode(order, force)
		if !ok {
			t.Fatal("con esta instancia toda permutación debería ser factible")
		}
		obj, valid := g.Evaluate(sol.Seq)
		if !valid {
			t.Fatalf("ruta no válida: %v", sol.Seq)
		}
		for m := 0; m < 3; m++ {
			if math.Abs(obj[m]-sol.Obj[m]) > 1e-6 {
				t.Fatalf("objetivo %d: decode %v, evaluate %v", m, sol.Obj, obj)
			}
		}
		if o2, _ := g.DecodeObj(order, force); o2 != sol.Obj {
			t.Fatal("DecodeObj y Decode no coinciden")
		}
	}
}

func TestDominanceAndArchive(t *testing.T) {
	a := Objectives{1, 2, 0}
	b := Objectives{2, 2, 0}
	if !Dominates(a, b) || Dominates(b, a) || Dominates(a, a) {
		t.Fatal("dominancia mal")
	}
	var arch Archive
	arch.Add(Solution{Obj: Objectives{5, 5, 1}})
	arch.Add(Solution{Obj: Objectives{3, 7, 1}})
	arch.Add(Solution{Obj: Objectives{4, 4, 1}}) // domina a (5,5,1)
	arch.Add(Solution{Obj: Objectives{9, 9, 9}}) // dominada: no entra
	arch.Add(Solution{Obj: Objectives{3, 7, 1}}) // repetida: no entra
	if len(arch.Sols) != 2 {
		t.Fatalf("el archivo debería tener 2 soluciones, tiene %d", len(arch.Sols))
	}
}

func TestFastNonDominatedSort(t *testing.T) {
	objs := []Objectives{{1, 5, 0}, {2, 2, 0}, {5, 1, 0}, {3, 3, 0}, {6, 6, 0}}
	fronts := FastNonDominatedSort(objs)
	if len(fronts) != 3 || len(fronts[0]) != 3 || len(fronts[1]) != 1 || fronts[2][0] != 4 {
		t.Fatalf("frentes mal: %v", fronts)
	}
	cd := CrowdingDistance([]Objectives{{0, 4, 0}, {1, 2, 0}, {2, 1, 0}, {4, 0, 0}})
	if !math.IsInf(cd[0], 1) || !math.IsInf(cd[3], 1) || cd[1] <= 0 {
		t.Fatalf("crowding mal: %v", cd)
	}
	sols := []Solution{{Obj: Objectives{0, 4, 0}}, {Obj: Objectives{1, 2, 0}}, {Obj: Objectives{1.1, 1.9, 0}}, {Obj: Objectives{4, 0, 0}}}
	if got := TruncateByCrowding(sols, 3); len(got) != 3 {
		t.Fatal("el recorte debería dejar 3")
	}
}

func TestHypervolume(t *testing.T) {
	ref := Objectives{1, 1, 1}
	if hv := Hypervolume3D([]Objectives{{0, 0, 0}}, ref); math.Abs(hv-1) > 1e-12 {
		t.Fatalf("un punto en el origen domina el cubo entero: %v", hv)
	}
	// Dos cajas de 0.5x1x1 y 1x0.5x1 que se solapan en 0.5x0.5x1: 0.75.
	hv := Hypervolume3D([]Objectives{{0.5, 0, 0}, {0, 0.5, 0}}, ref)
	if math.Abs(hv-0.75) > 1e-12 {
		t.Fatalf("hv = %v, quería 0.75", hv)
	}
	// Rebanadas en z: (0,0,0.5) aporta 0.5 y (0.5,0.5,0) aporta 0.25 más 0.5*0.25 ... = 0.625
	hv = Hypervolume3D([]Objectives{{0, 0, 0.5}, {0.5, 0.5, 0}}, ref)
	if math.Abs(hv-0.625) > 1e-12 {
		t.Fatalf("hv = %v, quería 0.625", hv)
	}
	if d := Diversity([]Objectives{{0, 0, 0}, {3, 4, 0}}); math.Abs(d-5) > 1e-12 {
		t.Fatalf("diversidad = %v, quería 5", d)
	}
}
