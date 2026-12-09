package model

import (
	"container/heap"
	"fmt"
	"math"

	"github.com/davidalvarezp/uni-3C2Q-drones/geom"
)

// Numeración de nodos del grafo:
//
//	0              -> hub
//	1 .. N         -> destinos
//	N+1 .. N+S     -> estaciones de recarga
//
// El hub también recarga, así que "cargadores" = hub + estaciones.

// Graph es el grafo dirigido completo entre nodos importantes. El peso de la
// arista u->v es el vector <Dist, Risk, Cons> del camino más corto que evita
// las zonas no-fly (calculado con el grafo de visibilidad).
type Graph struct {
	Inst     *Instance
	N        int // número de destinos
	S        int // número de estaciones
	K        int // nodos totales = 1 + N + S
	Pos      []geom.Point
	Dist     [][]float64
	Risk     [][]float64
	Cons     [][]float64 // consumo de batería: no es simétrico por el viento
	Path     [][][]geom.Point
	Chargers []int     // hub + estaciones
	Reserve  []float64 // batería mínima para llegar desde v al cargador más cercano

	// Cotas inferiores por tramo: lo mínimo que puede costar ir de u a v
	// pasando opcionalmente por cargadores (Floyd-Warshall solo con cargadores
	// como intermedios). Las usa el Branch & Bound.
	DistLB, RiskLB, ConsLB [][]float64

	VisNodes int // nodos del grafo de visibilidad (para informar)
	VisEdges int // aristas visibles
}

// Margen (km) con el que separo los vértices de los polígonos para que los
// caminos rodeen la zona sin rozarla.
const inflate = 0.05

// IsCharger dice si el nodo v recarga la batería.
func (g *Graph) IsCharger(v int) bool { return v == 0 || v > g.N }

// Build construye el grafo a partir de la instancia.
func Build(in *Instance) (*Graph, error) {
	N, S := len(in.Destinations), len(in.Stations)
	K := 1 + N + S
	g := &Graph{Inst: in, N: N, S: S, K: K}
	g.Pos = append([]geom.Point{in.Hub}, in.Destinations...)
	g.Pos = append(g.Pos, in.Stations...)
	g.Chargers = []int{0}
	for s := N + 1; s < K; s++ {
		g.Chargers = append(g.Chargers, s)
	}

	// 1) Nodos del grafo de visibilidad: los K nodos importantes y los vértices
	//    de cada polígono un poco hacia fuera (si no caen dentro de otro).
	vis := append([]geom.Point(nil), g.Pos...)
	for _, poly := range in.NoFly {
		c := geom.Centroid(poly)
		for _, v := range poly {
			dir := v.Sub(c)
			q := v.Add(dir.Scale(inflate / dir.Norm()))
			if !insideAny(q, in.NoFly) && q.X >= 0 && q.Y >= 0 && q.X <= in.Width && q.Y <= in.Height {
				vis = append(vis, q)
			}
		}
	}
	V := len(vis)
	g.VisNodes = V

	// 2) Aristas de visibilidad: i y j se ven si el segmento no entra en
	//    ninguna zona no-fly (test de intersección de segmentos del tema 7).
	adj := make([][]float64, V)
	for i := range adj {
		adj[i] = make([]float64, V)
		for j := range adj[i] {
			adj[i][j] = math.Inf(1)
		}
	}
	for i := 0; i < V; i++ {
		for j := i + 1; j < V; j++ {
			if visible(vis[i], vis[j], in.NoFly) {
				d := geom.Dist(vis[i], vis[j])
				adj[i][j], adj[j][i] = d, d
				g.VisEdges++
			}
		}
	}

	// 3) Dijkstra desde cada nodo importante para sacar el camino más corto
	//    a todos los demás, y sumo los tres pesos a lo largo de la polilínea.
	g.Dist = newMatrix(K)
	g.Risk = newMatrix(K)
	g.Cons = newMatrix(K)
	g.Path = make([][][]geom.Point, K)
	for u := 0; u < K; u++ {
		dist, prev := dijkstra(adj, u)
		g.Path[u] = make([][]geom.Point, K)
		for v := 0; v < K; v++ {
			if u == v {
				continue
			}
			if math.IsInf(dist[v], 1) {
				return nil, fmt.Errorf("el nodo %d no es alcanzable desde %d", v, u)
			}
			var poly []geom.Point
			for x := v; x != -1; x = prev[x] {
				poly = append([]geom.Point{vis[x]}, poly...)
			}
			g.Path[u][v] = poly
			g.Dist[u][v], g.Risk[u][v], g.Cons[u][v] = polylineWeights(poly, in)
		}
	}

	// 4) Reserva de cada nodo: lo que cuesta llegar al cargador más cercano.
	g.Reserve = make([]float64, K)
	for v := 0; v < K; v++ {
		if g.IsCharger(v) {
			continue
		}
		best := math.Inf(1)
		for _, c := range g.Chargers {
			best = math.Min(best, g.Cons[v][c])
		}
		g.Reserve[v] = best
	}

	// 5) Cotas por tramo para el B&B.
	g.DistLB = g.lowerBoundMatrix(g.Dist)
	g.RiskLB = g.lowerBoundMatrix(g.Risk)
	g.ConsLB = g.lowerBoundMatrix(g.Cons)
	return g, nil
}

// CheckFeasible comprueba que con esta batería siempre se pueda completar la
// ruta: todos los cargadores se alcanzan entre sí con batería llena, y cada
// destino tiene algún cargador desde el que se llega guardando la reserva.
func (g *Graph) CheckFeasible() error {
	B := g.Inst.Battery
	for _, a := range g.Chargers {
		for _, b := range g.Chargers {
			if a != b && g.Cons[a][b] > B {
				return fmt.Errorf("los cargadores %d y %d están demasiado lejos", a, b)
			}
		}
	}
	for v := 1; v <= g.N; v++ {
		ok := false
		for _, s := range g.Chargers {
			if B-g.Cons[s][v] >= g.Reserve[v] {
				ok = true
				break
			}
		}
		if !ok {
			return fmt.Errorf("el destino %d no se puede alcanzar con esta batería", v)
		}
	}
	return nil
}

func insideAny(p geom.Point, polys [][]geom.Point) bool {
	for _, poly := range polys {
		if geom.PointInPolygon(p, poly) {
			return true
		}
	}
	return false
}

func visible(a, b geom.Point, polys [][]geom.Point) bool {
	for _, poly := range polys {
		if geom.SegmentCrossesPolygon(a, b, poly) {
			return false
		}
	}
	return true
}

// polylineWeights suma distancia, riesgo y consumo tramo a tramo.
//   - riesgo  = BaseRisk·km + Σ peso_zona · km dentro de la zona
//   - consumo = ConsPerKm · km · (1 - dir·viento): a favor del viento gasta
//     menos y en contra más, por eso Cons[u][v] != Cons[v][u].
func polylineWeights(poly []geom.Point, in *Instance) (d, r, c float64) {
	for i := 0; i+1 < len(poly); i++ {
		a, b := poly[i], poly[i+1]
		l := geom.Dist(a, b)
		if l < geom.Eps {
			continue
		}
		d += l
		r += in.BaseRisk * l
		for _, z := range in.RiskZones {
			r += z.Weight * geom.SegmentCircleLength(a, b, z.Center, z.Radius)
		}
		dir := b.Sub(a).Scale(1 / l)
		c += in.ConsPerKm * l * (1 - dir.Dot(in.Wind))
	}
	return
}

func newMatrix(k int) [][]float64 {
	m := make([][]float64, k)
	for i := range m {
		m[i] = make([]float64, k)
	}
	return m
}

// lowerBoundMatrix: Floyd-Warshall usando solo cargadores como nodos
// intermedios. Así LB[u][v] es lo mínimo que puede costar un tramo u->v en
// cualquier ruta válida (directo o con paradas de recarga por medio).
func (g *Graph) lowerBoundMatrix(w [][]float64) [][]float64 {
	lb := newMatrix(g.K)
	for i := range w {
		copy(lb[i], w[i])
	}
	for _, k := range g.Chargers {
		for i := 0; i < g.K; i++ {
			for j := 0; j < g.K; j++ {
				if i != j && lb[i][k]+lb[k][j] < lb[i][j] {
					lb[i][j] = lb[i][k] + lb[k][j]
				}
			}
		}
	}
	return lb
}

// ---- Dijkstra con montículo (container/heap) ----

type item struct {
	v int
	d float64
}
type pq []item

func (h pq) Len() int            { return len(h) }
func (h pq) Less(i, j int) bool  { return h[i].d < h[j].d }
func (h pq) Swap(i, j int)       { h[i], h[j] = h[j], h[i] }
func (h *pq) Push(x interface{}) { *h = append(*h, x.(item)) }
func (h *pq) Pop() interface{} {
	old := *h
	x := old[len(old)-1]
	*h = old[:len(old)-1]
	return x
}

func dijkstra(adj [][]float64, src int) ([]float64, []int) {
	V := len(adj)
	dist := make([]float64, V)
	prev := make([]int, V)
	for i := range dist {
		dist[i] = math.Inf(1)
		prev[i] = -1
	}
	dist[src] = 0
	h := &pq{{src, 0}}
	for h.Len() > 0 {
		it := heap.Pop(h).(item)
		if it.d > dist[it.v] {
			continue
		}
		for w := 0; w < V; w++ {
			if nd := it.d + adj[it.v][w]; nd < dist[w] {
				dist[w] = nd
				prev[w] = it.v
				heap.Push(h, item{w, nd})
			}
		}
	}
	return dist, prev
}
