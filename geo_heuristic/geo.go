// Package geoheuristic es el enfoque geométrico: construye rutas factibles muy
// rápido usando solo geometría del tema 7.
//
//  1. Los caminos que esquivan las zonas no-fly ya vienen del grafo de
//     visibilidad (model.Build): dos puntos se "ven" si el segmento que los une
//     no corta ningún polígono, y el camino más corto rodea los polígonos
//     pasando por sus vértices.
//  2. Barrido angular: ordeno los destinos por ángulo alrededor del hub (con
//     productos vectoriales, como en el scan de Graham) y los recorro en ese
//     orden. Empiezo en cada destino y en los dos sentidos: 2N rutas.
//  3. Quitar cruces: si dos tramos de la ruta se cortan (test de intersección
//     de segmentos), invierto el trozo entre ellos; en el plano una ruta con
//     cruces nunca es la más corta.
//  4. Me quedo con las rutas no dominadas: esa es su frontera de Pareto.
//
// Coste: ordenar O(N log N) y, por cada una de las 2N rutas, pasadas de
// O(N²) comprobaciones de cruce. En total O(N³·p) con p pasadas (pocas).
package geoheuristic

import (
	"sort"

	"github.com/davidalvarezp/uni-3C2Q-drones/geom"
	"github.com/davidalvarezp/uni-3C2Q-drones/model"
)

// Result es lo que devuelve el algoritmo.
type Result struct {
	Front     []model.Solution
	Tours     int // rutas construidas
	Uncrosses int // cruces eliminados en total
}

// Solve ejecuta el heurístico geométrico.
func Solve(g *model.Graph) Result {
	var res Result
	arch := model.Archive{}
	sorted := AngularOrder(g)
	n := len(sorted)
	for start := 0; start < n; start++ {
		for _, dir := range []int{1, -1} {
			order := make([]int, n)
			for i := 0; i < n; i++ {
				order[i] = sorted[((start+dir*i)%n+n)%n]
			}
			res.Tours++
			if s, ok := g.Decode(order, nil); ok {
				arch.Add(s) // la ruta del barrido tal cual
			}
			res.Uncrosses += Uncross(g, order)
			if s, ok := g.Decode(order, nil); ok {
				arch.Add(s) // y la misma sin cruces
			}
		}
	}
	res.Front = arch.Sols
	return res
}

// AngularOrder ordena los destinos por ángulo polar alrededor del hub sin usar
// trigonometría: primero miro en qué semiplano está cada punto y, dentro del
// mismo semiplano, el signo del producto vectorial dice cuál va antes.
func AngularOrder(g *model.Graph) []int {
	hub := g.Pos[0]
	half := func(p geom.Point) int { // 0: ángulo en [0, π), 1: en [π, 2π)
		d := p.Sub(hub)
		if d.Y > 0 || (d.Y == 0 && d.X > 0) {
			return 0
		}
		return 1
	}
	ids := make([]int, g.N)
	for i := range ids {
		ids[i] = i + 1
	}
	sort.Slice(ids, func(a, b int) bool {
		pa, pb := g.Pos[ids[a]], g.Pos[ids[b]]
		ha, hb := half(pa), half(pb)
		if ha != hb {
			return ha < hb
		}
		c := geom.Cross(hub, pa, pb)
		if c != 0 {
			return c > 0 // pa está antes girando en sentido antihorario
		}
		return geom.Dist(hub, pa) < geom.Dist(hub, pb)
	})
	return ids
}

// Uncross quita cruces de la ruta hub -> order -> hub (modifica order). Para
// cada par de tramos no consecutivos comprueba si los segmentos se cortan; si
// se cortan, invierte el trozo de en medio (movimiento 2-opt) y lo acepta solo
// si la distancia real (rodeando zonas no-fly) baja. Repite hasta que no
// quedan cambios. Devuelve cuántos cruces ha quitado.
func Uncross(g *model.Graph, order []int) int {
	n := len(order)
	node := func(i int) int { // posición i del circuito cerrado: 0 y n+1 son el hub
		if i == 0 || i == n+1 {
			return 0
		}
		return order[i-1]
	}
	removed := 0
	for pass := 0; pass < 100; pass++ {
		changed := false
		for i := 0; i < n; i++ { // tramo i: node(i) -> node(i+1)
			for j := i + 2; j <= n; j++ { // tramo j: node(j) -> node(j+1)
				a, b, c, d := node(i), node(i+1), node(j), node(j+1)
				if !geom.SegmentsProperlyIntersect(g.Pos[a], g.Pos[b], g.Pos[c], g.Pos[d]) {
					continue
				}
				// Invertir b..c cambia a->b y c->d por a->c y b->d.
				before := g.Dist[a][b] + g.Dist[c][d]
				after := g.Dist[a][c] + g.Dist[b][d]
				if after < before-1e-9 {
					reverse(order, i, j-1) // posiciones i+1..j del circuito
					removed++
					changed = true
				}
			}
		}
		if !changed {
			break
		}
	}
	return removed
}

func reverse(a []int, i, j int) {
	for ; i < j; i, j = i+1, j-1 {
		a[i], a[j] = a[j], a[i]
	}
}
