package model

import "math"

// Objectives son los tres objetivos, todos a minimizar:
// [0] distancia total (km), [1] riesgo acumulado, [2] número de recargas.
type Objectives [3]float64

// Solution es una ruta completa.
type Solution struct {
	Order []int      `json:"order"`           // orden de visita de los destinos (permutación de 1..N)
	Force []bool     `json:"force,omitempty"` // Force[i]: recargar antes del tramo i aunque no haga falta
	Seq   []int      `json:"seq"`             // ruta real: hub, destinos y paradas de recarga, hub
	Obj   Objectives `json:"obj"`
}

// Leg es una forma concreta de ir de un nodo al siguiente destino: directo o
// parando antes a recargar en uno (o, si no queda otra, dos) cargadores.
type Leg struct {
	Via          []int   // cargadores intermedios
	To           int     // nodo al que se llega
	Dist, Risk   float64 // coste del tramo completo
	Recharges    int     // paradas de recarga del tramo
	BatteryAfter float64 // batería al llegar a To
}

const tol = 1e-9

// LegOptions devuelve todas las formas válidas de ir de cur (con batería b)
// al nodo to. Una forma es válida si al llegar a to queda batería suficiente
// para alcanzar el cargador más cercano (la "reserva"): así el dron nunca se
// queda tirado. Al recargar, la batería vuelve a la capacidad máxima.
func (g *Graph) LegOptions(cur int, b float64, to int) []Leg {
	B := g.Inst.Battery
	req := g.Reserve[to]
	var opts []Leg
	if b-g.Cons[cur][to] >= req-tol {
		opts = append(opts, Leg{To: to, Dist: g.Dist[cur][to], Risk: g.Risk[cur][to],
			BatteryAfter: b - g.Cons[cur][to]})
	}
	for _, s := range g.Chargers {
		if s == cur || s == to {
			continue
		}
		after := B - g.Cons[s][to]
		if after < req-tol {
			continue // ni recargando en s llego a "to" con reserva
		}
		if b >= g.Cons[cur][s]-tol {
			opts = append(opts, Leg{Via: []int{s}, To: to,
				Dist:      g.Dist[cur][s] + g.Dist[s][to],
				Risk:      g.Risk[cur][s] + g.Risk[s][to],
				Recharges: 1, BatteryAfter: after})
			continue
		}
		// s queda lejos: paro antes en otro cargador s1 (el que menos desvía).
		best, bestD := -1, math.Inf(1)
		for _, s1 := range g.Chargers {
			if s1 == cur || s1 == s || b < g.Cons[cur][s1]-tol || g.Cons[s1][s] > B+tol {
				continue
			}
			if d := g.Dist[cur][s1] + g.Dist[s1][s]; d < bestD {
				best, bestD = s1, d
			}
		}
		if best >= 0 {
			opts = append(opts, Leg{Via: []int{best, s}, To: to,
				Dist:      bestD + g.Dist[s][to],
				Risk:      g.Risk[cur][best] + g.Risk[best][s] + g.Risk[s][to],
				Recharges: 2, BatteryAfter: after})
		}
	}
	return opts
}

// greedyStep es la regla de recarga de los heurísticos: ir directo si se
// puede (es lo más corto y no recarga); si no, el desvío con menos paradas y,
// a igualdad, el que menos distancia añade. Con force = true recarga aunque
// pudiera ir directo (el recocido usa esto para probar a recargar antes, en
// una estación que pille de camino, y ahorrarse un desvío peor más tarde). Hace lo mismo que mirar todas las
// LegOptions y quedarse con la mejor, pero sin reservar memoria, porque el
// recocido la llama cientos de miles de veces.
func (g *Graph) greedyStep(cur int, b float64, to int, force bool) (st step, ok bool) {
	B := g.Inst.Battery
	req := g.Reserve[to]
	direct := b-g.Cons[cur][to] >= req-tol
	directStep := step{dist: g.Dist[cur][to], risk: g.Risk[cur][to], bAfter: b - g.Cons[cur][to], v1: -1, v2: -1}
	if direct && !force {
		return directStep, true
	}
	best := step{rech: 99}
	for _, s := range g.Chargers {
		if s == cur || s == to || B-g.Cons[s][to] < req-tol {
			continue
		}
		var cand step
		if b >= g.Cons[cur][s]-tol {
			cand = step{dist: g.Dist[cur][s] + g.Dist[s][to], risk: g.Risk[cur][s] + g.Risk[s][to],
				rech: 1, v1: s, v2: -1}
		} else {
			s1, d1 := -1, math.Inf(1)
			for _, c := range g.Chargers {
				if c == cur || c == s || b < g.Cons[cur][c]-tol || g.Cons[c][s] > B+tol {
					continue
				}
				if d := g.Dist[cur][c] + g.Dist[c][s]; d < d1 {
					s1, d1 = c, d
				}
			}
			if s1 < 0 {
				continue
			}
			cand = step{dist: d1 + g.Dist[s][to], risk: g.Risk[cur][s1] + g.Risk[s1][s] + g.Risk[s][to],
				rech: 2, v1: s1, v2: s}
		}
		cand.bAfter = B - g.Cons[s][to]
		if cand.rech < best.rech || (cand.rech == best.rech && cand.dist < best.dist) {
			best = cand
		}
	}
	if best.rech == 99 {
		return directStep, direct // forzado pero sin desvío posible: voy directo si puedo
	}
	return best, true
}

type step struct {
	dist, risk, bAfter float64
	rech               int
	v1, v2             int // cargadores intermedios (-1 si no hay)
}

// Decode convierte un orden de destinos en una ruta completa: sale del hub con
// la batería llena, visita los destinos en ese orden metiendo las recargas que
// hagan falta, y vuelve al hub. Coste O(N·S²). Lo usan el heurístico
// geométrico y el recocido simulado (el B&B explora todas las opciones).
// force puede ser nil (nunca recargar por gusto) o tener N+1 posiciones.
func (g *Graph) Decode(order []int, force []bool) (Solution, bool) {
	sol := Solution{Order: append([]int(nil), order...), Seq: make([]int, 0, len(order)+6)}
	if force != nil {
		sol.Force = append([]bool(nil), force...)
	}
	sol.Seq = append(sol.Seq, 0)
	obj, ok := g.decode(order, force, &sol.Seq)
	sol.Obj = obj
	return sol, ok
}

// DecodeObj hace lo mismo que Decode pero solo calcula los objetivos (sin
// construir la secuencia), para no gastar memoria en cada vecino del recocido.
func (g *Graph) DecodeObj(order []int, force []bool) (Objectives, bool) {
	return g.decode(order, force, nil)
}

func (g *Graph) decode(order []int, force []bool, seq *[]int) (Objectives, bool) {
	var o Objectives
	cur, b := 0, g.Inst.Battery
	for i := 0; i <= len(order); i++ {
		to := 0 // al final vuelvo al hub
		if i < len(order) {
			to = order[i]
		}
		st, ok := g.greedyStep(cur, b, to, force != nil && force[i])
		if !ok {
			return o, false
		}
		if seq != nil {
			if st.v1 >= 0 {
				*seq = append(*seq, st.v1)
			}
			if st.v2 >= 0 {
				*seq = append(*seq, st.v2)
			}
			*seq = append(*seq, to)
		}
		o[0] += st.dist
		o[1] += st.risk
		o[2] += float64(st.rech)
		cur, b = to, st.bAfter
	}
	return o, true
}

// Evaluate recalcula los objetivos de una secuencia completa (hub ... hub)
// y comprueba que sea válida. Lo uso en los tests para no fiarme de lo que
// devuelve cada algoritmo.
func (g *Graph) Evaluate(seq []int) (Objectives, bool) {
	var o Objectives
	if len(seq) < 2 || seq[0] != 0 || seq[len(seq)-1] != 0 {
		return o, false
	}
	B := g.Inst.Battery
	b := B
	seen := make([]bool, g.N+1)
	for i := 0; i+1 < len(seq); i++ {
		u, v := seq[i], seq[i+1]
		if u == v {
			return o, false
		}
		o[0] += g.Dist[u][v]
		o[1] += g.Risk[u][v]
		b -= g.Cons[u][v]
		if b < -tol {
			return o, false // se queda sin batería
		}
		if g.IsCharger(v) {
			if i+1 < len(seq)-1 { // pasar por un cargador a mitad de ruta = recarga
				o[2]++
			}
			b = B
		} else {
			if seen[v] {
				return o, false // destino repetido
			}
			seen[v] = true
		}
	}
	for v := 1; v <= g.N; v++ {
		if !seen[v] {
			return o, false
		}
	}
	return o, true
}
