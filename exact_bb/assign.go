package exactbb

import "math"

// assignment resuelve el problema de asignación (algoritmo húngaro, O(n³)):
// dada una matriz de costes n x n, elige una casilla por fila y por columna
// minimizando la suma. Lo uso como cota: el camino que queda (nodo actual ->
// pendientes -> hub) es una asignación "cada nodo sale hacia uno distinto",
// así que el mínimo de la asignación nunca supera el coste real.
// a es la matriz en 1..n (fila y columna 0 sin usar); u, v, p, way son
// buffers para no reservar memoria en cada llamada.
type hungarian struct {
	u, v, minv []float64
	p, way     []int
	used       []bool
}

func (h *hungarian) solve(a [][]float64, n int) float64 {
	if cap(h.u) < n+1 {
		h.u = make([]float64, n+1)
		h.v = make([]float64, n+1)
		h.minv = make([]float64, n+1)
		h.p = make([]int, n+1)
		h.way = make([]int, n+1)
		h.used = make([]bool, n+1)
	}
	u, v, p, way := h.u[:n+1], h.v[:n+1], h.p[:n+1], h.way[:n+1]
	minv, used := h.minv[:n+1], h.used[:n+1]
	for i := range u {
		u[i], v[i], p[i], way[i] = 0, 0, 0, 0
	}
	for i := 1; i <= n; i++ {
		p[0] = i
		j0 := 0
		for j := range minv {
			minv[j] = math.Inf(1)
			used[j] = false
		}
		for {
			used[j0] = true
			i0, delta, j1 := p[j0], math.Inf(1), 0
			for j := 1; j <= n; j++ {
				if used[j] {
					continue
				}
				if cur := a[i0][j] - u[i0] - v[j]; cur < minv[j] {
					minv[j], way[j] = cur, j0
				}
				if minv[j] < delta {
					delta, j1 = minv[j], j
				}
			}
			if math.IsInf(delta, 1) {
				return math.Inf(1) // no hay asignación posible
			}
			for j := 0; j <= n; j++ {
				if used[j] {
					u[p[j]] += delta
					v[j] -= delta
				} else {
					minv[j] -= delta
				}
			}
			j0 = j1
			if p[j0] == 0 {
				break
			}
		}
		for {
			j1 := way[j0]
			p[j0] = p[j1]
			j0 = j1
			if j0 == 0 {
				break
			}
		}
	}
	return -v[0]
}
