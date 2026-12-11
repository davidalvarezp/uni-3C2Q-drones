// Package metaheuristic refina las rutas con recocido simulado (simulated
// annealing, Kirkpatrick et al., 1983) en versión multiobjetivo.
//
// Idea: el recocido normal minimiza un único número. Para sacar una frontera
// lo lanzo varias veces, cada una con un vector de pesos distinto
// w = (w_dist, w_riesgo, w_recargas) que suma 1, y cada vez minimizo
// f = Σ w_k · objetivo_k / escala_k. Así unas pasadas tiran hacia rutas cortas,
// otras hacia rutas seguras y otras hacia pocas recargas.
//
// Todas las rutas factibles que voy probando se ofrecen a un archivo de Pareto
// común; cuando se llena, lo recorto con la crowding distance de NSGA-II para
// quedarme con las soluciones más repartidas.
//
// Coste: (número de pesos) x (iteraciones) x O(N·S²) por evaluar cada vecino.
package metaheuristic

import (
	"math"
	"math/rand"

	"github.com/davidalvarezp/uni-3C2Q-drones/model"
)

// Options controla el recocido.
type Options struct {
	Seed           int64
	ItersPerWeight int // iteraciones por vector de pesos (0 = 1500·N)
	WeightSteps    int // divisiones del simplex de pesos (4 -> 15 vectores)
	ArchiveMax     int // tamaño máximo del archivo de Pareto
}

// Result es lo que devuelve el algoritmo.
type Result struct {
	Front       []model.Solution
	Evaluations int64 // vecinos evaluados
	Accepted    int64 // movimientos aceptados
}

// Weights genera todos los vectores (i, j, k)/steps con i+j+k = steps.
func Weights(steps int) [][3]float64 {
	var ws [][3]float64
	for i := 0; i <= steps; i++ {
		for j := 0; i+j <= steps; j++ {
			k := steps - i - j
			ws = append(ws, [3]float64{float64(i) / float64(steps), float64(j) / float64(steps), float64(k) / float64(steps)})
		}
	}
	return ws
}

// Solve refina las soluciones de partida (las del heurístico geométrico).
func Solve(g *model.Graph, start []model.Solution, opt Options) Result {
	if opt.ItersPerWeight == 0 {
		opt.ItersPerWeight = 1500 * g.N
	}
	if opt.WeightSteps == 0 {
		opt.WeightSteps = 4
	}
	if opt.ArchiveMax == 0 {
		opt.ArchiveMax = 100
	}
	rng := rand.New(rand.NewSource(opt.Seed))
	arch := model.Archive{Max: opt.ArchiveMax}
	for _, s := range start {
		arch.Add(s)
	}
	var res Result

	// Escala de cada objetivo: la media de las soluciones de partida, para que
	// km, riesgo y recargas se puedan sumar en la misma función.
	var scale model.Objectives
	for _, s := range start {
		for k := 0; k < 3; k++ {
			scale[k] += s.Obj[k] / float64(len(start))
		}
	}
	for k := range scale {
		scale[k] = math.Max(scale[k], 1)
	}

	for _, w := range Weights(opt.WeightSteps) {
		f := func(o model.Objectives) float64 {
			return w[0]*o[0]/scale[0] + w[1]*o[1]/scale[1] + w[2]*o[2]/scale[2]
		}
		// Empiezo desde la solución de partida que mejor puntúa con estos pesos.
		cur := start[0]
		for _, s := range start[1:] {
			if f(s.Obj) < f(cur.Obj) {
				cur = s
			}
		}
		order := append([]int(nil), cur.Order...)
		force := make([]bool, len(order)+1)
		copy(force, cur.Force)
		curF := f(cur.Obj)
		cand := make([]int, len(order))
		candF := make([]bool, len(force))

		// Temperatura inicial: que un empeoramiento medio se acepte el 50 %
		// de las veces al principio. Final: mil veces más baja.
		t0 := initialTemperature(g, order, force, f, curF, rng)
		tEnd := t0 * 1e-3
		alpha := math.Pow(tEnd/t0, 1/float64(opt.ItersPerWeight))
		t := t0

		for it := 0; it < opt.ItersPerWeight; it++ {
			copy(cand, order)
			copy(candF, force)
			randomMove(cand, candF, rng)
			res.Evaluations++
			obj, ok := g.DecodeObj(cand, candF)
			if ok {
				// Al archivo solo construyo la ruta completa si de verdad entra.
				if !arch.DominatedBy(obj) {
					if s, ok2 := g.Decode(cand, candF); ok2 {
						arch.Add(s)
					}
				}
				delta := f(obj) - curF
				if delta <= 0 || rng.Float64() < math.Exp(-delta/t) {
					order, cand = cand, order
					force, candF = candF, force
					curF += delta
					res.Accepted++
				}
			}
			t *= alpha
		}
	}
	res.Front = arch.Sols
	return res
}

// randomMove aplica un movimiento al azar a la solución (orden + marcas de
// recarga voluntaria):
//   - 15 % poner/quitar una recarga voluntaria antes de un tramo
//   - 40 % 2-opt: invierte un trozo (quita cruces, como en el geométrico)
//   - 25 % reubicar: saca un destino y lo mete en otra posición
//   - 20 % intercambio de dos destinos
func randomMove(a []int, force []bool, rng *rand.Rand) {
	n := len(a)
	if n < 2 {
		return
	}
	if rng.Float64() < 0.15 {
		k := rng.Intn(len(force))
		force[k] = !force[k]
		return
	}
	i, j := rng.Intn(n), rng.Intn(n)
	for i == j {
		j = rng.Intn(n)
	}
	if i > j {
		i, j = j, i
	}
	switch r := rng.Float64(); {
	case r < 0.47:
		for ; i < j; i, j = i+1, j-1 {
			a[i], a[j] = a[j], a[i]
		}
	case r < 0.76:
		if rng.Intn(2) == 0 { // mover a[i] a la posición j
			x := a[i]
			copy(a[i:j], a[i+1:j+1])
			a[j] = x
		} else { // mover a[j] a la posición i
			x := a[j]
			copy(a[i+1:j+1], a[i:j])
			a[i] = x
		}
	default:
		a[i], a[j] = a[j], a[i]
	}
}

func initialTemperature(g *model.Graph, order []int, force []bool, f func(model.Objectives) float64, curF float64, rng *rand.Rand) float64 {
	cand := make([]int, len(order))
	candF := make([]bool, len(force))
	sum, cnt := 0.0, 0
	for k := 0; k < 100; k++ {
		copy(cand, order)
		copy(candF, force)
		randomMove(cand, candF, rng)
		if obj, ok := g.DecodeObj(cand, candF); ok {
			if d := f(obj) - curF; d > 0 {
				sum += d
				cnt++
			}
		}
	}
	if cnt == 0 || sum == 0 {
		return 1e-3
	}
	return -(sum / float64(cnt)) / math.Log(0.5)
}
