// Package exactbb es el enfoque exacto: Branch & Bound multiobjetivo.
//
// Recorre en profundidad (backtracking) el árbol de todas las rutas: en cada
// nodo del árbol el dron está en un sitio, con cierta batería y con un
// conjunto de destinos ya visitados, y las ramas son "a qué destino voy ahora
// y cómo" (directo o parando a recargar en cada cargador posible). Al llegar
// a una hoja tengo una ruta completa y la meto en el archivo de Pareto.
//
// Para no recorrer las N! rutas uso tres podas:
//
//  1. Cota inferior: a lo que llevo gastado le sumo lo mínimo que puede costar
//     lo que falta (a cada pendiente hay que entrar y de cada uno salir una
//     vez, como poco por su arista más barata). Si alguna
//     solución del archivo ya es igual o mejor que esa cota en los tres
//     objetivos, ninguna ruta de esa rama puede entrar en la frontera: podo.
//  2. Dominancia de etiquetas: si ya pasé antes por el mismo nodo con los
//     mismos destinos visitados, gastando lo mismo o menos y con igual o más
//     batería, lo que queda por hacer es igual o peor: podo.
//  3. Archivo inicial: arranco con la frontera del heurístico geométrico, así
//     la poda 1 funciona desde el principio (poda guiada por heurística).
//
// Si termina, la frontera es la exacta. Si se acaba el tiempo, devuelvo la
// mejor aproximación encontrada y Complete = false. En el peor caso el
// coste es O(N!·(S+1)^N), exponencial.
package exactbb

import (
	"math"
	"sort"
	"time"

	"github.com/davidalvarezp/uni-3C2Q-drones/model"
)

// Options controla la búsqueda.
type Options struct {
	TimeLimit time.Duration    // 0 = sin límite
	MaxLabels int              // máximo de etiquetas guardadas (memoria)
	Seed      []model.Solution // soluciones iniciales (del heurístico)
}

// Result es lo que devuelve el algoritmo.
type Result struct {
	Front       []model.Solution
	Nodes       int64 // nodos del árbol visitados
	BoundPrunes int64 // podas por cota
	LabelPrunes int64 // podas por dominancia de etiquetas
	Labels      int   // etiquetas guardadas al final
	Complete    bool  // true si ha recorrido todo el árbol (frontera exacta)
}

type label struct {
	cost model.Objectives
	bat  float64
}

type solver struct {
	g         *model.Graph
	arch      model.Archive
	deadline  time.Time
	stopped   bool
	res       Result
	labels    map[uint64][]label
	maxLabels int
	seq       []int // ruta actual (hub, ..., nodo actual)
	order     []int // destinos en el orden visitado
	pend      []int // buffer para no reservar memoria en cada cota
}

// Solve ejecuta el Branch & Bound.
func Solve(g *model.Graph, opt Options) Result {
	s := &solver{g: g, labels: map[uint64][]label{}, maxLabels: opt.MaxLabels}
	if s.maxLabels == 0 {
		s.maxLabels = 1_500_000
	}
	if opt.TimeLimit > 0 {
		s.deadline = time.Now().Add(opt.TimeLimit)
	}
	for _, sol := range opt.Seed {
		s.arch.Add(sol)
	}
	s.seq = []int{0}
	s.dfs(0, g.Inst.Battery, 0, model.Objectives{})
	s.res.Front = s.arch.Sols
	s.res.Complete = !s.stopped
	return s.res
}

func (s *solver) dfs(cur int, bat float64, mask uint64, cost model.Objectives) {
	if s.stopped {
		return
	}
	s.res.Nodes++
	if s.res.Nodes&1023 == 0 && !s.deadline.IsZero() && time.Now().After(s.deadline) {
		s.stopped = true
		return
	}
	g := s.g

	// Hoja: ya están todos los destinos, solo queda volver al hub.
	if len(s.order) == g.N {
		for _, l := range g.LegOptions(cur, bat, 0) {
			total := add(cost, l)
			if s.arch.DominatedBy(total) {
				continue
			}
			seq := append(append(append([]int(nil), s.seq...), l.Via...), 0)
			s.arch.Add(model.Solution{Order: append([]int(nil), s.order...), Seq: seq, Obj: total})
		}
		return
	}

	// Poda 1: cota inferior.
	lb := s.bound(cur, bat, mask)
	for k := 0; k < 3; k++ {
		lb[k] += cost[k]
	}
	if s.arch.DominatedBy(lb) {
		s.res.BoundPrunes++
		return
	}
	// Poda 2: dominancia de etiquetas en el estado (nodo actual, visitados).
	if s.labelDominated(uint64(cur)|mask<<6, cost, bat) {
		s.res.LabelPrunes++
		return
	}

	// Ramas: cada destino pendiente y cada forma de llegar. Exploro primero
	// las más cortas para encontrar pronto buenas soluciones (y podar más).
	type branch struct {
		l model.Leg
	}
	var br []branch
	for v := 1; v <= g.N; v++ {
		if mask&(1<<uint(v-1)) != 0 {
			continue
		}
		for _, l := range g.LegOptions(cur, bat, v) {
			br = append(br, branch{l})
		}
	}
	sort.Slice(br, func(i, j int) bool { return br[i].l.Dist < br[j].l.Dist })
	for _, b := range br {
		l := b.l
		n0 := len(s.seq)
		s.seq = append(s.seq, l.Via...)
		s.seq = append(s.seq, l.To)
		s.order = append(s.order, l.To)
		s.dfs(l.To, l.BatteryAfter, mask|1<<uint(l.To-1), add(cost, l))
		s.seq = s.seq[:n0]
		s.order = s.order[:len(s.order)-1]
		if s.stopped {
			return
		}
	}
}

func add(c model.Objectives, l model.Leg) model.Objectives {
	return model.Objectives{c[0] + l.Dist, c[1] + l.Risk, c[2] + float64(l.Recharges)}
}

// bound calcula una cota inferior de lo que falta, con dos argumentos que se
// pueden usar a la vez (me quedo con el mayor de los dos en cada objetivo):
//   - entradas: a cada destino pendiente y al hub (la vuelta) hay que llegar
//     una vez, desde el nodo actual o desde otro pendiente;
//   - salidas: del nodo actual y de cada pendiente hay que salir una vez,
//     hacia otro pendiente o hacia el hub.
//
// Uso las matrices LB, que ya incluyen los posibles desvíos a recargar.
// Para las recargas: si la energía mínima que falta supera la batería que
// tengo, harán falta al menos ceil((energía - batería) / capacidad) recargas.
// Coste O(N²).
func (s *solver) bound(cur int, bat float64, mask uint64) model.Objectives {
	g := s.g
	pend := s.pend[:0]
	for v := 1; v <= g.N; v++ {
		if mask&(1<<uint(v-1)) == 0 {
			pend = append(pend, v)
		}
	}
	mats := [3][][]float64{g.DistLB, g.RiskLB, g.ConsLB}
	var in, out [3]float64
	// Entradas.
	for i := 0; i <= len(pend); i++ {
		t := 0
		if i < len(pend) {
			t = pend[i]
		}
		for m := 0; m < 3; m++ {
			best := math.Inf(1)
			if t != 0 || len(pend) == 0 {
				best = mats[m][cur][t]
			}
			for _, u := range pend {
				if u != t && mats[m][u][t] < best {
					best = mats[m][u][t]
				}
			}
			in[m] += best
		}
	}
	// Salidas.
	for i := -1; i < len(pend); i++ {
		u := cur
		if i >= 0 {
			u = pend[i]
		}
		for m := 0; m < 3; m++ {
			best := math.Inf(1)
			if u != cur || len(pend) == 0 {
				best = mats[m][u][0] // a la vuelta al hub solo se va desde un pendiente
			}
			for _, t := range pend {
				if t != u && mats[m][u][t] < best {
					best = mats[m][u][t]
				}
			}
			out[m] += best
		}
	}
	s.pend = pend
	lb := model.Objectives{math.Max(in[0], out[0]), math.Max(in[1], out[1]), 0}
	cons := math.Max(in[2], out[2])
	if need := (cons - bat) / g.Inst.Battery; need > 1e-9 {
		lb[2] = math.Ceil(need - 1e-9)
	}
	return lb
}

// labelDominated mira si ya hubo una etiqueta mejor o igual en este estado.
// Si no, guarda la nueva (y borra las que la nueva domina).
func (s *solver) labelDominated(key uint64, cost model.Objectives, bat float64) bool {
	ls := s.labels[key]
	for _, l := range ls {
		if l.bat >= bat-1e-9 && model.WeaklyDominates(l.cost, cost) {
			return true
		}
	}
	keep := ls[:0]
	for _, l := range ls {
		if !(bat >= l.bat-1e-9 && model.WeaklyDominates(cost, l.cost)) {
			keep = append(keep, l)
		}
	}
	removed := len(ls) - len(keep)
	s.res.Labels -= removed
	if s.res.Labels < s.maxLabels {
		keep = append(keep, label{cost, bat})
		s.res.Labels++
	}
	s.labels[key] = keep
	return false
}
