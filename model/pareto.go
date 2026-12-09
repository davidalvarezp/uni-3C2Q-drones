package model

import (
	"math"
	"sort"
)

// Dominates dice si a domina a b (minimizando): a no es peor en ningún
// objetivo y es mejor en al menos uno.
func Dominates(a, b Objectives) bool {
	better := false
	for k := range a {
		if a[k] > b[k]+tol {
			return false
		}
		if a[k] < b[k]-tol {
			better = true
		}
	}
	return better
}

// WeaklyDominates: a no es peor que b en ningún objetivo (puede ser igual).
func WeaklyDominates(a, b Objectives) bool {
	for k := range a {
		if a[k] > b[k]+tol {
			return false
		}
	}
	return true
}

// Archive guarda solo soluciones no dominadas entre sí (aproximación a la
// frontera de Pareto). Si dos soluciones tienen los mismos objetivos me
// quedo con la primera.
type Archive struct {
	Sols []Solution
	Max  int // 0 = sin límite; si se pasa, recorto con crowding distance (NSGA-II)
}

// Add intenta meter s. Devuelve true si ha entrado.
func (a *Archive) Add(s Solution) bool {
	for _, t := range a.Sols {
		if WeaklyDominates(t.Obj, s.Obj) {
			return false
		}
	}
	keep := a.Sols[:0]
	for _, t := range a.Sols {
		if !Dominates(s.Obj, t.Obj) {
			keep = append(keep, t)
		}
	}
	a.Sols = append(keep, cloneSol(s))
	if a.Max > 0 && len(a.Sols) > a.Max {
		a.Sols = TruncateByCrowding(a.Sols, a.Max)
	}
	return true
}

// DominatedBy dice si algún punto del archivo es igual o mejor que o en todo.
// El B&B lo usa para podar: si la cota inferior ya está dominada, fuera.
func (a *Archive) DominatedBy(o Objectives) bool {
	for _, t := range a.Sols {
		if WeaklyDominates(t.Obj, o) {
			return true
		}
	}
	return false
}

func cloneSol(s Solution) Solution {
	c := Solution{Order: append([]int(nil), s.Order...), Seq: append([]int(nil), s.Seq...), Obj: s.Obj}
	if s.Force != nil {
		c.Force = append([]bool(nil), s.Force...)
	}
	return c
}

// FastNonDominatedSort es el reparto en frentes de NSGA-II (Deb et al., 2002):
// el frente 0 son los no dominados, el 1 los que solo domina el frente 0, etc.
// Coste O(M·P²) con M objetivos y P soluciones.
func FastNonDominatedSort(objs []Objectives) [][]int {
	P := len(objs)
	dominatedBy := make([][]int, P) // a quién domina cada uno
	count := make([]int, P)         // cuántos le dominan
	var fronts [][]int
	var first []int
	for p := 0; p < P; p++ {
		for q := 0; q < P; q++ {
			if Dominates(objs[p], objs[q]) {
				dominatedBy[p] = append(dominatedBy[p], q)
			} else if Dominates(objs[q], objs[p]) {
				count[p]++
			}
		}
		if count[p] == 0 {
			first = append(first, p)
		}
	}
	cur := first
	for len(cur) > 0 {
		fronts = append(fronts, cur)
		var next []int
		for _, p := range cur {
			for _, q := range dominatedBy[p] {
				count[q]--
				if count[q] == 0 {
					next = append(next, q)
				}
			}
		}
		cur = next
	}
	return fronts
}

// CrowdingDistance (NSGA-II): para cada solución de un frente, suma por cada
// objetivo la distancia normalizada entre sus dos vecinas. Los extremos tienen
// distancia infinita para no perderlos nunca. Más distancia = zona menos poblada.
func CrowdingDistance(objs []Objectives) []float64 {
	n := len(objs)
	cd := make([]float64, n)
	if n <= 2 {
		for i := range cd {
			cd[i] = math.Inf(1)
		}
		return cd
	}
	idx := make([]int, n)
	for m := 0; m < 3; m++ {
		for i := range idx {
			idx[i] = i
		}
		sort.Slice(idx, func(a, b int) bool { return objs[idx[a]][m] < objs[idx[b]][m] })
		lo, hi := objs[idx[0]][m], objs[idx[n-1]][m]
		cd[idx[0]], cd[idx[n-1]] = math.Inf(1), math.Inf(1)
		if hi-lo < tol {
			continue
		}
		for i := 1; i < n-1; i++ {
			cd[idx[i]] += (objs[idx[i+1]][m] - objs[idx[i-1]][m]) / (hi - lo)
		}
	}
	return cd
}

// TruncateByCrowding quita una a una las soluciones con menos crowding
// distance hasta quedarse con max. Así el archivo no crece sin límite y
// conserva la parte más repartida de la frontera.
func TruncateByCrowding(sols []Solution, max int) []Solution {
	for len(sols) > max {
		objs := make([]Objectives, len(sols))
		for i, s := range sols {
			objs[i] = s.Obj
		}
		cd := CrowdingDistance(objs)
		worst := 0
		for i := range cd {
			if cd[i] < cd[worst] {
				worst = i
			}
		}
		sols = append(sols[:worst], sols[worst+1:]...)
	}
	return sols
}
