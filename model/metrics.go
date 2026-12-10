package model

import (
	"math"
	"sort"
)

// Normalizer pasa los objetivos a [0,1] usando el ideal y el nadir de la
// unión de todas las fronteras de una instancia, para que los tres objetivos
// pesen lo mismo en el hipervolumen y en la diversidad.
type Normalizer struct {
	Ideal, Nadir Objectives
}

// NewNormalizer calcula ideal (mínimos) y nadir (máximos) de un conjunto.
func NewNormalizer(all []Objectives) Normalizer {
	var n Normalizer
	for k := 0; k < 3; k++ {
		n.Ideal[k], n.Nadir[k] = math.Inf(1), math.Inf(-1)
	}
	for _, o := range all {
		for k := 0; k < 3; k++ {
			n.Ideal[k] = math.Min(n.Ideal[k], o[k])
			n.Nadir[k] = math.Max(n.Nadir[k], o[k])
		}
	}
	return n
}

// Apply normaliza un vector. Si un objetivo no varía, queda en 0.
func (n Normalizer) Apply(o Objectives) Objectives {
	var r Objectives
	for k := 0; k < 3; k++ {
		if d := n.Nadir[k] - n.Ideal[k]; d > tol {
			r[k] = (o[k] - n.Ideal[k]) / d
		}
	}
	return r
}

// Hypervolume3D calcula el volumen dominado por los puntos (ya normalizados)
// y acotado por el punto de referencia ref. Más volumen = mejor frontera.
//
// Método por "rebanadas": ordeno por el tercer objetivo y, entre cada valor y
// el siguiente, el volumen es (altura de la rebanada) x (área 2D dominada por
// los puntos que ya han aparecido). Para 3 objetivos esto es exacto y cuesta
// O(P² log P), de sobra para fronteras de decenas de puntos.
func Hypervolume3D(pts []Objectives, ref Objectives) float64 {
	var p []Objectives
	for _, o := range pts {
		if o[0] < ref[0] && o[1] < ref[1] && o[2] < ref[2] {
			p = append(p, o)
		}
	}
	if len(p) == 0 {
		return 0
	}
	sort.Slice(p, func(i, j int) bool { return p[i][2] < p[j][2] })
	vol := 0.0
	for i := range p {
		zNext := ref[2]
		if i+1 < len(p) {
			zNext = p[i+1][2]
		}
		if h := zNext - p[i][2]; h > 0 {
			vol += h * hypervolume2D(p[:i+1], ref)
		}
	}
	return vol
}

// hypervolume2D: área dominada en los dos primeros objetivos (barrido en x).
func hypervolume2D(pts []Objectives, ref Objectives) float64 {
	p := append([]Objectives(nil), pts...)
	sort.Slice(p, func(i, j int) bool { return p[i][0] < p[j][0] })
	area, bestY := 0.0, ref[1]
	for i := range p {
		if p[i][1] >= bestY {
			continue // dominado en 2D por uno anterior
		}
		xNext := ref[0]
		for j := i + 1; j < len(p); j++ {
			if p[j][1] < p[i][1] {
				xNext = p[j][0]
				break
			}
		}
		area += (xNext - p[i][0]) * (ref[1] - p[i][1])
		bestY = p[i][1]
	}
	return area
}

// Diversity es la distancia media entre todas las parejas de soluciones de la
// frontera (en el espacio de objetivos normalizado). Si hay 0 o 1 soluciones
// vale 0: una frontera de un solo punto no tiene variedad.
func Diversity(pts []Objectives) float64 {
	n := len(pts)
	if n < 2 {
		return 0
	}
	sum := 0.0
	for i := 0; i < n; i++ {
		for j := i + 1; j < n; j++ {
			d := 0.0
			for k := 0; k < 3; k++ {
				d += (pts[i][k] - pts[j][k]) * (pts[i][k] - pts[j][k])
			}
			sum += math.Sqrt(d)
		}
	}
	return sum / float64(n*(n-1)/2)
}
