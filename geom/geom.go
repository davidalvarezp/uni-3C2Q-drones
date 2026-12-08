// Package geom tiene las primitivas geométricas que usan los tres algoritmos:
// orientación de tres puntos, intersección de segmentos, punto en polígono,
// cruce segmento-polígono, longitud de un segmento dentro de un círculo y
// envolvente convexa. Son los tests del tema 7 (geometría computacional).
//
// Todo trabaja en el plano con float64 y una tolerancia Eps para no fiarse de
// comparaciones exactas con cero.
package geom

import (
	"math"
	"sort"
)

// Eps es la tolerancia que uso para decidir si un valor "es cero".
const Eps = 1e-9

// Point es un punto del plano (en el mapa las unidades son kilómetros).
type Point struct {
	X float64 `json:"x"`
	Y float64 `json:"y"`
}

// Sub devuelve p - q.
func (p Point) Sub(q Point) Point { return Point{p.X - q.X, p.Y - q.Y} }

// Add devuelve p + q.
func (p Point) Add(q Point) Point { return Point{p.X + q.X, p.Y + q.Y} }

// Scale devuelve p multiplicado por k.
func (p Point) Scale(k float64) Point { return Point{p.X * k, p.Y * k} }

// Dot es el producto escalar.
func (p Point) Dot(q Point) float64 { return p.X*q.X + p.Y*q.Y }

// Norm es la longitud del vector.
func (p Point) Norm() float64 { return math.Hypot(p.X, p.Y) }

// Dist es la distancia euclídea entre dos puntos.
func Dist(a, b Point) float64 { return math.Hypot(a.X-b.X, a.Y-b.Y) }

// Cross devuelve el producto vectorial (a-o) x (b-o).
// > 0 si o->a->b gira a la izquierda, < 0 a la derecha y 0 si están alineados.
func Cross(o, a, b Point) float64 {
	return (a.X-o.X)*(b.Y-o.Y) - (a.Y-o.Y)*(b.X-o.X)
}

// Orientation resume Cross en -1, 0 o +1 usando la tolerancia Eps.
func Orientation(o, a, b Point) int {
	c := Cross(o, a, b)
	switch {
	case c > Eps:
		return 1
	case c < -Eps:
		return -1
	}
	return 0
}

// onSegment dice si q (ya alineado con p-r) cae dentro de la caja de p-r.
func onSegment(p, q, r Point) bool {
	return q.X <= math.Max(p.X, r.X)+Eps && q.X >= math.Min(p.X, r.X)-Eps &&
		q.Y <= math.Max(p.Y, r.Y)+Eps && q.Y >= math.Min(p.Y, r.Y)-Eps
}

// SegmentsIntersect es el test clásico del tema 7: dos segmentos p1-p2 y
// q1-q2 se cortan si cada uno separa los extremos del otro, o si hay algún
// caso alineado en el que un extremo cae sobre el otro segmento.
// Cuenta también los toques (un extremo sobre el otro segmento).
func SegmentsIntersect(p1, p2, q1, q2 Point) bool {
	o1 := Orientation(p1, p2, q1)
	o2 := Orientation(p1, p2, q2)
	o3 := Orientation(q1, q2, p1)
	o4 := Orientation(q1, q2, p2)
	if o1 != o2 && o3 != o4 {
		return true
	}
	if o1 == 0 && onSegment(p1, q1, p2) {
		return true
	}
	if o2 == 0 && onSegment(p1, q2, p2) {
		return true
	}
	if o3 == 0 && onSegment(q1, p1, q2) {
		return true
	}
	if o4 == 0 && onSegment(q1, p2, q2) {
		return true
	}
	return false
}

// SegmentsProperlyIntersect solo da true si los segmentos se cruzan en un
// punto interior de los dos (sin contar toques en extremos ni solapes).
// Es la versión que uso para detectar tramos de una ruta que se cruzan.
func SegmentsProperlyIntersect(p1, p2, q1, q2 Point) bool {
	o1 := Orientation(p1, p2, q1)
	o2 := Orientation(p1, p2, q2)
	o3 := Orientation(q1, q2, p1)
	o4 := Orientation(q1, q2, p2)
	return o1*o2 < 0 && o3*o4 < 0
}

// PointInPolygon dice si p está estrictamente dentro del polígono (ray casting:
// lanzo un rayo horizontal hacia la derecha y cuento cuántos lados cruza).
// Los puntos que están justo en el borde cuentan como fuera.
func PointInPolygon(p Point, poly []Point) bool {
	n := len(poly)
	// Primero descarto el borde.
	for i := 0; i < n; i++ {
		a, b := poly[i], poly[(i+1)%n]
		if Orientation(a, b, p) == 0 && onSegment(a, p, b) {
			return false
		}
	}
	inside := false
	for i, j := 0, n-1; i < n; j, i = i, i+1 {
		a, b := poly[i], poly[j]
		if (a.Y > p.Y) != (b.Y > p.Y) {
			xCorte := a.X + (p.Y-a.Y)*(b.X-a.X)/(b.Y-a.Y)
			if p.X < xCorte {
				inside = !inside
			}
		}
	}
	return inside
}

// SegmentCrossesPolygon dice si el segmento a-b pasa por el interior del
// polígono (zona no-fly). Volar pegado al borde está permitido; entrar no.
// Entra si algún extremo está dentro o si corta algún lado por el medio.
func SegmentCrossesPolygon(a, b Point, poly []Point) bool {
	if PointInPolygon(a, poly) || PointInPolygon(b, poly) {
		return true
	}
	n := len(poly)
	for i := 0; i < n; i++ {
		if SegmentsProperlyIntersect(a, b, poly[i], poly[(i+1)%n]) {
			return true
		}
	}
	return false
}

// SegmentCircleLength devuelve cuántos km del segmento a-b quedan dentro del
// círculo de centro c y radio r. Resuelvo |a + t(b-a) - c|^2 = r^2 y me quedo
// con la parte de [t1, t2] que cae en [0, 1].
func SegmentCircleLength(a, b, c Point, r float64) float64 {
	d := b.Sub(a)
	f := a.Sub(c)
	A := d.Dot(d)
	if A < Eps {
		return 0
	}
	B := 2 * f.Dot(d)
	C := f.Dot(f) - r*r
	disc := B*B - 4*A*C
	if disc <= 0 {
		return 0
	}
	sq := math.Sqrt(disc)
	t1 := (-B - sq) / (2 * A)
	t2 := (-B + sq) / (2 * A)
	t1 = math.Max(t1, 0)
	t2 = math.Min(t2, 1)
	if t2 <= t1 {
		return 0
	}
	return (t2 - t1) * math.Sqrt(A)
}

// ConvexHull calcula la envolvente convexa con la cadena monótona de Andrew
// (O(n log n)), en sentido antihorario. La uso para generar los polígonos
// no-fly de las instancias.
func ConvexHull(pts []Point) []Point {
	p := append([]Point(nil), pts...)
	sort.Slice(p, func(i, j int) bool {
		if p[i].X != p[j].X {
			return p[i].X < p[j].X
		}
		return p[i].Y < p[j].Y
	})
	if len(p) < 3 {
		return p
	}
	hull := make([]Point, 0, 2*len(p))
	for _, q := range p { // parte de abajo
		for len(hull) >= 2 && Cross(hull[len(hull)-2], hull[len(hull)-1], q) <= 0 {
			hull = hull[:len(hull)-1]
		}
		hull = append(hull, q)
	}
	lower := len(hull) + 1
	for i := len(p) - 2; i >= 0; i-- { // parte de arriba
		q := p[i]
		for len(hull) >= lower && Cross(hull[len(hull)-2], hull[len(hull)-1], q) <= 0 {
			hull = hull[:len(hull)-1]
		}
		hull = append(hull, q)
	}
	return hull[:len(hull)-1]
}

// Centroid devuelve la media de los vértices (para un polígono convexo cae
// dentro, que es lo único que necesito).
func Centroid(poly []Point) Point {
	var c Point
	for _, p := range poly {
		c = c.Add(p)
	}
	return c.Scale(1 / float64(len(poly)))
}
