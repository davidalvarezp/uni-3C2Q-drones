package geom

import (
	"math"
	"testing"
)

func p(x, y float64) Point { return Point{x, y} }

func TestSegmentsIntersect(t *testing.T) {
	cases := []struct {
		a, b, c, d   Point
		want, proper bool
	}{
		{p(0, 0), p(2, 2), p(0, 2), p(2, 0), true, true},   // cruce en X
		{p(0, 0), p(1, 1), p(2, 2), p(3, 3), false, false}, // alineados sin tocarse
		{p(0, 0), p(2, 2), p(1, 1), p(3, 3), true, false},  // alineados solapados
		{p(0, 0), p(2, 0), p(1, 0), p(1, 5), true, false},  // toque en T
		{p(0, 0), p(1, 0), p(0, 1), p(1, 1), false, false}, // paralelos
		{p(0, 0), p(2, 0), p(2, 0), p(3, 1), true, false},  // comparten extremo
	}
	for i, c := range cases {
		if got := SegmentsIntersect(c.a, c.b, c.c, c.d); got != c.want {
			t.Errorf("caso %d: SegmentsIntersect = %v, quería %v", i, got, c.want)
		}
		if got := SegmentsProperlyIntersect(c.a, c.b, c.c, c.d); got != c.proper {
			t.Errorf("caso %d: SegmentsProperlyIntersect = %v, quería %v", i, got, c.proper)
		}
	}
}

var square = []Point{p(0, 0), p(2, 0), p(2, 2), p(0, 2)}

func TestPointInPolygon(t *testing.T) {
	if !PointInPolygon(p(1, 1), square) {
		t.Error("el centro debería estar dentro")
	}
	if PointInPolygon(p(3, 1), square) {
		t.Error("(3,1) está fuera")
	}
	if PointInPolygon(p(2, 1), square) {
		t.Error("el borde cuenta como fuera")
	}
}

func TestSegmentCrossesPolygon(t *testing.T) {
	cases := []struct {
		a, b Point
		want bool
	}{
		{p(-1, 1), p(3, 1), true},  // atraviesa por el medio
		{p(-1, -1), p(3, 3), true}, // entra y sale justo por dos vértices (diagonal)
		{p(-1, 0), p(3, 0), false}, // va pegado al borde de abajo
		{p(-1, 3), p(3, 3), false}, // pasa por encima
		{p(-1, -1), p(1, 1), true}, // termina dentro
		{p(-1, 2), p(1, 4), false}, // toca solo una esquina por fuera
	}
	for i, c := range cases {
		if got := SegmentCrossesPolygon(c.a, c.b, square); got != c.want {
			t.Errorf("caso %d: %v, quería %v", i, got, c.want)
		}
	}
}

func TestSegmentCircleLength(t *testing.T) {
	// Diámetro horizontal de un círculo de radio 1: dentro quedan 2 km.
	if got := SegmentCircleLength(p(-5, 0), p(5, 0), p(0, 0), 1); math.Abs(got-2) > 1e-9 {
		t.Errorf("diámetro: %v", got)
	}
	// Segmento que empieza en el centro: dentro queda 1 km.
	if got := SegmentCircleLength(p(0, 0), p(5, 0), p(0, 0), 1); math.Abs(got-1) > 1e-9 {
		t.Errorf("radio: %v", got)
	}
	// Segmento que no lo toca.
	if got := SegmentCircleLength(p(0, 3), p(5, 3), p(0, 0), 1); got != 0 {
		t.Errorf("fuera: %v", got)
	}
}

func TestConvexHull(t *testing.T) {
	pts := []Point{p(0, 0), p(1, 1), p(2, 0), p(2, 2), p(0, 2), p(1, 0.5)}
	h := ConvexHull(pts)
	if len(h) != 4 {
		t.Fatalf("la envolvente debería tener 4 vértices, tiene %d: %v", len(h), h)
	}
	for i := range h { // antihorario: siempre gira a la izquierda
		if Cross(h[i], h[(i+1)%4], h[(i+2)%4]) <= 0 {
			t.Error("la envolvente no está en sentido antihorario")
		}
	}
}
