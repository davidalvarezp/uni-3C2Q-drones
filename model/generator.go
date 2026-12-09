package model

import (
	"fmt"
	"math"
	"math/rand"

	"github.com/davidalvarezp/uni-3C2Q-drones/geom"
)

// Generate crea una instancia aleatoria pero reproducible (semilla fija) de un
// barrio de 10 x 10 km: hub en el centro, 4 estaciones de recarga (una por
// cuadrante), nPolys zonas no-fly convexas, 8 zonas sensibles y viento.
// Si la instancia sale imposible (algún destino no se alcanza con la
// batería) la vuelve a generar con la siguiente semilla.
func Generate(n, nPolys int, seed int64) (*Instance, error) {
	for try := 0; try < 200; try++ {
		in := generateOnce(n, nPolys, seed+int64(try)*1000)
		if in == nil {
			continue
		}
		if err := in.Validate(); err != nil {
			continue
		}
		g, err := Build(in)
		if err != nil {
			continue
		}
		if g.CheckFeasible() != nil {
			continue
		}
		return in, nil
	}
	return nil, fmt.Errorf("no he podido generar una instancia válida con N=%d", n)
}

func generateOnce(n, nPolys int, seed int64) *Instance {
	r := rand.New(rand.NewSource(seed))
	const W, H = 10.0, 10.0
	in := &Instance{
		Name:  fmt.Sprintf("n%d", n),
		Width: W, Height: H,
		Hub:       geom.Point{X: 5, Y: 5},
		BaseRisk:  0.05,
		Battery:   100,
		ConsPerKm: 100.0 / 12.0, // con batería llena vuela unos 12 km sin viento
	}
	// Estaciones: una por cuadrante, con algo de ruido.
	for _, c := range []geom.Point{{X: 2.5, Y: 2.5}, {X: 7.5, Y: 2.5}, {X: 2.5, Y: 7.5}, {X: 7.5, Y: 7.5}} {
		in.Stations = append(in.Stations, geom.Point{X: c.X + r.Float64() - 0.5, Y: c.Y + r.Float64() - 0.5})
	}
	key := append([]geom.Point{in.Hub}, in.Stations...)

	// Zonas no-fly: envolvente convexa de puntos al azar alrededor de un centro.
	// No las dejo pegadas entre sí ni encima del hub o de una estación.
	var centers []geom.Point
	for tries := 0; len(in.NoFly) < nPolys; tries++ {
		if tries > 5000 {
			return nil // no caben: pruebo con otra semilla
		}
		c := geom.Point{X: 1 + 8*r.Float64(), Y: 1 + 8*r.Float64()}
		rad := 0.6 + 0.7*r.Float64()
		ok := true
		for _, k := range key {
			if geom.Dist(c, k) < rad+0.6 {
				ok = false
			}
		}
		for _, o := range centers {
			if geom.Dist(c, o) < 3.2 {
				ok = false
			}
		}
		if !ok {
			continue
		}
		var pts []geom.Point
		for i := 0; i < 9; i++ {
			a := 2 * math.Pi * r.Float64()
			d := rad * (0.5 + 0.5*r.Float64())
			pts = append(pts, geom.Point{X: c.X + d*math.Cos(a), Y: c.Y + d*math.Sin(a)})
		}
		hull := geom.ConvexHull(pts)
		if len(hull) < 3 {
			continue
		}
		in.NoFly = append(in.NoFly, hull)
		centers = append(centers, c)
	}

	// Destinos: puntos al azar fuera de las zonas no-fly (con 300 m de margen)
	// y separados al menos 400 m entre sí.
	for tries := 0; len(in.Destinations) < n; tries++ {
		if tries > 100000 {
			return nil
		}
		p := geom.Point{X: 0.3 + 9.4*r.Float64(), Y: 0.3 + 9.4*r.Float64()}
		ok := true
		for _, poly := range in.NoFly {
			if geom.PointInPolygon(p, poly) || geom.Dist(p, geom.Centroid(poly)) < 1.6 {
				ok = false
			}
		}
		for _, q := range append(key, in.Destinations...) {
			if geom.Dist(p, q) < 0.4 {
				ok = false
			}
		}
		if ok {
			in.Destinations = append(in.Destinations, p)
		}
	}

	// Zonas sensibles (colegios, hospitales, parques...) con distinto peso.
	names := []string{"colegio", "hospital", "parque", "residencia", "mercado", "estadio", "instituto", "plaza"}
	for i := 0; i < 8; i++ {
		in.RiskZones = append(in.RiskZones, RiskZone{
			Name:   names[i],
			Center: geom.Point{X: 0.5 + 9*r.Float64(), Y: 0.5 + 9*r.Float64()},
			Radius: 0.5 + 0.8*r.Float64(),
			Weight: 1 + 2*r.Float64(),
		})
	}
	// Viento: efecto del 25 % en una dirección al azar.
	a := 2 * math.Pi * r.Float64()
	in.Wind = geom.Point{X: 0.25 * math.Cos(a), Y: 0.25 * math.Sin(a)}
	return in
}
