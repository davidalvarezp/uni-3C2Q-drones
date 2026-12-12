// Package model define el problema: la instancia (lo que se lee del .json),
// el grafo dirigido con pesos vectoriales <distancia, riesgo, batería>, la
// forma de evaluar una ruta (con las paradas de recarga) y las herramientas
// multiobjetivo (dominancia de Pareto, NSGA-II, hipervolumen, diversidad).
package model

import (
	"encoding/json"
	"fmt"
	"os"

	"github.com/davidalvarezp/uni-3C2Q-drones/geom"
)

// RiskZone es una zona sensible (colegio, hospital...) modelada como círculo.
// Cada km volado dentro suma Weight al riesgo.
type RiskZone struct {
	Name   string     `json:"name"`
	Center geom.Point `json:"center"`
	Radius float64    `json:"radius"`
	Weight float64    `json:"weight"`
}

// Instance es exactamente lo que hay en un archivo instances/*.json.
type Instance struct {
	Name         string         `json:"name"`
	Width        float64        `json:"width"`  // ancho del mapa (km)
	Height       float64        `json:"height"` // alto del mapa (km)
	Hub          geom.Point     `json:"hub"`    // hub central: sale y vuelve aquí
	Destinations []geom.Point   `json:"destinations"`
	Stations     []geom.Point   `json:"stations"` // estaciones de recarga
	NoFly        [][]geom.Point `json:"no_fly"`   // polígonos prohibidos
	RiskZones    []RiskZone     `json:"risk_zones"`
	BaseRisk     float64        `json:"base_risk"` // riesgo por km fuera de zonas
	Wind         geom.Point     `json:"wind"`      // hacia dónde sopla; |wind| = efecto (0..1)
	Battery      float64        `json:"battery"`   // capacidad (en %, normalmente 100)
	ConsPerKm    float64        `json:"consumption_per_km"`
}

// Load lee y valida una instancia.
func Load(path string) (*Instance, error) {
	data, err := os.ReadFile(path)
	if err != nil {
		return nil, err
	}
	var in Instance
	if err := json.Unmarshal(data, &in); err != nil {
		return nil, fmt.Errorf("%s: %w", path, err)
	}
	if err := in.Validate(); err != nil {
		return nil, fmt.Errorf("%s: %w", path, err)
	}
	return &in, nil
}

// Save escribe la instancia en JSON con sangría (para que se pueda leer).
func (in *Instance) Save(path string) error {
	data, err := json.MarshalIndent(in, "", "  ")
	if err != nil {
		return err
	}
	return os.WriteFile(path, data, 0o644)
}

// Validate comprueba lo mínimo para que el problema tenga sentido.
func (in *Instance) Validate() error {
	if len(in.Destinations) == 0 {
		return fmt.Errorf("la instancia no tiene destinos")
	}
	if len(in.Destinations) > 50 {
		return fmt.Errorf("demasiados destinos (máx. 50 por la máscara de bits del B&B)")
	}
	if in.Battery <= 0 || in.ConsPerKm <= 0 {
		return fmt.Errorf("batería y consumo deben ser positivos")
	}
	if in.Wind.Norm() >= 1 {
		return fmt.Errorf("el efecto del viento debe ser < 1")
	}
	for _, poly := range in.NoFly {
		if len(poly) < 3 {
			return fmt.Errorf("polígono no-fly con menos de 3 vértices")
		}
	}
	// Ningún punto importante puede estar dentro de una zona no-fly.
	all := append([]geom.Point{in.Hub}, in.Destinations...)
	all = append(all, in.Stations...)
	for i, p := range all {
		for _, poly := range in.NoFly {
			if geom.PointInPolygon(p, poly) {
				return fmt.Errorf("el nodo %d está dentro de una zona no-fly", i)
			}
		}
	}
	return nil
}
