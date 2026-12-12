# Planificación multiobjetivo de rutas de drones en entornos urbanos

Actividad 2 de Diseño Avanzado de Algoritmos (3.º, 2.º cuatrimestre).
Autor: David Álvarez Pampillón.

Un dron sale del hub, tiene que pasar una vez por cada punto de entrega y volver,
sin entrar en zonas no-fly. Se minimizan a la vez tres cosas: **distancia**,
**riesgo** (km volados sobre zonas sensibles) y **paradas de recarga**. El
proyecto lo resuelve de tres formas y las compara.

| Carpeta | Enfoque |
|---|---|
| `exact_bb/` | Branch & Bound multiobjetivo con cota del problema de asignación (húngaro), dominancia de etiquetas y archivo inicial del heurístico |
| `geo_heuristic/` | Heurístico geométrico: barrido angular alrededor del hub + eliminación de cruces con test de intersección de segmentos |
| `metaheuristic/` | Recocido simulado multiobjetivo (varios vectores de pesos) con archivo de Pareto recortado con la crowding distance de NSGA-II |
| `geom/` | Geometría del tema 7: orientación, intersección de segmentos, punto en polígono, segmento-círculo, envolvente convexa |
| `model/` | Instancias JSON, grafo de visibilidad, regla de recargas, dominancia, NSGA-II, hipervolumen y diversidad |
| `cmd/drones/` | Programa principal (`gen`, `solve`, `bench`) |
| `scripts/graficas.py` | Gráficas a partir de los CSV |
| `instances/` | Dataset: 4 instancias (N = 10, 15, 20, 25) |
| `results/` | CSV, fronteras y gráficas de la ejecución de la memoria |

## Requisitos

- Go 1.21 o superior (sin dependencias externas).
- Python 3 con matplotlib (solo para las gráficas): `pip install -r requirements.txt`.
- Linux o macOS (la medida de memoria usa `/proc/self/status` en Linux y `getrusage` en macOS).

## Cómo ejecutarlo

```bash
git clone https://github.com/davidalvarezp/uni-3C2Q-drones.git
cd uni-3C2Q-drones
make run        # tests + experimentos completos + gráficas (~16 min)
make quick      # comprobación rápida: 1 réplica y 5 s de límite al B&B (~1 min)
```

Casi todo el tiempo de `make run` es el Branch & Bound, que tiene un límite de
60 s por ejecución y se repite 5 veces por instancia. Se puede cambiar:
`make run REPS=3 LIMIT=30s`.

Resolver una sola instancia (escribe la frontera en JSON por la salida estándar):

```bash
make solve INST=instances/n15.json ALGO=sa     # ALGO = geo | sa | bb
./bin/drones solve -algo bb -in instances/n10.json -limit 60s -out frontera.json
```

## Formato de las instancias

```json
{
  "name": "n10", "width": 10, "height": 10,
  "hub": {"x": 5, "y": 5},
  "destinations": [{"x": 1.2, "y": 3.4}, ...],
  "stations": [{"x": 2.5, "y": 2.5}, ...],
  "no_fly": [[{"x": 3, "y": 3}, {"x": 4, "y": 3}, {"x": 3.5, "y": 4}], ...],
  "risk_zones": [{"name": "colegio", "center": {"x": 6, "y": 2}, "radius": 0.8, "weight": 2.1}, ...],
  "base_risk": 0.05,
  "wind": {"x": 0.2, "y": -0.15},
  "battery": 100,
  "consumption_per_km": 8.33
}
```

Unidades: km. El viento es un vector de módulo < 1: volar en su dirección gasta
`(1 - |viento|)` veces menos y en contra `(1 + |viento|)` veces más, por eso el
grafo es dirigido. `make instances` regenera las cuatro instancias (semilla fija).

## Salidas de `make run`

- `results/runs.csv`: una fila por ejecución (tiempo de CPU, tiempo real, memoria pico, tamaño de la frontera, si el B&B terminó).
- `results/metricas.csv`: hipervolumen y diversidad de cada ejecución.
- `results/resumen.csv`: medias y desviaciones.
- `results/fronts/*.json`: las fronteras de Pareto con las rutas.
- `results/fig1_tiempo.png`, `fig2_calidad.png`, `fig3_mapa_frontera.png`.

## Tests

`go test ./...` comprueba, entre otras cosas: los tests geométricos con casos
límite, que ningún camino entra en una zona no-fly, que el B&B da exactamente la
misma frontera que la fuerza bruta en instancias pequeñas, que la cota nunca
supera el coste real, y que todas las rutas que devuelve cada algoritmo son
válidas y valen lo que dicen.
