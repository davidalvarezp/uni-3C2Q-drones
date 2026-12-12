# Planificación multiobjetivo de rutas de drones
#
#   make run      -> tests + experimentos completos + gráficas (~16 min)
#   make quick    -> lo mismo con 1 réplica y 5 s de límite al B&B (~1 min)
#   make solve INST=instances/n10.json ALGO=sa   -> resuelve una instancia
#   make instances -> vuelve a generar las 4 instancias (semilla fija)

REPS  ?= 5
LIMIT ?= 60s
OUT   ?= results
INST  ?= instances/n10.json
ALGO  ?= sa
BIN   := bin/drones

.PHONY: run quick test build bench plots solve instances clean

run: test build bench plots

quick:
	$(MAKE) run REPS=1 LIMIT=5s OUT=results_quick

test:
	go test ./...

build:
	go build -o $(BIN) ./cmd/drones

bench: build
	$(BIN) bench -dir instances -reps $(REPS) -limit $(LIMIT) -out $(OUT)

plots:
	python3 scripts/graficas.py $(OUT)

solve: build
	$(BIN) solve -algo $(ALGO) -in $(INST) -limit $(LIMIT)

instances: build
	$(BIN) gen -out instances

clean:
	rm -rf bin results_quick
