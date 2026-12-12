"""Dibuja las gráficas de la memoria a partir de los CSV de `drones bench`.

Uso: python3 scripts/graficas.py results

Genera en la carpeta de resultados:
  fig1_tiempo.png      tiempo de CPU medio frente a N (escala logarítmica)
  fig2_calidad.png     hipervolumen y diversidad de cada técnica
  fig3_mapa_frontera.png  mapa de una instancia con dos rutas + su frontera
  resumen.csv          medias y desviaciones de todo
"""
import csv
import json
import os
import statistics as st
import sys
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Polygon  # noqa: E402

OUT = sys.argv[1] if len(sys.argv) > 1 else "results"
ALGOS = ["geo", "sa", "bb"]
NAME = {"geo": "Geométrico", "sa": "Recocido simulado", "bb": "Branch & Bound"}
COLOR = {"geo": "#257de0", "sa": "#f47230", "bb": "#00b894"}
MARK = {"geo": "o", "sa": "s", "bb": "^"}
GRIS, TEXTO = "#c8c8c8", "#333333"

plt.rcParams.update({
    "font.size": 10, "axes.edgecolor": GRIS, "axes.labelcolor": TEXTO,
    "xtick.color": TEXTO, "ytick.color": TEXTO, "axes.spines.top": False,
    "axes.spines.right": False, "axes.grid": True, "grid.color": "#ececec",
    "grid.linewidth": 0.8, "legend.frameon": False,
})


def read(name):
    with open(os.path.join(OUT, name), newline="") as f:
        return list(csv.DictReader(f))


runs, mets = read("runs.csv"), read("metricas.csv")
Ns = sorted({int(r["n"]) for r in runs})

# ---------- resumen (medias y desviaciones) ----------
agg = defaultdict(lambda: defaultdict(list))
for r in runs:
    k = (int(r["n"]), r["algo"])
    agg[k]["cpu"].append(float(r["cpu_ms"]))
    agg[k]["wall"].append(float(r["wall_ms"]))
    agg[k]["peak"].append(float(r["peak_rss_kb"]))
    agg[k]["extra"].append(float(r["peak_rss_kb"]) - float(r["rss_before_kb"]))
    agg[k]["complete"].append(r["complete"] == "true")
    agg[k]["nodes"].append(float(r["nodes"]))
for m in mets:
    k = (int(m["n"]), m["algo"])
    agg[k]["hv"].append(float(m["hv"]))
    agg[k]["div"].append(float(m["diversity"]))
    agg[k]["size"].append(float(m["front_size"]))


def mean(k, f):
    return st.mean(agg[k][f])


def sd(k, f):
    v = agg[k][f]
    return st.stdev(v) if len(v) > 1 else 0.0


with open(os.path.join(OUT, "resumen.csv"), "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["n", "algo", "cpu_ms_media", "cpu_ms_sd", "pico_kb", "extra_kb", "completo",
                "nodos", "hv_media", "hv_sd", "div_media", "div_sd", "tam_media", "tam_sd"])
    for n in Ns:
        for a in ALGOS:
            k = (n, a)
            w.writerow([n, a, f"{mean(k, 'cpu'):.2f}", f"{sd(k, 'cpu'):.2f}", f"{mean(k, 'peak'):.0f}",
                        f"{mean(k, 'extra'):.0f}", all(agg[k]["complete"]), f"{mean(k, 'nodes'):.0f}",
                        f"{mean(k, 'hv'):.4f}", f"{sd(k, 'hv'):.4f}", f"{mean(k, 'div'):.4f}",
                        f"{sd(k, 'div'):.4f}", f"{mean(k, 'size'):.1f}", f"{sd(k, 'size'):.1f}"])

# ---------- figura 1: tiempo vs N ----------
fig, ax = plt.subplots(figsize=(6.2, 3.1))
for a in ALGOS:
    ys = [mean((n, a), "cpu") for n in Ns]
    ax.plot(Ns, ys, color=COLOR[a], marker=MARK[a], lw=2, ms=7, label=NAME[a])
    if a == "bb":  # los que llegan al límite, con marcador hueco
        for n, y in zip(Ns, ys):
            if not all(agg[(n, a)]["complete"]):
                ax.plot([n], [y], marker=MARK[a], ms=11, mfc="white", mec=COLOR[a], mew=2)
                ax.annotate("límite", (n, y), textcoords="offset points", xytext=(0, 9),
                            ha="center", fontsize=8, color=TEXTO)
ax.set_yscale("log")
ax.set_xticks(Ns)
ax.set_xlabel("N (destinos)")
ax.set_ylabel("tiempo de CPU medio (ms, log)")
ax.legend(loc="center right", fontsize=9)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig1_tiempo.png"), dpi=200)
plt.close(fig)

# ---------- figura 2: hipervolumen y diversidad ----------
fig, axes = plt.subplots(1, 2, figsize=(7.4, 2.9))
width = 0.26
for ax, field, title in [(axes[0], "hv", "Hipervolumen (más es mejor)"),
                         (axes[1], "div", "Diversidad: distancia media")]:
    for i, a in enumerate(ALGOS):
        xs = [j + (i - 1) * width for j in range(len(Ns))]
        ys = [mean((n, a), field) for n in Ns]
        es = [sd((n, a), field) for n in Ns]
        ax.bar(xs, ys, width - 0.03, color=COLOR[a], label=NAME[a],
               yerr=es if any(es) else None, capsize=2, error_kw={"lw": 1, "ecolor": TEXTO})
    ax.set_xticks(range(len(Ns)))
    ax.set_xticklabels([f"N={n}" for n in Ns])
    ax.set_title(title, fontsize=10, color=TEXTO)
    ax.grid(axis="x", visible=False)
axes[0].set_ylim(0, 1.40)
axes[0].axhline(1.331, color=GRIS, lw=1, ls="--")
h, l = axes[0].get_legend_handles_labels()
fig.legend(h, l, loc="lower center", ncol=3, fontsize=8.5)
fig.tight_layout(rect=(0, 0.08, 1, 1))
fig.savefig(os.path.join(OUT, "fig2_calidad.png"), dpi=200)
plt.close(fig)

# ---------- figura 3: mapa + frontera de una instancia ----------
inst_name = "n15"
with open(os.path.join(OUT, f"rutas_{inst_name}.json")) as f:
    rd = json.load(f)
inst = rd["instance"]
fig, (axm, axf) = plt.subplots(1, 2, figsize=(7.6, 3.6), gridspec_kw={"width_ratios": [1, 1.15]})
for z in inst["risk_zones"]:
    axm.add_patch(Circle((z["center"]["x"], z["center"]["y"]), z["radius"],
                         color="#f2a600", alpha=0.12 + 0.08 * z["weight"], lw=0))
for poly in inst["no_fly"]:
    axm.add_patch(Polygon([(p["x"], p["y"]) for p in poly], closed=True,
                          fc="#d9d9d9", ec="#7a7a7a", hatch="///", lw=1))
for rt, col, ls in zip(rd["routes"], ["#257de0", "#e24d8b"], ["-", "--"]):
    xs = [p["x"] for p in rt["line"]]
    ys = [p["y"] for p in rt["line"]]
    o = rt["obj"]
    axm.plot(xs, ys, color=col, lw=1.6, ls=ls,
             label=f"{rt['label']}: {o[0]:.1f} km, riesgo {o[1]:.1f}, {int(o[2])} rec.")
d = inst["destinations"]
axm.scatter([p["x"] for p in d], [p["y"] for p in d], s=16, c=TEXTO, zorder=5, label="destinos")
s = inst["stations"]
axm.scatter([p["x"] for p in s], [p["y"] for p in s], s=55, marker="P", c="#008a17", zorder=5,
            label="recarga")
axm.scatter([inst["hub"]["x"]], [inst["hub"]["y"]], s=90, marker="*", c="black", zorder=6, label="hub")
axm.set_xlim(0, inst["width"])
axm.set_ylim(0, inst["height"])
axm.set_aspect("equal")
axm.grid(False)
axm.set_xlabel("km")
axm.legend(loc="upper center", bbox_to_anchor=(0.5, -0.2), fontsize=7, ncol=2)

# Frontera: color = algoritmo, forma = número de recargas.
rec_mark = {2: "o", 3: "s", 4: "D", 5: "v", 1: "^", 0: "*"}
seen_rec = set()
for a, size in [("bb", 60), ("sa", 28), ("geo", 70)]:
    with open(os.path.join(OUT, "fronts", f"{inst_name}_{a}_1.json")) as f:
        fr = json.load(f)
    for sol in fr:
        k = int(sol["obj"][2])
        seen_rec.add(k)
        axf.scatter(sol["obj"][0], sol["obj"][1], s=size, marker=rec_mark.get(k, "x"),
                    facecolors="none" if a == "bb" else COLOR[a],
                    edgecolors=COLOR[a], linewidths=1.6 if a == "bb" else 0.5, zorder=3 if a != "bb" else 2)
for a in ["geo", "sa", "bb"]:
    axf.scatter([], [], s=40, marker="o", facecolors="none" if a == "bb" else COLOR[a],
                edgecolors=COLOR[a], linewidths=1.6, label=NAME[a])
for k in sorted(seen_rec):
    axf.scatter([], [], s=40, marker=rec_mark.get(k, "x"), c=GRIS, label=f"{k} recargas")
axf.set_xlabel("distancia (km)")
axf.set_ylabel("riesgo acumulado")
axf.legend(fontsize=7.5, loc="upper right")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig3_mapa_frontera.png"), dpi=200, bbox_inches="tight")
plt.close(fig)
print("gráficas y resumen.csv en", OUT)
