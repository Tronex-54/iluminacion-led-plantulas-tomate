#!/usr/bin/env python3
"""
Analisis de la calibracion del AS7343 (proyecto PlatformIO calibracion, tesis de Valentina Cardenas).

Dos usos.

    python analisis_calibracion.py k
        Calcula una vez los factores lux por umol m-2 s-1 del rojo y del azul con las tablas CIE oficiales
        (V(lambda) de 1924 y observador de 2 grados de 1931, carpeta cie/). Cada LED se modela con un espectro
        gaussiano cuyo pico se busca para que la longitud de onda dominante sea la de la hoja de datos (blanco de
        referencia E). El caso central da el valor principal y los extremos de la hoja de datos dan la banda.
        Deja k_factores.csv junto a este archivo. Los valores se copian a K_ROJO y K_AZUL en src/main.cpp.

    python analisis_calibracion.py <log1> [<log2> ...]
        Lee uno o varios logs del monitor (filtro log2file), en orden, y deja junto al ultimo una carpeta con
        los CSV por tipo de fila, los ajustes recalculados, la comparacion con los de la ESP32, las tablas y las
        figuras para la tesis. Si un punto se midio varias veces vale la ultima medicion aceptada.

Solo usa numpy y matplotlib.
"""
import csv
import os
import sys

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
CIE = os.path.join(AQUI, "cie")

# Supuestos del calculo de k. Longitud de onda dominante de la hoja de datos WorldSemi y ancho a media altura
DOM_ROJO = (620.0, 625.0, 630.0)     # minimo, central, maximo (nm)
DOM_AZUL = (465.0, 471.0, 475.0)
FWHM_ROJO = (13.0, 19.0, 25.0)
FWHM_AZUL = (20.0, 26.0, 32.0)
DOM_V6 = (621.0, 471.0)              # valores tipicos de la hoja V6

BANDA = 0.10                          # banda de las corridas sin fila LAZO_CONF. Si el log la trae, se usa esa
VENTANA_EE = 30.0
TOL_REL = 1e-3                        # coincidencia entre la ESP32 y este calculo
TOL_ABS = 1e-3
DIST_HOJA_MM, PROF_EMISOR_MM = 30.0, 0.8


# ----------------------------------------------------------------- factores k
def cargar_cie():
    v = np.loadtxt(os.path.join(CIE, "CIE_sle_photopic.csv"), delimiter=",")
    x = np.loadtxt(os.path.join(CIE, "CIE_xyz_1931_2deg.csv"), delimiter=",")
    lf = np.arange(360.0, 830.0 + 1e-9, 0.01)
    V = np.interp(lf, v[:, 0], v[:, 1])
    X, Y, Z = (np.interp(lf, x[:, 0], x[:, i]) for i in (1, 2, 3))
    return lf, V, X, Y, Z


class Espectro:
    H, C, NA = 6.62607015e-34, 299792458.0, 6.02214076e23

    def __init__(self):
        self.l, self.V, self.X, self.Y, self.Z = cargar_cie()
        s = self.X + self.Y + self.Z
        self.ang = np.arctan2(self.Y / s - 1 / 3, self.X / s - 1 / 3)
        self.zona = (self.l > 440) & (self.l < 700)

    def gauss(self, pico, fwhm):
        return np.exp(-4 * np.log(2) * (self.l - pico) ** 2 / fwhm ** 2)

    def dominante(self, S):
        X, Y, Z = (S * self.X).sum(), (S * self.Y).sum(), (S * self.Z).sum()
        a = np.arctan2(Y / (X + Y + Z) - 1 / 3, X / (X + Y + Z) - 1 / 3)
        d = np.abs(np.angle(np.exp(1j * (self.ang[self.zona] - a))))
        return float(self.l[self.zona][np.argmin(d)])

    def pico_para(self, dom, fwhm):
        a, b = dom - 25, dom + 25
        for _ in range(40):
            m = (a + b) / 2
            if self.dominante(self.gauss(m, fwhm)) < dom:
                a = m
            else:
                b = m
        return (a + b) / 2

    def k(self, S):
        lux = 683.0 * (self.V * S).sum()
        umol = (S * self.l * 1e-9 / (self.H * self.C)).sum() / self.NA * 1e6
        return lux / umol


def calcular_k():
    e = Espectro()
    filas = []
    for color, doms, fwhms in (("rojo", DOM_ROJO, FWHM_ROJO), ("azul", DOM_AZUL, FWHM_AZUL)):
        for d in sorted(set(doms + ((DOM_V6[0],) if color == "rojo" else ()))):
            for f in fwhms:
                p = e.pico_para(d, f)
                filas.append([color, d, f, round(p, 2), round(e.k(e.gauss(p, f)), 3)])
    ruta = os.path.join(AQUI, "k_factores.csv")
    guardar(ruta, ["color", "dominante_nm", "fwhm_nm", "pico_nm", "k_lux_por_umol"], filas)
    res = {}
    for color, doms, fwhms in (("rojo", DOM_ROJO, FWHM_ROJO), ("azul", DOM_AZUL, FWHM_AZUL)):
        ks = [r[4] for r in filas if r[0] == color and doms[0] <= r[1] <= doms[2]]
        central = [r[4] for r in filas if r[0] == color and r[1] == doms[1] and r[2] == fwhms[1]][0]
        res[color] = (central, min(ks), max(ks))
        print(f"K_{color.upper()} central {central:.2f}, banda {min(ks):.2f} a {max(ks):.2f} lux por umol m-2 s-1")
    v6 = [r[4] for r in filas if r[0] == "rojo" and r[1] == DOM_V6[0] and r[2] == FWHM_ROJO[1]][0]
    print(f"Rojo con la dominante tipica V6 ({DOM_V6[0]:.0f} nm), {v6:.2f}")
    print("Tabla completa en", ruta)
    return res


# ----------------------------------------------------------------- lectura del log
def leer_logs(rutas):
    filas, cols = {}, {}
    for ruta in rutas:
        with open(ruta, encoding="utf-8", errors="replace") as f:
            for linea in f:
                linea = linea.strip()
                if linea.startswith("# COLS_"):   # el firmware de operacion marca su encabezado como comentario
                    linea = linea[2:]
                if not linea or linea.startswith("#"):
                    continue
                partes = linea.split(",")
                if partes[0].startswith("COLS_"):
                    tipo = partes[0][5:]
                    cols[tipo] = partes[1:]
                    if tipo != "DATO":
                        filas.pop(tipo, None)   # una fase repetida reemplaza a la anterior. Los puntos se acumulan
                elif partes[0].isupper() and len(partes) > 1 and partes[0].replace("_", "").isalnum():
                    filas.setdefault(partes[0], []).append(partes[1:])
    return filas, cols


def guardar(ruta, encabezado, filas):
    with open(ruta, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        if encabezado:
            w.writerow(encabezado)
        w.writerows(filas)


def como_dict(filas, cols):
    return [dict(zip(cols, r)) for r in filas]


# ----------------------------------------------------------------- ajustes (mismas formulas que la ESP32)
def tcrit(df):
    return 1.96 + 2.4 / df if df > 0 else 99.0


def ajustar(x, y, forma):
    x, y = np.asarray(x, float), np.asarray(y, float)
    n = len(x)
    a = b = c = 0.0
    if forma == 0:
        A = np.vstack([x, np.ones(n)]).T
        a, b = np.linalg.lstsq(A, y, rcond=None)[0]
    elif forma == 1:
        a = float((x * y).sum() / (x * x).sum())
    else:
        c, a, b = np.polyfit(x, y, 2)
    yh = c * x * x + a * x + b
    e = y - yh
    rp = 100 * e / y
    r = {"n": n, "a": a, "b": b, "c": c, "R2": 1 - (e ** 2).sum() / ((y - y.mean()) ** 2).sum(),
         "RMSE": float(np.sqrt((e ** 2).mean())), "res_max_pct": float(np.abs(rp).max()),
         "res_rms_pct": float(np.sqrt((rp ** 2).mean())), "t_intercepto": 0.0}
    if forma == 0 and n > 2:
        s2 = (e ** 2).sum() / (n - 2)
        sxx = ((x - x.mean()) ** 2).sum()
        se = np.sqrt(s2 * (1 / n + x.mean() ** 2 / sxx))
        r["t_intercepto"] = b / se if se > 0 else 0.0
    return r


FORMAS = ("lineal", "origen", "cuadratico")


# ----------------------------------------------------------------- analisis de la sesion
def puntos_aceptados(dato, cols):
    """Ultima medicion aceptada de cada punto, por (fase, k)."""
    ult = {}
    for d in como_dict(dato, cols):
        if d["estado"] == "OK":
            ult[(d["fase"], int(d["k"]))] = d
    return ult


def analizar(filas, cols, salida):
    reporte = []

    def rep(*a):
        txt = " ".join(str(v) for v in a)
        print(txt)
        reporte.append(txt)

    if "CONST_ENTRADA" not in filas:
        rep("No hay fila CONST_ENTRADA. Corre la fase H antes de analizar los ajustes.")
        return reporte
    ce = filas["CONST_ENTRADA"][-1]
    ent = {ce[i]: float(ce[i + 1]) for i in range(0, len(ce) - 1, 2)}
    KR, KB = ent["K_ROJO"], ent["K_AZUL"]
    fF, l0F, fG, l0G = ent["f_geo_F"], ent["lux0_F"], ent["f_geo_G"], ent["lux0_G"]
    if os.path.exists(os.path.join(CIE, "CIE_sle_photopic.csv")):
        e = Espectro()
        kr = e.k(e.gauss(e.pico_para(DOM_ROJO[1], FWHM_ROJO[1]), FWHM_ROJO[1]))
        kb = e.k(e.gauss(e.pico_para(DOM_AZUL[1], FWHM_AZUL[1]), FWHM_AZUL[1]))
        rep(f"k en la ESP32 {KR:.3f} y {KB:.3f}. k calculados aqui {kr:.3f} y {kb:.3f}.",
            "Coinciden." if abs(kr / KR - 1) < 5e-3 and abs(kb / KB - 1) < 5e-3 else "NO coinciden, revisa K_ROJO y K_AZUL.")
    for g in filas.get("GEO", []):
        z, z0, l0, f = map(float, g)
        f2 = ((z + z0) / (DIST_HOJA_MM + PROF_EMISOR_MM)) ** 2 if z0 else 1.0
        if abs(f2 / f - 1) > TOL_REL:
            rep(f"Factor geometrico distinto en GEO {g}. Aqui {f2:.5f}.")

    ok = puntos_aceptados(filas.get("DATO", []), cols["DATO"])
    F = {k: d for (fase, k), d in ok.items() if fase == "F"}
    G = {k: d for (fase, k), d in ok.items() if fase == "G"}
    C = {k: d for (fase, k), d in ok.items() if fase == "CTRL"}

    def L(d, f, l0):
        return (float(d["lux"]) - l0) * f

    por_cfg = {"MEZCLA": [], "ROJO": [], "AZUL": []}
    for k in sorted(F):
        d = F[k]
        por_cfg[d["config"]].append((float(d["S"]), L(d, fF, l0F), d))
    calc = []
    for cfg in ("ROJO", "AZUL", "MEZCLA"):
        x = [p[0] for p in por_cfg[cfg]]
        y = [p[1] for p in por_cfg[cfg]]
        if len(x) >= 2:
            for fo in (0, 1):
                calc.append(("LUX_" + cfg, FORMAS[fo], ajustar(x, y, fo), np.array(x)))
    # Ternas (mezcla, rojo, azul) de cada visita. En el k de la fase F (1 a N) la terna empieza en k con (k-1) % 3 == 0
    ternas = []
    for k in sorted(F):
        if (k - 1) % 3 == 0 and k + 1 in F and k + 2 in F:
            m, r, b = F[k], F[k + 1], F[k + 2]
            Lm, Lr, Lb = L(m, fF, l0F), L(r, fF, l0F), L(b, fF, l0F)
            fr = Lr / (Lr + Lb)
            ternas.append({"rep": int(m["rep"]), "dir": int(m["dir"]), "nivel": int(m["nivel"]), "Lm": Lm, "Lr": Lr, "Lb": Lb,
                           "Sm": float(m["S"]), "Ss": float(r["S"]) + float(b["S"]), "fr": fr,
                           "Pm": Lm * (fr / KR + (1 - fr) / KB), "Pc": Lr / KR + Lb / KB})
    if len(ternas) < 3:
        rep("Faltan ternas completas de la fase F.")
        return reporte
    t = {c: np.array([v[c] for v in ternas]) for c in ternas[0]}
    afr = ajustar(t["nivel"], t["fr"], 0)
    mod = {}
    for nombre, xs, ys in (("PPFD_MEZCLA", t["Sm"], t["Pm"]), ("PPFD_COLORES", t["Ss"], t["Pc"])):
        for fo in (0, 1, 2):
            mod[(nombre, fo)] = ajustar(xs, ys, fo)
            calc.append((nombre, FORMAS[fo], mod[(nombre, fo)], xs))
    guardar(os.path.join(salida, "ajustes_python.csv"),
            ["dominio", "forma", "n", "a", "b", "c", "R2", "RMSE", "res_max_pct", "res_rms_pct", "t_intercepto"],
            [[d, f, r["n"]] + [f"{r[c]:.6g}" for c in ("a", "b", "c", "R2", "RMSE", "res_max_pct", "res_rms_pct", "t_intercepto")]
             for d, f, r, _ in calc])
    # Comparacion con la ESP32. Se comparan las predicciones de cada ajuste en sus mismos puntos, R2 y RMSE
    esp = {(r[0], r[1]): r for r in filas.get("AJUSTE", [])}
    malos = 0
    for d, f, r, x in calc:
        if (d, f) not in esp:
            rep(f"La ESP32 no reporto {d} {f}.")
            malos += 1
            continue
        a_, b_, c_, r2, rmse = (float(v) for v in esp[(d, f)][3:8])
        pe = c_ * x * x + a_ * x + b_
        pp = r["c"] * x * x + r["a"] * x + r["b"]
        dif = float(np.max(np.abs(pe - pp) / np.abs(pp)))
        if dif > TOL_REL or abs(r2 - r["R2"]) > 1e-4 or abs(rmse - r["RMSE"]) > TOL_REL * r["RMSE"] + 1e-3:
            rep(f"Diferencia en {d} {f}. Prediccion {100 * dif:.3f} %, R2 {r2:.6f} contra {r['R2']:.6f}, RMSE {rmse:.4g} contra {r['RMSE']:.4g}.")
            malos += 1
    rep("Los ajustes de la ESP32 y los de Python coinciden." if malos == 0 else f"{malos} diferencias entre la ESP32 y Python.")
    # Validacion de los dos modelos en sus tres formas. Se elige la de menor error RMS, igual que la ESP32
    nombres = ("PPFD_MEZCLA", "PPFD_COLORES")
    val, errs = [], {(n, fo): [] for n in nombres for fo in (0, 1, 2)}
    for k in sorted(G):
        d = G[k]
        b = int(d["nivel"])
        S = float(d["S"])
        Lm = L(d, fG, l0G)
        fr = afr["a"] * b + afr["b"]
        Pref = Lm * (fr / KR + (1 - fr) / KB)
        fila = [b, S, round(Lm, 1), round(Pref, 3)]
        for n in nombres:
            for fo in (0, 1, 2):
                r = mod[(n, fo)]
                pred = r["c"] * S * S + r["a"] * S + r["b"]
                e_ = 100 * (pred - Pref) / Pref
                errs[(n, fo)].append(e_)
                fila += [round(pred, 3), round(e_, 2)]
        val.append(fila)
    guardar(os.path.join(salida, "validacion.csv"), ["brillo", "S", "lux", "PPFD_ref"] +
            [f"{c}_{n}_{FORMAS[fo]}" for n in nombres for fo in (0, 1, 2) for c in ("PPFD", "err_pct")], val)
    forma = {n: (0 if abs(mod[("PPFD_MEZCLA", 0)]["t_intercepto"]) > tcrit(len(ternas) - 2) else 1) for n in nombres}
    elegido = "PPFD_MEZCLA"
    if val:
        rms = {kf: float(np.sqrt(np.mean(np.square(v)))) for kf, v in errs.items()}
        for (n, fo), v in errs.items():
            rep(f"Validacion {n} {FORMAS[fo]}. Error maximo {np.abs(v).max():.2f} %, RMS {rms[(n, fo)]:.2f} %.")
        elegido, fo = min(rms, key=rms.get)
        forma[elegido] = fo
    rep(f"Modelo elegido {elegido} {FORMAS[forma[elegido]]}.")
    if "CONST" in filas:
        c = filas["CONST"][-1]
        d_ = {c[i]: c[i + 1] for i in range(0, len(c) - 1, 2)}
        rep(f"Constantes de la ESP32 para Luz. PPFD_A = {d_.get('PPFD_A')}, PPFD_B = {d_.get('PPFD_B')}, PPFD_C = {d_.get('PPFD_C', '0')} "
            f"({d_.get('modelo')}, {d_.get('forma')}).")
    # Tablas para la tesis
    guardar(os.path.join(salida, "tabla_ternas.csv"),
            ["rep", "dir", "nivel", "lux_mezcla", "lux_rojo", "lux_azul", "S_mezcla", "S_rojo_mas_azul", "f_rojo", "PPFD_mezcla", "PPFD_colores"],
            [[v["rep"], v["dir"], v["nivel"], f"{v['Lm']:.1f}", f"{v['Lr']:.1f}", f"{v['Lb']:.1f}", f"{v['Sm']:.1f}", f"{v['Ss']:.1f}",
              f"{v['fr']:.4f}", f"{v['Pm']:.2f}", f"{v['Pc']:.2f}"] for v in ternas])
    figuras(filas, cols, por_cfg, t, mod, forma, val, salida, elegido)
    return reporte


# ----------------------------------------------------------------- lazo
def metricas_lazo(lazo, cols, BANDA=BANDA):
    d = como_dict(lazo, cols)
    tramos = []
    for r in d:
        if not tramos or tramos[-1]["nombre"] != r["tramo"]:
            tramos.append({"nombre": r["tramo"], "ref": float(r["setpoint"]), "t": [], "p": []})
        tramos[-1]["t"].append(float(r["t_s"]))
        tramos[-1]["p"].append(float(r["ppfd"]))
    salida, ant = [], None
    for tr in tramos:
        t, p, ref = np.array(tr["t"]), np.array(tr["p"]), tr["ref"]
        fuera = np.where(np.abs(ref - p) > BANDA * ref)[0]
        k = fuera[-1] + 1 if len(fuera) else 0
        estab = t[k] - t[0] if k < len(t) else float("nan")
        ee = float(np.mean((ref - p[t >= t[-1] - VENTANA_EE]) / ref * 100))
        sobre = ""
        if ant is not None and ref != ant:
            cruce = (p - ref) if ref > ant else (ref - p)
            sobre = f"{max(0.0, float(cruce.max())) / abs(ref - ant) * 100:.1f}"
        salida.append([tr["nombre"], f"{ref:.0f}", "" if ant is None else f"{ant:.0f}", f"{t[-1] - t[0] + 1:.0f}",
                       "" if np.isnan(estab) else f"{estab:.1f}", f"{ee:.2f}", sobre,
                       f"{float(np.max(np.abs(p - ref)) / ref * 100):.2f}"])
        ant = ref
    return salida


# ----------------------------------------------------------------- figuras
def figuras(filas, cols, por_cfg, t, mod, forma, val, salida, elegido="PPFD_MEZCLA"):
    BANDA = banda_log(filas)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9})
    colores = {"ROJO": "#c0392b", "AZUL": "#2c5fa8", "MEZCLA": "#7d3c98"}
    if "CAL" in filas:
        c = np.array([[float(r[0]), float(r[1])] for r in filas["CAL"]])
        fig, ax = plt.subplots(figsize=(6.5, 3.2), dpi=200)
        ax.plot(c[:, 0] / 60, 100 * (c[:, 1] / c[-1, 1] - 1), color="#1a1a1a", lw=1)
        ax.set_xlabel("Tiempo (min)")
        ax.set_ylabel("Señal respecto al valor final (%)")
        ax.grid(alpha=0.25)
        fig.tight_layout()
        fig.savefig(os.path.join(salida, "calentamiento.png"))
        plt.close(fig)
    if "Z0P" in filas:
        z = np.array([[float(r[0]), float(r[2])] for r in filas["Z0P"] if float(r[2]) > 0])
        fig, ax = plt.subplots(figsize=(5, 3.2), dpi=200)
        y = 1 / np.sqrt(z[:, 1])
        m, b = np.polyfit(z[:, 0], y, 1)
        xx = np.linspace(min(-b / m, z[:, 0].min()) - 2, z[:, 0].max() + 2, 50)
        ax.plot(z[:, 0], y, "o", color="#1a1a1a", ms=4)
        ax.plot(xx, m * xx + b, color="#7d3c98", lw=1)
        ax.axhline(0, color="#999", lw=0.6)
        ax.set_xlabel("Distancia a la ventanita del luxómetro (mm)")
        ax.set_ylabel("1/√E (lux$^{-1/2}$)")
        ax.grid(alpha=0.25)
        fig.tight_layout()
        fig.savefig(os.path.join(salida, "plano_efectivo.png"))
        plt.close(fig)
    fig, ax = plt.subplots(figsize=(6.5, 3.8), dpi=200)
    for cfg, pts in por_cfg.items():
        if pts:
            x = np.array([p[0] for p in pts])
            y = np.array([p[1] for p in pts])
            ax.plot(x, y, "o", ms=3, color=colores[cfg], label=cfg.capitalize())
            a, b = np.polyfit(x, y, 1)
            xx = np.linspace(0, x.max() * 1.05, 20)
            ax.plot(xx, a * xx + b, color=colores[cfg], lw=0.8)
    ax.set_xlabel("Suma de canales PAR (cuentas a 512X)")
    ax.set_ylabel("Iluminancia en el plano de la hoja (lux)")
    ax.legend(frameon=False)
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(os.path.join(salida, "curvas_lux.png"))
    plt.close(fig)
    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(6.5, 5.2), dpi=200, sharex=True, gridspec_kw={"height_ratios": [3, 1.3]})
    r = mod[("PPFD_MEZCLA", forma["PPFD_MEZCLA"] if elegido == "PPFD_MEZCLA" else 0)]
    ax.plot(t["Sm"], t["Pm"], "o", ms=3, color=colores["MEZCLA"], label="Calibración")
    if val:
        ax.plot([v[1] for v in val], [v[3] for v in val], "s", ms=5, mfc="none", color="#1a1a1a", label="Validación")
    xx = np.linspace(0, t["Sm"].max() * 1.05, 20)
    ax.plot(xx, r["c"] * xx * xx + r["a"] * xx + r["b"], color="#1a1a1a", lw=0.8)
    ax.set_ylabel("PPFD (µmol m⁻² s⁻¹)")
    ax.legend(frameon=False)
    ax.grid(alpha=0.25)
    res = 100 * (t["Pm"] - (r["c"] * t["Sm"] ** 2 + r["a"] * t["Sm"] + r["b"])) / t["Pm"]
    ax2.plot(t["Sm"], res, "o", ms=3, color=colores["MEZCLA"])
    ax2.axhline(0, color="#999", lw=0.6)
    ax2.set_xlabel("Suma de canales PAR (cuentas a 512X)")
    ax2.set_ylabel("Residuo (%)")
    ax2.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(os.path.join(salida, "modelo_ppfd.png"))
    plt.close(fig)
    if "LAZO" in filas:
        import re
        lz = como_dict(filas["LAZO"], cols["LAZO"])
        cambio = lambda n: n.startswith("INICIO") or re.match(r"R\d+_", n) is not None
        # Cambios de setpoint, y la perturbacion con los 20 s previos y la recuperacion
        t_pert = [float(r["t_s"]) for r in lz if not cambio(r["tramo"])]
        grupos = [("lazo_cambios.png", [r for r in lz if cambio(r["tramo"])])]
        if t_pert:
            grupos.append(("lazo_perturbacion.png", [r for r in lz if float(r["t_s"]) >= t_pert[0] - 20]))
        for nombre, d in grupos:
            if not d:
                continue
            tt = np.array([float(r["t_s"]) for r in d])
            sp = np.array([float(r["setpoint"]) for r in d])
            pp = np.array([float(r["ppfd"]) for r in d])
            bb = np.array([float(r["brillo_despues"]) for r in d]) * 100 / 255
            fig, ax = plt.subplots(figsize=(7.5, 3.6), dpi=200)
            ax.fill_between(tt, sp * (1 - BANDA), sp * (1 + BANDA), step="post", color="#cfe8cf",
                            label=f"Banda de ±{100 * BANDA:.0f} %")
            ax.step(tt, sp, where="post", color="#2e7d32", lw=1.2, label="Setpoint")
            ax.plot(tt, pp, color="#1a1a1a", lw=1.0, label="PPFD medido")
            if nombre == "lazo_perturbacion.png":
                for tramo, txt in (("PERTURBACION", "Módulo a la mitad"), ("RECUPERACION", "Módulo restablecido")):
                    t0 = [float(r["t_s"]) for r in d if r["tramo"] == tramo]
                    if t0:
                        ax.axvline(t0[0], color="#777", lw=0.8, ls=":")
                        ax.text(t0[0] + 1, ax.get_ylim()[1], txt, fontsize=7, va="top", color="#555")
            ax.set_xlabel("Tiempo (s)")
            ax.set_ylabel("PPFD (µmol m⁻² s⁻¹)")
            ax2 = ax.twinx()
            ax2.plot(tt, bb, color="#8e44ad", lw=0.8, ls="--", label="Brillo aplicado")
            ax2.set_ylabel("Brillo (% del máximo)")
            ax2.set_ylim(0, 102)
            l1, e1 = ax.get_legend_handles_labels()
            l2, e2 = ax2.get_legend_handles_labels()
            ax.legend(l1 + l2, e1 + e2, loc="lower right", fontsize=7, frameon=False)
            ax.grid(alpha=0.25)
            fig.tight_layout()
            fig.savefig(os.path.join(salida, nombre))
            plt.close(fig)


def figura_sostenida(lz, banda, ruta):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    """Lazo del firmware de operacion (tramo OP) con el setpoint fijo, en minutos. Descarta las filas previas
    a una pausa inicial de mas de 30 s, en la que los LED no estan regulando."""
    tt = np.array([float(r["t_s"]) for r in lz])
    pausa = [i for i in range(1, len(tt)) if tt[i] - tt[i - 1] > 30 and tt[i] < 300]
    if pausa:
        lz, tt = lz[pausa[0]:], tt[pausa[0]:]
    tt = (tt - tt[0]) / 60
    sp = np.array([float(r["setpoint"]) for r in lz])
    pp = np.array([float(r["ppfd"]) for r in lz])
    bb = np.array([float(r["brillo_despues"]) for r in lz]) * 100 / 255
    fig, ax = plt.subplots(figsize=(7.5, 3.6), dpi=200)
    ax.fill_between(tt, sp * (1 - banda), sp * (1 + banda), color="#cfe8cf", label=f"Banda de ±{100 * banda:.0f} %")
    ax.plot(tt, sp, color="#2e7d32", lw=1.2, label="Setpoint")
    ax.plot(tt, pp, color="#1a1a1a", lw=0.8, label="PPFD medido")
    ax.set_xlabel("Tiempo (min)")
    ax.set_ylabel("PPFD (µmol m⁻² s⁻¹)")
    ax.set_ylim(sp.min() * 0.9, sp.max() * 1.06)
    ax2 = ax.twinx()
    ax2.plot(tt, bb, color="#8e44ad", lw=0.9, ls="--", label="Brillo aplicado")
    ax2.set_ylabel("Brillo (% del máximo)")
    ax2.set_ylim(bb.min() - 10, bb.max() + 5)
    l1, e1 = ax.get_legend_handles_labels()
    l2, e2 = ax2.get_legend_handles_labels()
    ax.legend(l1 + l2, e1 + e2, loc="lower right", fontsize=7, frameon=False, ncol=2)
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(ruta)
    plt.close(fig)
    dentro = np.abs(pp - sp) <= banda * sp
    return [["filas", len(pp)], ["duracion_min", f"{tt[-1]:.1f}"], ["ppfd_media", f"{pp.mean():.2f}"],
            ["ppfd_desv", f"{pp.std():.2f}"], ["ppfd_min", f"{pp.min():.2f}"], ["ppfd_max", f"{pp.max():.2f}"],
            ["pct_en_banda", f"{100 * dentro.mean():.1f}"],
            ["correcciones", int(sum(1 for r in lz if r["brillo_antes"] != r["brillo_despues"]))],
            ["brillo_inicial", lz[0]["brillo_antes"]], ["brillo_final", lz[-1]["brillo_despues"]]]


def banda_log(filas):
    """Banda del lazo de la ultima fila LAZO_CONF del log, o la de las corridas anteriores."""
    if "LAZO_CONF" in filas:
        c = filas["LAZO_CONF"][-1]
        return float(c[c.index("banda") + 1])
    return BANDA


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    if sys.argv[1] == "k":
        calcular_k()
        return
    logs = sys.argv[1:]
    filas, cols = leer_logs(logs)
    salida = os.path.splitext(logs[-1])[0]
    os.makedirs(salida, exist_ok=True)
    for tipo, f in filas.items():
        guardar(os.path.join(salida, tipo.lower() + ".csv"), cols.get(tipo), f)
    reporte = []
    if "DATO" in filas:
        reporte = analizar(filas, cols, salida)
    if "LAZO" in filas and all(r[cols["LAZO"].index("tramo")] == "OP" for r in filas["LAZO"]):
        lz = como_dict(filas["LAZO"], cols["LAZO"])
        import re
        cab = re.search(r"banda \+-(\d+) %", open(logs[-1], encoding="utf-8", errors="replace").read())
        banda = int(cab.group(1)) / 100 if cab else banda_log(filas)   # el firmware de operacion la escribe en su encabezado
        res = figura_sostenida(lz, banda, os.path.join(salida, "lazo_sostenido.png"))
        guardar(os.path.join(salida, "lazo_sostenido.csv"), ["medida", "valor"], res)
        reporte += [f"{k} = {v}" for k, v in res]
    elif "LAZO" in filas:
        m = metricas_lazo(filas["LAZO"], cols["LAZO"], banda_log(filas))
        guardar(os.path.join(salida, "lazo_metricas_python.csv"),
                ["tramo", "setpoint", "setpoint_anterior", "duracion_s", "establecimiento_s", "error_estacionario_pct",
                 "sobreimpulso_pct", "desviacion_max_pct"], m)
        if "LAZO_MET" in filas:
            esp = {r[0]: r for r in filas["LAZO_MET"]}
            dif = 0
            for r in m:
                e = esp.get(r[0])
                if e is None:
                    continue
                for i in (4, 5, 7):
                    a, b = e[i], r[i]
                    if a in ("nan", "") and b == "":
                        continue
                    tol = 0.15 if i == 4 else 0.051   # el tiempo del log tiene una decima
                    if a in ("nan", "") or b == "" or abs(float(a) - float(b)) > tol:
                        dif += 1
                        print(f"Lazo {r[0]} columna {i}. ESP32 {a}, Python {b}.")
            reporte.append("Las metricas del lazo coinciden." if dif == 0 else f"{dif} diferencias en las metricas del lazo.")
            print(reporte[-1])
    with open(os.path.join(salida, "reporte.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(reporte) + "\n")
    print("Resultados en", salida)


if __name__ == "__main__":
    main()
