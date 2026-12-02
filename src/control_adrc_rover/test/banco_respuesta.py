"""Banco de pruebas de la respuesta del brazo (sin ROS ni Gazebo).

Configuración del robot real (perfil + plataformas/real.yaml +
ajustes/principal_real.yaml) contra una planta con incertidumbre:
masas ±30 %, K_tau ±20 %, armadura ±30 %, fricción seca y viscosa, 2
muestras de retardo y encoder cuantizado a 0.01°.

    cd ~/ros2_ws/src/control_adrc_rover
    python3 test/banco_respuesta.py            # escalones de 30° y senoidales

Imprime por articulación: sobreimpulso, error de seguimiento máximo,
error final, tiempo de asentamiento a 0.05° y corriente pico (nominal y
el peor caso del Monte Carlo).
"""
import math
import os
import sys

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
sys.path.insert(0, os.path.join(RAIZ, 'test'))

import conftest  # noqa: E402
from control_adrc_rover.nucleo import config as C  # noqa: E402
from control_adrc_rover.nucleo.controlador import Controlador  # noqa: E402
from control_adrc_rover.nucleo.modelo import ModeloBrazo  # noqa: E402
from control_adrc_rover.nucleo.planta import Planta, simular  # noqa: E402

NOMBRES = ['Joint_1', 'Joint_2', 'Joint_3', 'Joint_4']
# postura de prueba: base 180°, hombro 45° sobre la horizontal, codo 45°
Q0 = {'Joint_1': math.pi, 'Joint_2': -0.8, 'Joint_3': 0.8, 'Joint_4': 0.0, 'Joint_5': 0.0}


def cargar_cfg(extra_capas=()):
    capas = [C.leer_yaml(conftest.PERFIL), C.leer_yaml(conftest.REAL),
             C.leer_yaml(RAIZ + '/config/ajustes/principal_real.yaml')]
    capas += list(extra_capas)
    # en el banco: encoders absolutos con offset 0 (la planta da URDF)
    abs0 = {'encoder': 'absoluto', 'offset_absoluto': 0.0, 'signo': 1.0}
    capas.append({'por_defecto': dict(abs0),
                  'articulaciones': {n: dict(abs0) for n in NOMBRES + ['Joint_5']},
                  'lazo': {'arrancar_apagadas': False}})
    return C.construir(capas, [], 0, None, buscar_paquete=conftest.buscar_paquete)


def armar(cfg, rng=None, retardo=2, cuant_deg=0.01, nominal=False):
    ctrl = Controlador(cfg, ModeloBrazo(cfg.urdf, cfg), log=lambda s: None)
    kt_ctrl = np.array([ctrl.k_tau[list(ctrl.k_gpi).index(i)] for i in range(4)])
    if nominal or rng is None:
        esc = {n: 1.0 for n in NOMBRES}
        kt = kt_ctrl.copy()
        arm_f = np.ones(4)
    else:
        esc = {n: float(rng.uniform(0.7, 1.3)) for n in NOMBRES}
        kt = kt_ctrl * rng.uniform(0.8, 1.2, 4)
        arm_f = rng.uniform(0.7, 1.3, 4)
    arm_ctrl = np.array([ctrl.movibles[k].armadura if hasattr(
        ctrl.movibles[k], 'armadura') else 0.0 for k in ctrl.k_gpi[:4]])
    pl = Planta(cfg.urdf, NOMBRES, {'Joint_5': 'bloqueada'}, Q0, escala_masa=esc,
                armadura=arm_ctrl * arm_f, k_tau=kt, i0=np.zeros(4),
                viscosa=np.array([1.0, 1.5, 1.0, 0.5]), retardo_muestras=retardo,
                coulomb=np.array([1.5, 2.0, 1.0, 0.5]))
    if cuant_deg:
        orig = pl.medir
        qz = math.radians(cuant_deg)
        pl.medir = lambda: np.round(orig() / qz) * qz
    return ctrl, pl


def escalon(ctrl, pl, j, paso_deg, pct, t_mov=6.0):
    simular(ctrl, pl, 1.5)                        # rampa de gravedad
    obj = np.full(5, np.nan)
    obj[j] = math.radians(paso_deg)
    r = simular(ctrl, pl, t_mov, [(0.0, obj, pct)], t0=1.5)
    t = np.array(r['t'])
    q = np.degrees(np.array(r['q'])[:, j])
    qd = np.degrees(np.array(r['q_d'])[:, j])
    meta = paso_deg
    s = np.sign(meta)
    sobre = max(0.0, float(np.max(s * (q - meta))))
    err_seg = float(np.max(np.abs(q - qd)))
    # tiempo en que la referencia llega y asentamiento a 0.05°
    i_ref = int(np.argmax(np.abs(qd - meta) < 1e-6)
                ) if np.any(np.abs(qd - meta) < 1e-6) else len(t) - 1
    fuera = np.flatnonzero(np.abs(q - meta) > 0.05)
    t_asent = (t[fuera[-1]] - t[0]) if fuera.size else 0.0
    cmds = np.array([c[:4] for c in r['cmd'] if c is not None])
    otras = [i for i in range(4) if i != j]
    mov_otras = float(
        np.max(
            np.abs(
                np.degrees(
                    np.array(
                        r['q'])[
                        :,
                        otras]) -
                np.degrees(
                    np.array(
                        r['q'])[
                        0,
                        otras]))))
    return dict(sobre=sobre, err_seg=err_seg, err_final=float(abs(q[-1] - meta)),
                t_ref=float(t[i_ref] - t[0]), t_asent=float(t_asent),
                i_pico=float(np.max(np.abs(cmds[:, j]))), estado=ctrl.estado,
                otras=mov_otras, sat=int(ctrl.saturaciones[j]))


def evaluar(extra_capas=(), n_mc=6, pct=50.0, paso=30.0, retardo=2,
            semilla=1, verbose=True, juntas=(0, 1, 2, 3)):
    filas = []
    for j in juntas:
        res = []
        for m in range(n_mc):
            rng = None if m == 0 else np.random.default_rng(semilla * 100 + m)
            cfg = cargar_cfg(extra_capas)
            ctrl, pl = armar(cfg, rng, retardo=retardo)
            sgn = -1 if j == 1 else 1      # hombro: hacia arriba
            res.append(escalon(ctrl, pl, j, sgn * paso, pct))
        peor = {k: (max(r[k] for r in res) if isinstance(res[0][k], float)
                    else [r[k] for r in res]) for k in res[0]}
        filas.append((NOMBRES[j], res[0], peor))
        if verbose:
            n0 = res[0]
            print(f"{NOMBRES[j]}: nominal sobre={n0['sobre']:.3f}° "
                  f"seg={n0['err_seg']:.2f}° fin={n0['err_final']:.3f}° "
                  f"t_asent={n0['t_asent']:.2f}s Ipico={n0['i_pico']:.2f}A | "
                  f"PEOR MC sobre={peor['sobre']:.3f}° "
                  f"seg={peor['err_seg']:.2f}° fin={peor['err_final']:.3f}° "
                  f"t_asent={peor['t_asent']:.2f}s otras={peor['otras']:.2f}° "
                  f"estados={set(peor['estado'])}")
    return filas


def seno(extra=None, j=1, amp=20.0, f=0.25, T=8.0, cada=0.02):
    """Señal suave mandada en vivo (un objetivo cada `cada` s)."""
    cfg = cargar_cfg([extra] if extra else [])
    ctrl, pl = armar(cfg, np.random.default_rng(7))
    simular(ctrl, pl, 1.5)
    objs = []
    for k in range(int(T / cada)):
        o = np.full(5, np.nan)
        o[j] = math.radians(amp * math.sin(2 * math.pi * f * k * cada))
        objs.append((k * cada, o, 100.0))
    r = simular(ctrl, pl, T, objs, t0=1.5)
    t = np.array(r['t']) - 1.5
    e = np.degrees(np.array(r['q'])[:, j]) - amp * np.sin(2 * math.pi * f * t)
    e = e[t > 2.0]
    return f'max {np.max(np.abs(e)):.2f}°  rms {np.sqrt(np.mean(e ** 2)):.2f}°  {ctrl.estado}'


if __name__ == '__main__':
    print('Escalón de 30° al 100 %:')
    evaluar(n_mc=6, pct=100.0)
    print('Senoidal ±20° a 0.25 Hz mandada a 50 Hz:')
    for j in range(4):
        print(f'  {NOMBRES[j]}: {seno(j=j)}')
