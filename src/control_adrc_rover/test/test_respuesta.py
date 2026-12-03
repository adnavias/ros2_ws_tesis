"""Respuesta a escalones y a señales suaves (2026-12-02).

- TD de Han (fhan): escalón sin sobrepaso, con topes de velocidad y
  aceleración, y seguimiento de una señal que llega muestra a muestra.
- Selección automática: objetivo aislado -> polinomio; flujo -> TD.
- Tope de aceleración del TD según la corriente disponible.
- Feedforward de Coriolis.
"""

import math

import numpy as np
import pytest

from conftest import requiere_pinocchio
from control_adrc_rover.nucleo.trayectoria import (
    ObjetivoTD, TrayectoriaNonica, TrayectoriaTD, fhan)


# --------------------------------------------------------------------------
# TD sin planta
# --------------------------------------------------------------------------
def _correr_td(td, t_fin, dt=0.005):
    t, qs, vs, as_ = 0.0, [], [], []
    while t < t_fin:
        t += dt
        q, v, a, _, _ = td.estado_en(t)
        qs.append(q.copy()), vs.append(v.copy()), as_.append(a.copy())
    return np.array(qs), np.array(vs), np.array(as_)


@pytest.mark.parametrize('paso', [0.5, -1.2, 3.0])
def test_td_escalon_monotono_y_con_topes(paso):
    td = TrayectoriaTD(np.array([1.0]), np.array([2.0]), 0.0, h0=0.02)
    td.fijar(np.zeros(1))
    T = td.objetivo(0.0, np.array([paso]), np.array([1.0]), np.array([2.0]))
    q, v, a = _correr_td(td, T + 1.0)
    s = np.sign(paso)
    assert np.all(np.diff(s * q[:, 0]) >= -1e-12)          # monótono
    assert np.max(s * q[:, 0]) <= abs(paso) + 1e-9         # no se pasa
    assert q[-1, 0] == pytest.approx(paso)
    assert np.max(np.abs(v)) <= 1.0 + 1e-9
    assert np.max(np.abs(a)) <= 2.0 + 1e-6
    assert not td.active


def test_td_sigue_una_senoidal_con_su_velocidad():
    td = TrayectoriaTD(np.array([5.0]), np.array([10.0]), 0.0, h0=0.02)
    td.fijar(np.zeros(1))
    w, A, dt = 2 * math.pi * 0.5, 0.3, 0.005
    err = []
    t = 0.0
    for k in range(1, 1200):
        t = k * dt
        if k % 4 == 0:                                  # objetivo a 50 Hz
            td.objetivo(t, np.array([A * math.sin(w * t)]),
                        np.array([5.0]), np.array([10.0]))
        q, v, _, _, _ = td.estado_en(t)
        if t > 1.0:
            err.append(q[0] - A * math.sin(w * t))
    assert np.max(np.abs(err)) < math.radians(0.3)
    # al dejar de llegar la señal, se queda quieto (sin derivar)
    q_fin = td.estado_en(t + 2.0)[0][0]
    assert td.estado_en(t + 3.0)[0][0] == pytest.approx(q_fin)
    assert not td.active


def test_td_desde_estado_en_movimiento_sin_salto():
    td = TrayectoriaTD(np.array([5.0]), np.array([10.0]), 0.0, h0=0.02)
    td.desde(1.0, np.array([0.2]), np.array([0.8]), np.array([1.5]))
    q, v, a, _, _ = td.estado_en(1.0)
    assert (q[0], v[0], a[0]) == pytest.approx((0.2, 0.8, 1.5))


def test_fhan_lleva_al_origen():
    x1, x2 = np.array([1.0]), np.array([0.0])
    for _ in range(4000):
        u = fhan(x1, x2, np.array([2.0]), 0.01)
        x1, x2 = x1 + 0.001 * x2, x2 + 0.001 * u
    assert abs(x1[0]) < 1e-4 and abs(x2[0]) < 1e-3


# --------------------------------------------------------------------------
# Con el controlador y la planta
# --------------------------------------------------------------------------
pinocchio = requiere_pinocchio


def _armar_sim(cargar, extra=None, **kw):
    from test_controlador_planta import _armar
    cfg = cargar('sim', extra=extra)
    return _armar(cfg, viscosa=np.array([1.0, 1.5, 1.0, 1.0]), **kw)


@pinocchio
@pytest.mark.parametrize('j,paso', [(0, 30.0), (1, -30.0), (2, -60.0)])
def test_escalon_con_td_sin_sobreimpulso(cargar, j, paso):
    from control_adrc_rover.nucleo.planta import simular
    ctrl, planta = _armar_sim(cargar, {'trayectoria': {'generar': False}})
    assert isinstance(ctrl.traj, TrayectoriaTD)
    simular(ctrl, planta, 1.5)
    obj = np.full(5, np.nan)
    obj[j] = math.radians(paso)
    r = simular(ctrl, planta, 4.0, [(0.0, obj, 100.0)], t0=1.5)
    q = np.degrees(r['q'][:, j])
    assert ctrl.estado == 'habilitado'
    assert max(0.0, np.max(np.sign(paso) * (q - paso))) < 0.2
    assert abs(q[-1] - paso) < 0.05
    assert ctrl.saturaciones[j] == 0


@pinocchio
def test_escalon_crudo_sigue_disponible_para_pruebas(cargar):
    ctrl, _ = _armar_sim(cargar, {'trayectoria': {
        'generar': False, 'filtro_escalon': 'ninguno'}})
    assert isinstance(ctrl.traj, TrayectoriaNonica)


@pinocchio
def test_flujo_usa_td_y_aislado_usa_polinomio(cargar):
    from control_adrc_rover.nucleo.planta import simular
    ctrl, planta = _armar_sim(cargar)
    simular(ctrl, planta, 1.0)
    w, A = 2 * math.pi * 0.25, 15.0
    objs = []
    for k in range(250):                         # 5 s a 50 Hz
        t = 0.02 * k
        o = np.full(5, np.nan)
        o[1] = math.radians(A * math.sin(w * t))
        objs.append((t, o, 100.0))
    r = simular(ctrl, planta, 5.0, objs, t0=1.0)
    assert isinstance(ctrl.traj, TrayectoriaTD)
    t = r['t'] - 1.0
    ideal = A * np.sin(w * t)
    m = t > 1.5
    err = np.degrees(r['q'][m, 1]) - ideal[m]
    assert np.max(np.abs(err)) < 0.5
    # un objetivo aislado después: polinomio, desde el estado del TD
    r = simular(ctrl, planta, 3.0, [(1.0, np.radians(
        [np.nan, 10.0, np.nan, np.nan, np.nan]), 50.0)], t0=6.0)
    assert isinstance(ctrl.traj, TrayectoriaNonica)
    assert ctrl.estado == 'habilitado'


@pinocchio
def test_objetivo_td_se_aplica_con_el_lock(cargar):
    from control_adrc_rover.nucleo.planta import simular
    ctrl, planta = _armar_sim(cargar, {'trayectoria': {'generar': False}})
    simular(ctrl, planta, 0.5)
    antes = ctrl.traj.q_final.copy()
    ok, _, tr = ctrl.planear(np.radians([10.0, np.nan, np.nan, np.nan,
                                         np.nan]))
    assert ok and isinstance(tr, ObjetivoTD)
    assert np.allclose(ctrl.traj.q_final, antes)    # planear no lo toca
    ctrl.aplicar_trayectoria(tr)
    assert ctrl.traj.active


@pinocchio
def test_aceleracion_disponible_respeta_corriente_y_acoplamiento(cargar):
    from control_adrc_rover.nucleo.planta import simular
    ctrl, planta = _armar_sim(cargar, {'trayectoria': {'generar': False}})
    simular(ctrl, planta, 1.0)
    a = ctrl._aceleracion_disponible()
    m, g = ctrl._modelo_cal(ctrl.q, ctrl.data_ctrl)
    tau = 0.95 * ctrl.limite * ctrl.k_tau - np.abs(g) - ctrl.fc * ctrl.k_tau
    # mover el codo con su tope no pide al hombro más de lo que le sobra
    assert abs(m[1, 2]) * a[2] <= max(tau[1], 0.0) + 1e-6 or a[2] == 0.05
    assert np.all(a[:4] > 0.0)


@pinocchio
def test_coriolis_feedforward(cargar):
    from control_adrc_rover.nucleo.controlador import Controlador
    from control_adrc_rover.nucleo.modelo import ModeloBrazo
    cfg = cargar('sim')
    ctrl = Controlador(cfg, ModeloBrazo(cfg.urdf, cfg), log=lambda s: None)
    assert ctrl.ff_coriolis
    q = np.array([math.pi, -0.8, 0.8, 0.0])
    c0 = ctrl.modelo.coriolis(q, np.zeros(4))
    c1 = ctrl.modelo.coriolis(q, np.array([0.0, 1.0, 1.0, 0.0]))
    assert np.allclose(c0, 0.0) and np.linalg.norm(c1) > 1e-3
    # cuadrático en la velocidad
    c2 = ctrl.modelo.coriolis(q, np.array([0.0, 2.0, 2.0, 0.0]))
    assert np.allclose(c2, 4.0 * c1, rtol=1e-6, atol=1e-9)


# --------------------------------------------------------------------------
# Ganancias que se ajustan a la frecuencia y beta
# --------------------------------------------------------------------------
@pytest.mark.parametrize('f,wn_max', [(200.0, 8.0), (100.0, 8.0), (50.0, 5.7)])
def test_ganancias_se_ajustan_a_la_frecuencia(cargar, f, wn_max):
    cfg = cargar('real', extra={'lazo': {'frecuencia_control': f}})
    for a in cfg.articulaciones:
        if a.usa_gpi:
            rapido = float(np.max(np.abs(a.sintonia.raices())))
            assert rapido / f <= 0.45 + 1e-9
            assert a.sintonia.wn_efectivo() <= wn_max + 0.05
            assert a.sintonia.polos_reales()          # misma forma (ζ = 1)
    assert bool(cfg.notas) == (f < 100.0)


def test_sin_ajuste_automatico_se_rechaza(cargar):
    from control_adrc_rover.nucleo import config as C
    with pytest.raises(C.ErrorConfig):
        cargar('real', extra={'lazo': {'frecuencia_control': 30.0,
                                       'ajustar_ganancias_a_frecuencia': False}})


def test_beta_tras_calibrar_es_uno():
    from control_adrc_rover.nucleo.identificacion import elegir_beta
    assert elegir_beta(1.0, 0.05) == 1.0
    assert elegir_beta(0.6, 0.1) == 1.0
    assert 0.85 <= elegir_beta(1.0, 0.5) < 1.0
