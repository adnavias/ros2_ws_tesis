"""Lazo completo (controlador + planta en Python, sin Gazebo).

Incluye el caso que motivó el refactor: probar en el robot sólo J1 y J2
con un modelo que aún tenía las masas de J3..J5 (kappa ≈ 3 en J2) y
medición retrasada 15 ms -> oscilación; con J3..J5 "ausentes" no oscila.

Monte Carlo: masas, armadura y K_tau ±50 % (N = variable MC_N, 10 por
defecto). Se descartan las plantas que físicamente no pueden sostener el
brazo con el límite de corriente (eso no es inestabilidad del control).
"""

import math
import os

import numpy as np
import pytest

from conftest import requiere_pinocchio

pytestmark = requiere_pinocchio

Q0 = {'Joint_1': math.pi, 'Joint_2': -math.pi / 2, 'Joint_3': 0.0,
      'Joint_4': 0.0, 'Joint_5': 0.0}
ARM = {'Joint_1': 0.777, 'Joint_2': 0.840, 'Joint_3': 0.840, 'Joint_4': 0.777}
KT = {'Joint_1': 3.7485, 'Joint_2': 3.9375, 'Joint_3': 3.9375,
      'Joint_4': 3.7485}
I0 = {'Joint_1': 0.25, 'Joint_2': 0.497, 'Joint_3': 0.497, 'Joint_4': 0.25}
ABS = {'por_defecto': {'encoder': 'absoluto'},
       'seguridad': {'watchdog_congelar': 0.05, 'watchdog_quitar': 0.5}}


def _armar(cfg, montadas_planta=4, q0=None, **kw):
    from control_adrc_rover.nucleo.controlador import Controlador
    from control_adrc_rover.nucleo.modelo import ModeloBrazo
    from control_adrc_rover.nucleo.planta import Planta
    ctrl = Controlador(cfg, ModeloBrazo(cfg.urdf, cfg), log=lambda s: None)
    nombres = [ctrl.movibles[k].nombre for k in ctrl.k_gpi]
    todas = ['Joint_1', 'Joint_2', 'Joint_3', 'Joint_4', 'Joint_5']
    estados = {n: 'ausente' for n in todas[montadas_planta:]}
    if montadas_planta >= 4:          # el servo J5 está montado (masa)
        estados['Joint_5'] = 'bloqueada'
    for n in todas[:montadas_planta]:
        if n not in nombres:
            estados[n] = 'bloqueada'
    estados.setdefault('Joint_5', 'bloqueada')
    kw.setdefault('i0', np.array([I0[n] for n in nombres]))
    kw.setdefault('k_tau', np.array([KT[n] for n in nombres]))
    planta = Planta(cfg.urdf, nombres, estados, q0 or Q0, **kw)
    return ctrl, planta


def _correr(ctrl, planta, objetivo, t_total, pct=50.0):
    from control_adrc_rover.nucleo.planta import simular
    return simular(ctrl, planta, t_total, [(0.3, objetivo, pct)])


def test_brazo_completo_sin_sobreimpulso(cargar):
    cfg = cargar('sim')
    # amortiguamiento de las articulaciones como en brazo.urdf (Gazebo)
    ctrl, planta = _armar(cfg, viscosa=np.array([1.0, 1.5, 1.0, 1.0]))
    obj = np.radians([30.0, 10.0, -20.0, 5.0, np.nan])
    r = _correr(ctrl, planta, obj, 8.0, 80.0)
    q = r['q'][:, :4]
    meta = np.radians([30.0, 10.0, -20.0, 5.0])
    error = np.degrees(q - r['q_d'][:, :4])
    assert ctrl.estado == 'habilitado'
    # sobreimpulso al llegar (ventana del supervisor) y seguimiento
    assert np.all(np.degrees(ctrl.sobreimpulso[:4]) < 0.2)
    assert np.all(np.abs(error).max(axis=0) < 0.5)
    assert np.all(np.abs(np.degrees(q[-1] - meta)) < 0.05)


def test_primera_corriente_es_la_de_gravedad(cargar):
    cfg = cargar('sim')
    ctrl, planta = _armar(cfg)
    raw = (planta.q - ctrl.offset[:4]) * ctrl.signo[:4]
    assert ctrl.medir(np.append(raw, []), 0.0) or True
    mando = ctrl.paso(0.005)
    m_cal, g_cal = ctrl._modelo_cal(ctrl.q, ctrl.data_ctrl)
    i_grav = g_cal / ctrl.k_tau[:4]
    assert mando.valores[:4] == pytest.approx(
        i_grav + ctrl.fc[:4] * np.tanh(ctrl.fc_gain[:4] * i_grav), rel=0.02)


def test_solo_j1_montada(cargar):
    cfg = cargar(None, montadas=1, extra=ABS)
    ctrl, planta = _armar(cfg, montadas_planta=1,
                          armadura=np.array([ARM['Joint_1']]))
    assert ctrl.nombres == ['Joint_1']
    r = _correr(ctrl, planta, np.radians([45.0]), 10.0)
    q = r['q'][:, 0]
    assert ctrl.estado == 'habilitado'
    assert math.degrees(q.max()) - 45.0 < 0.2
    assert abs(math.degrees(q[-1]) - 45.0) < 0.05


@pytest.mark.parametrize('ausentes, debe_oscilar', [(False, True),
                                                    (True, False)])
def test_caso_j1_j2_con_masas_de_mas(cargar, ausentes, debe_oscilar):
    if ausentes:
        cfg = cargar(None, montadas=2, extra=ABS)
    else:      # modelo viejo: J3..J5 "existen" (su masa cuenta)
        cfg = cargar(None, extra=ABS, estados={'Joint_3': 'bloqueada',
                                               'Joint_4': 'bloqueada',
                                               'Joint_5': 'bloqueada'})
    ctrl, planta = _armar(cfg, montadas_planta=2, retardo_muestras=3,
                          armadura=np.array([ARM['Joint_1'],
                                             ARM['Joint_2']]))
    r = _correr(ctrl, planta, np.radians([20.0, 15.0]), 8.0)
    e = np.degrees(r['q'][:, :2] - r['q_d'][:, :2])
    cola = e[-300:, 1]
    oscila = (cola.max() - cola.min()) > 1.0 or ctrl.estado != 'habilitado'
    assert oscila == debe_oscilar


def test_watchdog_quita_corriente(cargar):
    cfg = cargar('sim')
    ctrl, planta = _armar(cfg)
    _correr(ctrl, planta, np.full(5, np.nan), 0.5)
    assert ctrl.paso_sin_medicion(0.07) is not None
    assert ctrl.watchdog == 'congelar'
    mando = ctrl.paso_sin_medicion(0.6)
    assert ctrl.estado == 'falla'
    assert np.allclose(mando.valores, 0.0)


def test_paro_es_latched(cargar):
    cfg = cargar('sim')
    ctrl, planta = _armar(cfg)
    _correr(ctrl, planta, np.full(5, np.nan), 0.3)
    ctrl.paro('prueba')
    ok, _ = ctrl.habilitar()
    assert not ok and ctrl.estado == 'paro'
    assert ctrl.liberar_paro()[0] and ctrl.estado == 'deshabilitado'
    assert ctrl.habilitar()[0] and ctrl.estado == 'habilitado'


def test_monte_carlo_masas_armadura_ktau(cargar):
    import pinocchio as pin
    n = int(os.environ.get('MC_N', '10'))
    rng = np.random.default_rng(int(os.environ.get('MC_SEMILLA', '3')))
    cfg = cargar(None, extra=ABS)
    q0 = dict(Q0, Joint_2=-1.0, Joint_3=1.0)
    meta = np.radians([20.0, -15.0, 20.0, 15.0])
    nombres = ['Joint_1', 'Joint_2', 'Joint_3', 'Joint_4']
    lim = np.array([a.limite_mando for a in cfg.movibles[:4]])
    probadas, malas = 0, []
    for it in range(n):
        u = lambda: 1.0 + 0.5 * (2.0 * rng.random() - 1.0)  # noqa: E731
        escala = {k: u() for k in nombres + ['Joint_5']}
        arm = np.array([ARM[k] * u() for k in nombres])
        kt = np.array([KT[k] * u() for k in nombres])
        ctrl, planta = _armar(cfg, q0=q0, escala_masa=escala, armadura=arm,
                              k_tau=kt, retardo_muestras=2)
        destino = np.array([q0[k] for k in nombres]) + meta
        hold = 0.0
        for q in (planta.q, destino):
            g = pin.computeGeneralizedGravity(
                planta.modelo, planta.data, planta._config(q))[planta.idx_v]
            hold = max(hold, float(np.max(np.abs(g) / kt / lim)))
        if hold > 0.8:
            continue
        probadas += 1
        r = _correr(ctrl, planta, np.append(meta, np.nan), 6.0)
        q = r['q'][:, :4]
        sobre = np.degrees(np.max((q - meta) * np.sign(meta), axis=0))
        cola = np.degrees(q[-200:] - meta)
        if (ctrl.estado != 'habilitado' or np.any(sobre > 0.5)
                or np.any(cola.max(0) - cola.min(0) > 0.5)):
            malas.append((it, np.round(sobre, 2).tolist()))
    assert probadas >= max(1, n // 2)
    assert not malas, f'casos con sobreimpulso u oscilación: {malas}'


def test_error_excesivo_sostiene_y_luego_falla(cargar):
    cfg = cargar('sim')
    ctrl, planta = _armar(cfg)
    _correr(ctrl, planta, np.full(5, np.nan), 0.5)
    ctrl.q_d = ctrl.q_d.copy()
    ctrl.q_d[2] += math.radians(35.0)
    ctrl.t_prev = 10.0
    cmd = ctrl._ley(ctrl.q, np.zeros(5), 0.005, False)
    assert ctrl.estado == 'habilitado'            # aborta y sostiene
    assert np.allclose(ctrl.q_d, ctrl.q)
    assert abs(cmd[1]) > 1.0                       # sigue sosteniendo J2
    ctrl.q_d = ctrl.q_d.copy()
    ctrl.q_d[2] += math.radians(35.0)
    ctrl.t_prev = 10.5                             # en la gracia: tolera 2x
    ctrl._ley(ctrl.q, np.zeros(5), 0.005, False)
    assert ctrl.estado == 'habilitado'
    ctrl.q_d = ctrl.q_d.copy()
    ctrl.q_d[2] += math.radians(35.0)
    ctrl.t_prev = 12.0                             # se repite en < 3 s
    cmd = ctrl._ley(ctrl.q, np.zeros(5), 0.005, False)
    assert ctrl.estado == 'falla' and np.allclose(cmd, 0.0)


def test_modo_tiempo_tarda_lo_pedido_o_alarga_con_aviso(cargar):
    from control_adrc_rover.nucleo.planta import simular
    cfg = cargar('sim', extra={'trayectoria': {'modo': 'tiempo',
                                               'duracion_defecto': 3.0}})
    ctrl, planta = _armar(cfg)
    simular(ctrl, planta, 0.2, [])
    assert ctrl.estado == 'habilitado'
    obj = np.radians([20.0, 5.0, -10.0, 5.0, np.nan])
    ok, msg, tr = ctrl.planear(obj)                 # duración por defecto
    assert ok and tr.duration == pytest.approx(3.0) and 'en 3.00 s' in msg
    ok, msg, tr = ctrl.planear(obj, duracion=5.0)   # explícita
    assert ok and tr.duration == pytest.approx(5.0)
    ok, msg, tr = ctrl.planear(obj, pct=50.0)       # % explícito gana
    assert ok and 'a 50 %' in msg
    ok, msg, tr = ctrl.planear(np.radians([170.0, 5.0, -10.0, 5.0, np.nan]),
                               duracion=0.5)
    assert ok and tr.duration > 0.5 and 'pide al menos' in msg


def test_modo_tiempo_mueve_todas_a_la_vez(cargar):
    from control_adrc_rover.nucleo.planta import simular
    cfg = cargar('sim')
    ctrl, planta = _armar(cfg, viscosa=np.array([1.0, 1.5, 1.0, 1.0]))
    simular(ctrl, planta, 0.2, [])
    ok, _ = ctrl.mover(np.radians([10.0, 5.0, -5.0, 5.0, np.nan]),
                       duracion=2.0)
    assert ok and ctrl.traj.duration == pytest.approx(2.0)


# ---------------------------------------------------------------------
# Velocidad de movimiento, límites, detener, cero, ISE y seguridad
# ---------------------------------------------------------------------
def _listo(cargar, **extra):
    from control_adrc_rover.nucleo.planta import simular
    cfg = cargar('sim', extra=extra or None)
    ctrl, planta = _armar(cfg, viscosa=np.array([1.0, 1.5, 1.0, 1.0]))
    simular(ctrl, planta, 0.2, [])
    assert ctrl.estado == 'habilitado'
    return ctrl, planta


def test_100_pct_es_la_velocidad_de_movimiento(cargar):
    from control_adrc_rover.nucleo.trayectoria import PEAK_VEL_FACTOR
    ctrl, _ = _listo(cargar, trayectoria={'velocidad_movimiento': 0.5},
                     por_defecto={'aceleracion_max': 100.0},
                     lazo={'margen_corriente_trayectoria': 0.9})
    assert ctrl.velocidad_movimiento() == pytest.approx(0.5)
    ctrl.alargar_por_corriente = False
    obj = np.radians([40.0, 10.0, 0.0, 0.0, np.nan])
    ok, msg, tr = ctrl.planear(obj, pct=50.0)
    # la que más se mueve (40°) va a 0.25 rad/s de pico
    assert ok and tr.duration == pytest.approx(
        PEAK_VEL_FACTOR * math.radians(40.0) / 0.25, rel=1e-3)
    assert '0.25 rad/s' in msg


def test_velocidad_de_movimiento_no_pasa_la_menor_maxima(cargar):
    ctrl, _ = _listo(cargar, trayectoria={'velocidad_movimiento': 5.0})
    assert ctrl.tope_velocidad() == pytest.approx(1.23)     # J1 y J4
    assert ctrl.velocidad_movimiento() == pytest.approx(1.23)
    ctrl.fijar_limites_globales(False)                      # sin límites
    assert ctrl.velocidad_movimiento() == pytest.approx(5.0)


def test_limite_de_posicion_recorta_y_se_apaga(cargar):
    ctrl, _ = _listo(cargar)
    k = 2
    ctrl.fijar_limite_posicion('Joint_3', -math.radians(20.0),
                               math.radians(20.0), True)
    obj = np.full(5, np.nan)
    obj[k] = math.radians(60.0)
    ok, msg, tr = ctrl.planear(obj, pct=50.0)
    assert ok and 'fuera de rango' in msg
    assert tr.q_final[k] < math.radians(20.0)
    ctrl.fijar_limite_posicion('Joint_3', -math.radians(20.0),
                               math.radians(20.0), False)
    ok, msg, tr = ctrl.planear(obj, pct=50.0)
    assert tr.q_final[k] == pytest.approx(math.radians(60.0))
    with pytest.raises(ValueError, match='fuera'):
        ctrl.fijar_limite_posicion('Joint_3', math.radians(10.0),
                                   math.radians(20.0), True)


def test_detener_frena_suave_y_se_queda(cargar):
    from control_adrc_rover.nucleo.planta import simular
    ctrl, planta = _listo(cargar)
    obj = np.radians([60.0, 0.0, 0.0, 0.0, np.nan])
    simular(ctrl, planta, 1.0, [(0.0, obj, 60.0)], t0=ctrl.t_med + 0.005)
    v = ctrl.traj.estado_en(ctrl.t_med)[1][0]
    assert ctrl.traj.active and abs(v) > 0.1
    ok, msg = ctrl.detener()
    assert ok and 'frena' in msg
    q_para = ctrl.objetivo[0]
    assert q_para < ctrl.q[0] + math.radians(60.0)
    r = simular(ctrl, planta, 3.0, [], t0=ctrl.t_med + 0.005)
    vel = np.diff(r['q_d'][:, 0])
    assert np.all(vel >= -1e-6)                   # no se regresa
    assert not ctrl.traj.active
    assert ctrl.q_d[0] == pytest.approx(q_para)


def test_set_cero_y_ise(cargar):
    from control_adrc_rover.nucleo.planta import simular
    ctrl, planta = _listo(cargar)
    obj = np.radians([10.0, 0.0, 0.0, 0.0, np.nan])
    simular(ctrl, planta, 3.0, [(0.0, obj, 80.0)], t0=ctrl.t_med + 0.005)
    assert np.all(ctrl.ise[:4] > 0.0)
    ctrl.reiniciar_ise()
    assert np.all(ctrl.ise == 0.0)
    ok, _ = ctrl.fijar_cero()
    assert ok
    assert np.allclose(ctrl.a_usuario(ctrl.q), 0.0)
    assert np.allclose(ctrl.diagnostico().q, 0.0)


def test_escalon_sin_generador_y_limite_de_corriente_asimetrico(cargar):
    ctrl, _ = _listo(cargar)
    ctrl.configurar_seguridad(generar_trayectoria=False)
    ok, msg, tr = ctrl.planear(np.radians([5.0, 0, 0, 0, np.nan]))
    assert ok and 'ESCALÓN' in msg and not tr.active
    ctrl.fijar('Joint_1', 'limite_mando_inf', -0.5)
    cmd = ctrl._ley(ctrl.q, np.zeros(5), 0.005, False)
    assert cmd.min() >= -6.85 - 1e-9
    assert ctrl.limite_inf[0] == -0.5


def test_watchdog_apagado_no_quita_corriente(cargar):
    ctrl, _ = _listo(cargar)
    ctrl.configurar_seguridad(watchdog_on=False)
    assert ctrl.paso_sin_medicion(5.0) is None
    assert ctrl.estado == 'habilitado' and ctrl.watchdog == 'apagado'
