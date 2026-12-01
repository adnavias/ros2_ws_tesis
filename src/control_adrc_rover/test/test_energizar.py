"""Encendido por articulación (calibración una por una).

Planta con mucha fricción seca en las articulaciones (como un reductor que
no se deja mover por el peso) para que las apagadas no caigan.
"""

import math

import numpy as np

from conftest import requiere_pinocchio
from test_controlador_planta import _armar

pytestmark = requiere_pinocchio

APAGADAS = {'lazo': {'arrancar_apagadas': True},
            'por_defecto': {'encoder': 'absoluto'},
            'seguridad': {'watchdog_congelar': 0.05, 'watchdog_quitar': 0.5}}


def _sim(ctrl, planta, t0, t_total, objetivos=None):
    from control_adrc_rover.nucleo.planta import simular
    return simular(ctrl, planta, t_total, objetivos, t0=t0)


def _armar_apagado(cargar):
    cfg = cargar('sim', extra=APAGADAS)
    # hombro casi vertical (6°): el peso no le gana a la
    # fricción seca (3 N·m) y el motor (27 N·m) sí la vence
    q0 = {'Joint_1': math.pi, 'Joint_2': -0.1, 'Joint_3': 0.1,
          'Joint_4': 0.0, 'Joint_5': 0.0}
    return _armar(cfg, q0=q0, coulomb=np.full(4, 3.0),
                  viscosa=np.array([1.0, 1.5, 1.0, 1.0]))


def test_arranca_apagado_con_corriente_cero(cargar):
    ctrl, planta = _armar_apagado(cargar)
    r = _sim(ctrl, planta, 0.0, 1.0)
    assert ctrl.estado == 'habilitado'
    assert not ctrl.energizada.any()
    cmds = np.array([c for c in r['cmd'] if c is not None])
    assert np.all(cmds[:, :4] == 0.0)
    assert ctrl.diagnostico().energizada.tolist() == [False] * ctrl.n


def test_encender_una_sostiene_sin_salto_y_luego_mueve(cargar):
    ctrl, planta = _armar_apagado(cargar)
    t = 1.0
    _sim(ctrl, planta, 0.0, t)
    q_antes = planta.q.copy()
    ok, msg = ctrl.energizar('Joint_2', True)
    assert ok, msg
    r = _sim(ctrl, planta, t, 1.5)
    t += 1.5
    # se queda donde estaba (sin salto) y sostiene el peso
    assert abs(math.degrees(planta.q[1] - q_antes[1])) < 0.5
    m_cal, g_cal = ctrl._modelo_cal(ctrl.q, ctrl.data_ctrl)
    i_grav = g_cal[1] / ctrl.k_tau[1]
    # gravedad + compensación de fricción (con fricción seca enorme la
    # planta no se mueve en una banda; basta con que no sea 0 ni sature)
    assert i_grav - 0.5 < r['cmd'][-1][1] < i_grav + ctrl.fc[1] + 0.6
    assert r['cmd'][-1][1] < ctrl.limite[1]
    # las demás siguen en cero
    assert np.all(np.array([c[[0, 2, 3]] for c in r['cmd'] if c is not None]) == 0.0)
    # la corriente sube con el límite de pendiente (no de golpe)
    salto = np.max(np.abs(np.diff([c[1] for c in r['cmd']])))
    assert salto <= ctrl.pendiente.pendiente[1] * ctrl.dt_nominal + 1e-9
    # mover J2 y pedir J1 (apagada): J1 se ignora
    obj = np.radians([20.0, 10.0, np.nan, np.nan, np.nan])
    r = _sim(ctrl, planta, t, 6.0, [(0.0, obj, 50.0)])
    assert ctrl.estado == 'habilitado'
    # (la fricción seca de esta planta deja un error residual de stick-slip)
    assert abs(math.degrees(r['q'][-1][1]) - 10.0) < 1.0
    # J1 apagada: corriente cero todo el tiempo y su referencia la sigue
    # (en la planta no hay sinfín; sólo la reacción de J2 la mueve un poco)
    assert all(c[0] == 0.0 for c in r['cmd'] if c is not None)
    assert abs(math.degrees(planta.q[0] - q_antes[0])) < 2.0
    assert np.allclose(r['q_d'][1:, 0], r['q'][1:, 0], atol=1e-3)


def test_mover_solo_apagadas_se_rechaza(cargar):
    ctrl, planta = _armar_apagado(cargar)
    _sim(ctrl, planta, 0.0, 0.5)
    ok, msg = ctrl.mover(np.radians([10.0, np.nan, np.nan, np.nan, np.nan]))
    assert not ok and 'apagada' in msg


def test_paro_y_falla_apagan_todas(cargar):
    ctrl, planta = _armar_apagado(cargar)
    _sim(ctrl, planta, 0.0, 0.5)
    assert ctrl.energizar('Joint_1', True)[0]
    assert ctrl.energizar('Joint_2', True)[0]
    ctrl.paro('prueba')
    assert not ctrl.energizada.any()
    ctrl.liberar_paro()
    ctrl.habilitar()
    assert not ctrl.energizada.any()


def test_no_se_enciende_deshabilitado_ni_en_movimiento(cargar):
    ctrl, planta = _armar_apagado(cargar)
    _sim(ctrl, planta, 0.0, 0.5)
    ctrl.deshabilitar()
    ok, msg = ctrl.energizar('Joint_1', True)
    assert not ok and 'habilítalo' in msg
    ctrl.habilitar()
    ctrl.energizar('Joint_1', True)
    ctrl.mover(np.radians([30.0, np.nan, np.nan, np.nan, np.nan]), 20.0)
    _sim(ctrl, planta, 0.5, 0.2)
    ok, msg = ctrl.energizar('Joint_2', True)
    assert not ok and 'quieto' in msg
    assert not ctrl.energizar('Joint_9', True)[0]


def test_servo_apagado_no_recibe_mando(cargar):
    ctrl, planta = _armar_apagado(cargar)
    _sim(ctrl, planta, 0.0, 0.5)
    k5 = ctrl.nombres.index('Joint_5')
    ctrl.pos_publicar[k5] = True              # como si ya tuviera objetivo
    m = ctrl.paso(0.6)
    assert not m.publicar[k5]
    ctrl.energizar('Joint_5', True)
    m = ctrl.paso(0.61)
    assert m.publicar[k5]


def test_por_defecto_arrancan_encendidas(cargar):
    from control_adrc_rover.nucleo.controlador import Controlador
    cfg = cargar('sim')
    ctrl = Controlador(cfg, None, log=lambda s: None)
    assert ctrl.energizada.all()
    assert cargar('real').lazo['arrancar_apagadas'] is True
