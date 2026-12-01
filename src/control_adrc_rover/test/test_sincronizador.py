"""Medición por Float64 de cada articulación (sustituye a
arm_feedback_translator) y su configuración."""

import math

import numpy as np
import pytest

from control_adrc_rover.nucleo import config as C
from control_adrc_rover.nucleo.sincronizador import SincronizadorEstado


def test_paso_cuando_llegan_todas():
    s = SincronizadorEstado(3, espera=0.005, edad_max=0.02)
    assert not s.recibir(0, 1.0, 0.000)
    assert not s.recibir(1, 2.0, 0.001)
    assert s.recibir(2, 3.0, 0.002)
    assert s.tomar(0.002).tolist() == [1.0, 2.0, 3.0]
    assert not s.nuevo.any()
    # una muestra repetida de la misma articulación no completa el juego
    assert not s.recibir(0, 1.1, 0.003)
    assert not s.recibir(0, 1.2, 0.004)


def test_no_hay_paso_si_una_nunca_llega():
    """El traductor viejo publicaba 0.0: aquí no se ejecuta el lazo."""
    s = SincronizadorEstado(2, espera=0.005, edad_max=0.02)
    s.recibir(0, 1.0, 0.0)
    assert not s.vencido(1.0)
    assert s.nunca_llegaron() == [1]
    assert s.t_mas_viejo() is None
    assert s.faltantes(1.0) == [0, 1]       # J0 ya vieja, J1 nunca llegó


def test_vencido_usa_el_ultimo_valor_de_las_atrasadas():
    s = SincronizadorEstado(2, espera=0.005, edad_max=0.02)
    s.recibir(0, 1.0, 0.000)
    s.recibir(1, 2.0, 0.001)
    s.tomar(0.001)
    s.recibir(0, 1.5, 0.006)                 # J1 se atrasa
    assert not s.vencido(0.008)              # aún dentro de la espera
    assert s.vencido(0.0115)                 # J1 tiene 10.5 ms: reciente
    assert s.tomar(0.0115).tolist() == [1.5, 2.0]


def test_atrasada_vieja_no_ejecuta_y_el_watchdog_la_ve():
    s = SincronizadorEstado(2, espera=0.005, edad_max=0.02)
    s.recibir(0, 1.0, 0.000)
    s.recibir(1, 2.0, 0.000)
    s.tomar(0.0)
    for k in range(1, 10):                   # sólo llega J0
        s.recibir(0, 1.0, 0.01 * k)
    assert s.faltantes(0.09) == [1]
    assert not s.vencido(0.09)
    assert s.t_mas_viejo() == pytest.approx(0.0)   # edad 90 ms -> watchdog


def test_periodo_medio():
    s = SincronizadorEstado(1, espera=0.0, edad_max=1.0)
    for k in range(200):
        s.recibir(0, 0.0, 0.02 * k)
        s.tomar(0.02 * k)
    assert s.periodo_medio == pytest.approx(0.02, rel=1e-6)
    s.recibir(0, 0.0, 10.0)                  # un corte de varios segundos
    s.tomar(10.0)
    assert s.periodo_medio == pytest.approx(0.02, rel=1e-6)


# --------------------------------------------------------------------------
def test_real_lee_arm_feedback_en_grados(cargar):
    cfg = cargar('real')
    assert cfg.interfaz['tipo_estado'] == 'float64_por_articulacion'
    assert cfg.interfaz['unidad_estado'] == 'deg'
    topicos = [C.topico_estado_de(cfg, a) for a in cfg.articulaciones
               if a.requiere_medicion]
    assert topicos == [f'/arm_feedback/joint{n}_deg' for n in (1, 2, 3, 4)]


def test_topico_propio_y_patron_por_nombre(cargar):
    cfg = cargar('real', extra={
        'interfaz': {'patron_topico_estado': '/fb/{articulacion}'},
        'articulaciones': {'Joint_2': {'topico_estado': '/otro/j2'}}})
    j1, j2 = cfg.articulacion('Joint_1'), cfg.articulacion('Joint_2')
    assert C.topico_estado_de(cfg, j1) == '/fb/Joint_1'
    assert C.topico_estado_de(cfg, j2) == '/otro/j2'


def test_topicos_repetidos_se_rechazan(cargar):
    with pytest.raises(C.ErrorConfig, match='mismo'):
        cargar('real', extra={'interfaz': {'patron_topico_estado': '/fb'}})


@pytest.mark.parametrize('extra', [
    {'interfaz': {'tipo_estado': 'otro'}},
    {'interfaz': {'unidad_estado': 'grados'}},
    {'interfaz': {'espera_max_estado': -1.0}},
    {'interfaz': {'patron_topico_estado': '/fb/{m}'}},
])
def test_interfaz_estado_invalida(cargar, extra):
    with pytest.raises(C.ErrorConfig):
        cargar('real', extra=extra)


def test_sim_sigue_con_joint_state(cargar):
    assert cargar('sim').interfaz['tipo_estado'] == 'joint_state'


def test_ganancias_del_real_cargan(cargar):
    """config/ajustes/principal_real.yaml (copiado de la Jetson)."""
    import os
    from conftest import PAQUETE
    aj = C.leer_yaml(os.path.join(PAQUETE, 'config', 'ajustes',
                                  'principal_real.yaml'))
    cfg = cargar('real', extra=aj)
    j1, j2 = cfg.articulacion('Joint_1'), cfg.articulacion('Joint_2')
    assert j1.encoder == j2.encoder == 'incremental'
    assert j1.sintonia.wn == pytest.approx(0.85)
    assert (j1.alfa, j1.beta) == pytest.approx((0.5925, 0.9745))
    assert j1.armadura == pytest.approx(0.4605)
    assert j1.friccion_coulomb == pytest.approx(0.2835)
    assert math.isclose(j1.limite_mando, 5.0)
    assert np.isclose(j2.sintonia.eps, 0.2)


def test_real_republica_joint_states(cargar):
    cfg = cargar('real')
    assert cfg.interfaz['topico_publicar_estado'] == '/joint_states'
    assert cargar('sim').interfaz['topico_publicar_estado'] == ''


def test_republicar_en_un_topico_de_medicion_se_rechaza(cargar):
    with pytest.raises(C.ErrorConfig, match='topico_publicar_estado'):
        cargar('real', extra={'interfaz': {
            'topico_publicar_estado': '/arm_feedback/joint1_deg'}})
