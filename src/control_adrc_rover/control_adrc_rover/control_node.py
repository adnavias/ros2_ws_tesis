"""Nodo ROS 2 del control del brazo (lifecycle node "adrc_simple").

Capa delgada sobre nucleo.controlador.Controlador: lee la configuración
(perfil de brazo + plataforma + ajustes guardados), conecta tópicos,
servicios y acciones, y ejecuta el lazo en cada medición nueva.

Ciclo de vida (configure / activate / deactivate / cleanup). Con
`autoarranque: true` (por defecto) el nodo se configura y activa solo,
así que funciona igual que antes sin ninguna interfaz:
    ros2 launch control_adrc_rover brazo.launch.py sim:=true

Hilos. Se usa un MultiThreadedExecutor con grupos de callbacks separados:
    - medición + lazo (exclusivo): cada JointState (o cada juego completo
      de Float64 por articulación) ejecuta un paso,
    - watchdog (exclusivo, 100 Hz): medición perdida y heartbeat,
    - servicios, acciones, objetivos y parámetros (reentrante): el
      replaneo y el autotuning nunca bloquean el lazo.

Interfaces (prefijo ~ = /adrc_simple/):
    Tópicos de entrada
        <interfaz.topico_estado>       sensor_msgs/JointState  medición [rad]
          o, con interfaz.tipo_estado float64_por_articulacion,
        <interfaz.patron_topico_estado> std_msgs/Float64 por articulación
          (p. ej. /arm_feedback/joint1_deg [°] del robot real; sustituye al
          nodo arm_feedback_translator)
        /brazo/objetivo_deg            std_msgs/Float64MultiArray [°] (+ %)
        /brazo/objetivo_nombres_deg    sensor_msgs/JointState  nombres + [°]
                                       (velocity[0] opcional = %)
        /target_joint_states           sensor_msgs/JointState  [rad] (heredado)
        /brazo/paro_emergencia         std_msgs/Bool (true = paro)
        /brazo/interfaz/heartbeat      std_msgs/Empty (modo calibración)
        /brazo/energizar               std_msgs/String "Joint_2=on",
                                       "Joint_2=off", "todas=off"
    Tópicos de salida
        mando (según interfaz.tipo_mando), ~/estado (EstadoControl),
        /brazo/paro_emergencia/estado  std_msgs/Bool latched
        ~/error_deg/<J>, ~/state, ~/reference (diagnóstico heredado)
    Servicios
        ~/habilitar (SetBool), ~/paro_emergencia (Trigger),
        ~/liberar_paro (Trigger), ~/modo_calibracion (SetBool),
        ~/cargar_perfil (CargarPerfil), ~/guardar_configuracion
        (GuardarConfiguracion), ~/estimar_modo (Trigger),
        ~/configuracion (Configuracion), ~/comando (Comando: detener,
        fijar_cero, reiniciar_ise, probar, analizar)
    Acciones
        ~/mover_a (MoverA), ~/autotune (Autotune)
    Parámetros dinámicos (validados)
        Ganancias: <J>.sintonia (polos | zeta), <J>.polos, <J>.wn,
        <J>.zeta, <J>.eps, sintonia.predeterminada
        Calibración: <J>.beta, <J>.alfa, <J>.armadura, <J>.alfa_gravedad,
        <J>.friccion_coulomb
        Límites: <J>.limite_mando, <J>.limite_mando_inf [A],
        <J>.velocidad_max, <J>.velocidad_min [rad/s], <J>.aceleracion_max,
        <J>.limitar_velocidad, <J>.posicion_min, <J>.posicion_max [rad,
        URDF; ±inf = sin límite], <J>.limitar_posicion, limites.habilitados
        Movimiento: velocidad_pct_defecto (1..100), trayectoria.modo,
        trayectoria.duracion_defecto, trayectoria.velocidad_movimiento
        [rad/s, 0 = automática], trayectoria.generar
        Seguridad: seguridad.watchdog, seguridad.alargar_por_corriente,
        seguridad.limitar_error, seguridad.error_max_deg,
        seguridad.accion_error, seguridad.limitar_pendiente,
        seguridad.filtrar_saltos, seguridad.paro_accion,
        supervisor.habilitado
        Conformador: shaper.tipo, shaper.frecuencia_hz,
        shaper.amortiguamiento, shaper.tolerancia_ei

Autor: Adán Medina Covarrubias
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from collections import deque
from typing import Dict, List, Optional

import numpy as np
import rclpy
import yaml
from rcl_interfaces.msg import (FloatingPointRange, ParameterDescriptor,
                                SetParametersResult)
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import (MutuallyExclusiveCallbackGroup,
                                   ReentrantCallbackGroup)
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Empty, Float64, Float64MultiArray, String
from std_srvs.srv import SetBool, Trigger

from control_adrc_interfaces.action import Autotune as AutotuneAccion
from control_adrc_interfaces.action import MoverA
from control_adrc_interfaces.msg import EstadoControl
from control_adrc_interfaces.srv import (CargarPerfil, Comando,
                                         Configuracion, GuardarConfiguracion)
from control_adrc_rover.nucleo import config as cfgmod
from control_adrc_rover.nucleo.autotune import Autotune
from control_adrc_rover.nucleo.controlador import Controlador
from control_adrc_rover.nucleo.gpi import (MODOS_SINTONIA, Sintonia,
                                           analizar_robustez)
from control_adrc_rover.nucleo.shaper import estimar_modo
from control_adrc_rover.nucleo.sincronizador import SincronizadorEstado
from control_adrc_rover.rutas import ruta_ajustes, ruta_capa

try:  # rclpy de Humble trae lifecycle; si no, se emula con un Node normal
    from rclpy.lifecycle import Node as NodoBase
    from rclpy.lifecycle import State, TransitionCallbackReturn
    HAY_LIFECYCLE = True
except ImportError:  # pragma: no cover
    from rclpy.node import Node as NodoBase
    State = object
    HAY_LIFECYCLE = False

    class TransitionCallbackReturn:  # noqa: D101
        SUCCESS = 'success'
        FAILURE = 'failure'
        ERROR = 'error'

# Rangos válidos de los parámetros editables por articulación
RANGOS = {'beta': (0.05, 1.5), 'alfa': (0.05, 20.0), 'armadura': (0.0, 20.0),
          'alfa_gravedad': (0.0, 3.0), 'friccion_coulomb': (0.0, 5.0),
          'limite_mando': (0.01, 1e9), 'limite_mando_inf': (-1e9, -0.01)}
CAMPOS_ARTICULACION = tuple(RANGOS)
# Campos que definen la sintonía del GPI. Si en una misma llamada llegan
# varios de una articulación se combinan: `polos` pasa a modo polos,
# wn/zeta/eps pasan a modo zeta, y `sintonia` elige el
# modo explícitamente (los valores que no lleguen se toman de la vista
# equivalente de la sintonía actual).
# Lo que se puede editar de la plataforma desde la interfaz (se guarda en
# el archivo de ajustes de esa plataforma y se aplica al reiniciar).
EDITABLE_INTERFAZ = {
    'tipo_estado': str, 'topico_estado': str,
    'patron_topico_estado': str, 'unidad_estado': str,
    'espera_max_estado': float, 'topico_publicar_estado': str,
    'qos_estado_best_effort': bool,
    'tipo_mando': str, 'patron_topico_mando': str,
    'topico_mando_unico': str, 'topico_imu': str,
    'usar_stamp_medicion': bool,
}
EDITABLE_ARTICULACION = {
    'signo': float, 'encoder': str, 'offset_absoluto': float,
    'postura_encendido_urdf': float, 'nombre_en_estado': str,
    'nombre_en_mando': str, 'unidad_posicion': str,
}
CAMPOS_SINTONIA = ('sintonia', 'polos', 'wn', 'zeta', 'eps')
# Límites de movimiento por articulación (se combinan por articulación)
CAMPOS_LIM_POS = ('posicion_min', 'posicion_max', 'limitar_posicion')
CAMPOS_LIM_VEL = ('velocidad_min', 'velocidad_max', 'aceleracion_max',
                  'limitar_velocidad')
# Interruptores de seguridad: parámetro -> atributo del controlador
INTERRUPTORES = {'seguridad.watchdog': 'watchdog_on',
                 'seguridad.alargar_por_corriente': 'alargar_por_corriente',
                 'seguridad.limitar_error': 'limitar_error',
                 'seguridad.limitar_pendiente': 'limitar_pendiente',
                 'seguridad.filtrar_saltos': 'filtrar_saltos',
                 'trayectoria.generar': 'generar_trayectoria'}
GRAD2 = (180.0 / math.pi) ** 2


class _DumperAjustes(yaml.SafeDumper):
    """Dicts en bloque y listas en una línea ([8.0, 8.0, 32.0, 32.0])."""


_DumperAjustes.add_representer(
    list, lambda d, v: d.represent_sequence('tag:yaml.org,2002:seq', v,
                                            flow_style=True))


class NodoControl(NodoBase):
    """Lifecycle node del control del brazo."""

    def __init__(self) -> None:
        """Declara parámetros base y crea las interfaces permanentes."""
        super().__init__('adrc_simple')
        self.declare_parameter('brazo', 'principal')
        self.declare_parameter('plataforma', 'sim')
        self.declare_parameter('archivo_ajustes', '')
        self.declare_parameter('montadas', 0)
        self.declare_parameter('estados', '')
        self.declare_parameter('autoarranque', True)

        self.lock = threading.RLock()
        self.lock_plan = threading.Lock()
        self.cb_lazo = MutuallyExclusiveCallbackGroup()
        self.cb_watchdog = MutuallyExclusiveCallbackGroup()
        self.cb_srv = ReentrantCallbackGroup()

        self.cfg: Optional[cfgmod.ConfigBrazo] = None
        self.ctrl: Optional[Controlador] = None
        self._rutas: Dict[str, str] = {}
        self.archivo_ajustes = ''
        self.nombre_plataforma = ''
        self.plataforma = ''
        self.activo = False
        self.modo_calibracion = False
        self.t_heartbeat = time.monotonic()
        self.t_rx: Optional[float] = None
        self.autotune: Optional[Autotune] = None
        self._recursos: List = []
        self._param_dinamicos: List[str] = []
        self._idx_estado: Optional[np.ndarray] = None
        self._nombres_msg: Optional[tuple] = None
        # Medición por Float64 de cada articulación (tipo_estado
        # float64_por_articulacion)
        self._sinc: Optional[SincronizadorEstado] = None
        self._pub_js = None
        self._nombres_js: List[str] = []
        self._topicos_estado: List[str] = []
        self._escala_estado = 1.0
        self._faltan_reportadas: set = set()
        self._aviso_periodo = 0.0
        self._n_diag = 1
        self._k_paso = 0
        self._imu: deque = deque(maxlen=4000)
        self._ultimo_log = 0.0
        self.version_config = 0
        self._detenciones = 0
        self._prueba = {'activa': False, 'texto': '', 'parar': False}

        qos_latch = QoSProfile(depth=1,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL,
                               reliability=ReliabilityPolicy.RELIABLE)
        self.pub_paro = self.create_publisher(
            Bool, '/brazo/paro_emergencia/estado', qos_latch)
        self.pub_paro.publish(Bool(data=False))
        self.create_subscription(Bool, '/brazo/paro_emergencia',
                                 self._cb_paro_topico, 10,
                                 callback_group=self.cb_srv)
        self.create_subscription(String, '/brazo/energizar',
                                 self._cb_energizar, 10,
                                 callback_group=self.cb_srv)
        srv = [
            (SetBool, '~/habilitar', self._srv_habilitar),
            (Trigger, '~/paro_emergencia', self._srv_paro),
            (Trigger, '~/liberar_paro', self._srv_liberar),
            (SetBool, '~/modo_calibracion', self._srv_calibracion),
            (CargarPerfil, '~/cargar_perfil', self._srv_cargar_perfil),
            (GuardarConfiguracion, '~/guardar_configuracion',
             self._srv_guardar),
            (Trigger, '~/estimar_modo', self._srv_estimar_modo),
            (Configuracion, '~/configuracion', self._srv_configuracion),
            (Comando, '~/comando', self._srv_comando),
        ]
        for tipo, nombre, cb in srv:
            self.create_service(tipo, nombre, cb, callback_group=self.cb_srv)
        self._accion_mover = ActionServer(
            self, MoverA, '~/mover_a', execute_callback=self._exec_mover,
            goal_callback=self._goal_ok, cancel_callback=self._cancel_ok,
            callback_group=self.cb_srv)
        self._accion_autotune = ActionServer(
            self, AutotuneAccion, '~/autotune',
            execute_callback=self._exec_autotune,
            goal_callback=self._goal_ok, cancel_callback=self._cancel_ok,
            callback_group=self.cb_srv)
        self.add_on_set_parameters_callback(self._on_set_params)
        self.create_timer(0.01, self._cb_watchdog,
                          callback_group=self.cb_watchdog)
        if not HAY_LIFECYCLE:
            self.get_logger().warning(
                'rclpy sin soporte lifecycle: se emula configure/activate')

    # ==================================================================
    # Ciclo de vida
    # ==================================================================
    def on_configure(self, state: State) -> TransitionCallbackReturn:
        """Carga la configuración, el modelo y crea la interfaz."""
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        try:
            brazo = str(gp('brazo'))
            perfil = ruta_capa(brazo, 'brazos')
            plataforma = ruta_capa(str(gp('plataforma')), 'plataformas')
            nombre_plat = ''
            if plataforma:
                nombre_plat = str(cfgmod.leer_yaml(plataforma).get(
                    'plataforma') or os.path.splitext(
                        os.path.basename(plataforma))[0])
            ajustes = str(gp('archivo_ajustes')) or ''
            nombre_brazo = cfgmod.leer_yaml(perfil).get('nombre', brazo)
            lectura = ajustes
            if not ajustes:
                # Cada plataforma tiene su archivo: lo afinado en Gazebo
                # no se aplica al robot real.
                ajustes = ruta_ajustes(nombre_brazo, nombre_plat or 'sin')
                lectura = ajustes
                viejo = ruta_ajustes(nombre_brazo)
                if (not os.path.isfile(ajustes) and nombre_plat == 'sim'
                        and os.path.isfile(viejo)):
                    lectura = viejo
                    self.get_logger().info(
                        f'Se cargan los ajustes del formato viejo {viejo}; '
                        f'al guardar se escribirán en {ajustes}')
            self.archivo_ajustes = ajustes
            self._rutas = {'perfil': perfil, 'plataforma': plataforma,
                           'ajustes': lectura}
            self.nombre_plataforma = nombre_plat or 'sin plataforma'
            estados = cfgmod.parsear_estados(str(gp('estados')))
            cfg = cfgmod.cargar(perfil, plataforma, lectura,
                                int(gp('montadas')), estados)
            modelo = None
            try:
                from control_adrc_rover.nucleo.modelo import ModeloBrazo
                modelo = ModeloBrazo(cfg.urdf, cfg)
                self.get_logger().info(
                    f'Modelo dinámico: {cfg.urdf} | coordenadas libres '
                    f'{modelo.nombres}')
            except cfgmod.ErrorConfig:
                raise
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(
                    f'No se pudo cargar el modelo (Pinocchio/URDF): {exc}. '
                    f'Se sigue con inercia constante y sin gravedad.')
            ctrl = Controlador(cfg, modelo, log=self.get_logger().info,
                               aviso=self.get_logger().warning)
        except cfgmod.ErrorConfig as exc:
            self.get_logger().error(f'Configuración inválida: {exc}')
            return TransitionCallbackReturn.FAILURE
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Error al configurar: {exc}')
            return TransitionCallbackReturn.FAILURE
        with self.lock:
            self.cfg, self.ctrl = cfg, ctrl
            self._idx_estado = None
            self.t_rx = None
        self.plataforma = self.nombre_plataforma
        self._crear_interfaz(cfg)
        self._declarar_dinamicos(cfg)
        self.version_config += 1
        self.get_logger().info(
            f'Configurado: brazo "{cfg.nombre}" | {cfg.resumen()} | '
            f'archivos {cfg.archivos}')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        """Empieza a procesar mediciones (el cero se fija con la primera)."""
        self.activo = True
        self.get_logger().info(
            f'Activo a {self.cfg.lazo["frecuencia_control"]:.0f} Hz; esperando '
            f'medición en {self._descripcion_estado()}')
        return (super().on_activate(state) if HAY_LIFECYCLE
                else TransitionCallbackReturn.SUCCESS)

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        """Deja de controlar (mando cero) sin destruir la configuración."""
        self.activo = False
        with self.lock:
            if self.ctrl is not None:
                self.ctrl.deshabilitar('nodo desactivado')
                if self.autotune and not self.autotune.terminado:
                    self.autotune.cancelar('nodo desactivado')
                self._publicar_cero()
        return (super().on_deactivate(state) if HAY_LIFECYCLE
                else TransitionCallbackReturn.SUCCESS)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        """Destruye la interfaz dependiente del perfil."""
        self._destruir_interfaz()
        with self.lock:
            self.cfg, self.ctrl = None, None
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        """Mando cero al apagar."""
        self.activo = False
        with self.lock:
            if self.ctrl is not None:
                self._publicar_cero()
        return TransitionCallbackReturn.SUCCESS

    def _transicion(self, nombre: str) -> None:
        """Ejecuta la transición lifecycle `nombre` (configure, activate,
        deactivate, cleanup); sin lifecycle llama al callback directo."""
        trigger = getattr(self, f'trigger_{nombre}', None) if HAY_LIFECYCLE \
            else None
        if trigger is not None:
            trigger()
        else:
            getattr(self, f'on_{nombre}')(None)

    def arrancar(self) -> None:
        """configure + activate (autoarranque)."""
        self._transicion('configure')
        if self.ctrl is not None:
            self._transicion('activate')

    # ==================================================================
    # Interfaz dependiente del perfil
    # ==================================================================
    def _crear_interfaz(self, cfg: cfgmod.ConfigBrazo) -> None:
        itf = cfg.interfaz
        ctrl = self.ctrl
        r = self._recursos
        qos = (qos_profile_sensor_data if itf['qos_estado_best_effort']
               else QoSProfile(depth=10))
        self._sinc = None
        self._pub_js = None
        self._topicos_estado = []
        self._faltan_reportadas = set()
        if itf['tipo_estado'] == 'float64_por_articulacion':
            # Un Float64 por articulación medida (sustituye al nodo
            # arm_feedback_translator): se juntan aquí, sin re-publicar.
            f_ctrl = float(cfg.lazo['frecuencia_control'])
            espera = float(itf['espera_max_estado']) or 1.0 / f_ctrl
            edad_max = max(float(cfg.seguridad['watchdog_congelar']),
                           2.0 / f_ctrl)
            self._sinc = SincronizadorEstado(len(ctrl.k_med), espera,
                                             edad_max)
            self._escala_estado = (math.pi / 180.0 if
                                   itf['unidad_estado'] == 'deg' else 1.0)
            for j, k in enumerate(ctrl.k_med):
                a_cfg = cfg.articulacion(ctrl.movibles[k].nombre)
                topico = cfgmod.topico_estado_de(cfg, a_cfg)
                self._topicos_estado.append(topico)
                r.append(self.create_subscription(
                    Float64, topico,
                    lambda msg, j=j: self._cb_estado_float(j, msg), qos,
                    callback_group=self.cb_lazo))
            r.append(self.create_timer(1.0 / f_ctrl, self._cb_sincronizar,
                                       callback_group=self.cb_lazo))
            if itf.get('topico_publicar_estado'):
                self._pub_js = self.create_publisher(
                    JointState, itf['topico_publicar_estado'], 10)
                r.append(self._pub_js)
                self._nombres_js = [ctrl.movibles[k].nombre_en_estado
                                    for k in ctrl.k_med]
        else:
            r.append(self.create_subscription(
                JointState, itf['topico_estado'], self._cb_estado, qos,
                callback_group=self.cb_lazo))
        if itf.get('topico_objetivo_deg'):
            r.append(self.create_subscription(
                Float64MultiArray, itf['topico_objetivo_deg'],
                self._cb_objetivo_deg, 10, callback_group=self.cb_srv))
        if itf.get('topico_objetivo_rad'):
            r.append(self.create_subscription(
                JointState, itf['topico_objetivo_rad'],
                self._cb_objetivo_rad, 10, callback_group=self.cb_srv))
        if itf.get('topico_objetivo_nombres_deg'):
            r.append(self.create_subscription(
                JointState, itf['topico_objetivo_nombres_deg'],
                self._cb_objetivo_nombres, 10, callback_group=self.cb_srv))
        if itf.get('topico_heartbeat'):
            r.append(self.create_subscription(
                Empty, itf['topico_heartbeat'], self._cb_heartbeat, 10,
                callback_group=self.cb_srv))
        if itf.get('topico_imu'):
            r.append(self.create_subscription(
                Imu, itf['topico_imu'], self._cb_imu,
                qos_profile_sensor_data, callback_group=self.cb_srv))

        # Mando
        self.tipo_mando = itf['tipo_mando']
        art_crudo = cfg.crudo.get('articulaciones', {})
        destinos = []
        if self.tipo_mando == 'float64_por_articulacion':
            self.pubs_mando = []
            for a in ctrl.movibles:
                topico = (art_crudo.get(a.nombre, {}) or {}).get(
                    'topico_mando') or itf['patron_topico_mando'].format(
                        articulacion=a.nombre_en_mando)
                pub = self.create_publisher(Float64, topico, 10)
                self.pubs_mando.append(pub)
                r.append(pub)
                destinos.append(topico)
        else:
            tipo = (Float64MultiArray if self.tipo_mando ==
                    'float64_multiarray' else JointState)
            self.pub_mando = self.create_publisher(
                tipo, itf['topico_mando_unico'], 10)
            r.append(self.pub_mando)
            destinos.append(itf['topico_mando_unico'])

        # Diagnóstico
        diag = cfg.diagnostico
        self.pub_estado = self.create_publisher(EstadoControl, '~/estado', 10)
        r.append(self.pub_estado)
        self.diag_heredado = bool(diag['publicar'])
        if self.diag_heredado:
            self.pubs_error = [self.create_publisher(
                Float64, f'~/error_deg/{n}', 10) for n in ctrl.nombres]
            self.pub_state = self.create_publisher(JointState, '~/state', 10)
            self.pub_ref = self.create_publisher(JointState, '~/reference',
                                                 10)
            r.extend(self.pubs_error + [self.pub_state, self.pub_ref])
        f_ctrl = float(cfg.lazo['frecuencia_control'])
        self._n_diag = max(1, int(round(f_ctrl / float(diag['frecuencia']))))
        self.periodo_log = float(diag['periodo_log'])
        self.get_logger().info(
            f'Interfaz: estado <- {self._descripcion_estado()} | mando '
            f'({self.tipo_mando}) -> {destinos} | objetivos <- '
            f'{itf.get("topico_objetivo_deg")} [°], '
            f'{itf.get("topico_objetivo_nombres_deg")} [nombres, °], '
            f'{itf.get("topico_objetivo_rad")} [rad]')

    def _destruir_interfaz(self) -> None:
        for rec in self._recursos:
            try:
                if hasattr(rec, 'topic_name') and hasattr(rec, 'publish'):
                    self.destroy_publisher(rec)
                else:
                    self.destroy_subscription(rec)
            except Exception:  # noqa: BLE001
                pass
        self._recursos = []
        for nombre in self._param_dinamicos:
            try:
                self.undeclare_parameter(nombre)
            except Exception:  # noqa: BLE001
                pass
        self._param_dinamicos = []

    # ==================================================================
    # Parámetros dinámicos
    # ==================================================================
    def _declarar(self, nombre: str, valor, descripcion: str,
                  rango=None) -> None:
        desc = ParameterDescriptor(description=descripcion)
        if rango is not None:
            desc.floating_point_range = [FloatingPointRange(
                from_value=float(rango[0]), to_value=float(rango[1]),
                step=0.0)]
        if self.has_parameter(nombre):
            self.undeclare_parameter(nombre)
        self.declare_parameter(nombre, valor, desc)
        self._param_dinamicos.append(nombre)

    def _declarar_dinamicos(self, cfg: cfgmod.ConfigBrazo) -> None:
        c = self.ctrl
        self._cargando_params = True
        try:
            self._declarar('velocidad_pct_defecto', float(c.pct_defecto),
                           '% de velocidad por defecto (100 % = '
                           'trayectoria.velocidad_movimiento)',
                           (c.pct_min, c.pct_max))
            self._declarar('trayectoria.modo', c.modo_tray,
                           'velocidad (%) | tiempo (s)')
            self._declarar('trayectoria.duracion_defecto',
                           float(c.duracion_defecto),
                           'Duración por defecto en modo tiempo [s]',
                           (c.traj.t_min, c.duracion_max))
            self._declarar('trayectoria.velocidad_movimiento',
                           float(c.v_mov_pedida),
                           'Velocidad del 100 % [rad/s] (0 = automática: la '
                           'menor velocidad máxima de las activas)',
                           (0.0, 1000.0))
            self._declarar('sintonia.predeterminada',
                           str(cfg.ganancias['predeterminada']),
                           'Vista de ganancias de Inicio: polos | zeta')
            self._declarar('limites.habilitados', bool(c.limites_on),
                           'false: sin límites de velocidad ni posición')
            for nombre, attr in INTERRUPTORES.items():
                self._declarar(nombre, bool(getattr(c, attr)),
                               f'Interruptor de seguridad ({attr})')
            self._declarar('seguridad.error_max_deg',
                           math.degrees(c.error_max),
                           'Error de seguimiento máximo [°]', (0.5, 360.0))
            self._declarar('seguridad.accion_error', str(c.accion_error),
                           'sostener | sin_corriente')
            self._declarar('seguridad.paro_accion', str(c.paro_accion),
                           'sin_corriente | congelar')
            for k, a in enumerate(c.movibles):
                n = a.nombre
                self._declarar(f'{n}.velocidad_max', float(c.v_lim_pos[k]),
                               'Velocidad máxima positiva [rad/s]',
                               (1e-3, 1000.0))
                self._declarar(f'{n}.velocidad_min', float(-c.v_lim_neg[k]),
                               'Velocidad máxima negativa [rad/s] (< 0)',
                               (-1000.0, -1e-3))
                self._declarar(f'{n}.aceleracion_max', float(c.a_lim[k]),
                               'Aceleración máxima [rad/s^2]', (1e-3, 1e4))
                self._declarar(f'{n}.limitar_velocidad',
                               bool(c.limitar_vel[k]),
                               'Usar los límites de velocidad y aceleración')
                self._declarar(f'{n}.posicion_min', float(c.pos_min[k]),
                               'Límite inferior de posición [rad, URDF] '
                               '(-inf = sin límite)')
                self._declarar(f'{n}.posicion_max', float(c.pos_max[k]),
                               'Límite superior de posición [rad, URDF] '
                               '(inf = sin límite)')
                self._declarar(f'{n}.limitar_posicion',
                               bool(c.limitar_pos[k]),
                               'Usar los límites de posición (y paredes)')
            for g, k in enumerate(c.k_gpi):
                a = c.movibles[k]
                n = a.nombre
                st = c.gpi.sintonias[g]
                self._declarar(f'{n}.sintonia', st.modo,
                               'Cómo se eligen las ganancias: polos | zeta')
                self._declarar(f'{n}.polos', [float(p) for p in st.polos],
                               'Polos reales λ1..λ4 del GPI [rad/s] '
                               '(modo polos)')
                self._declarar(f'{n}.wn', float(st.wn),
                               'Ancho de banda del lazo [rad/s] (modo zeta)')
                self._declarar(f'{n}.zeta', float(st.zeta),
                               'Amortiguamiento (modo zeta)')
                self._declarar(f'{n}.eps', float(st.eps),
                               'wn / w_observador (modo zeta)')
                self._declarar(f'{n}.beta', float(c.beta[g]),
                               'Margen de inercia (control con beta*M)',
                               RANGOS['beta'])
                self._declarar(f'{n}.alfa', float(c.alfa[g]),
                               'Escala de la inercia de los eslabones',
                               (0.05, 20.0))
                self._declarar(f'{n}.armadura', float(c.armadura[g]),
                               'Armadura (inercia del rotor) [kg m^2]',
                               (0.0, 20.0))
                self._declarar(f'{n}.alfa_gravedad', float(c.alfa_g[g]),
                               'Escala de la gravedad', (0.0, 3.0))
                self._declarar(f'{n}.friccion_coulomb', float(c.fc[g]),
                               'Compensación de fricción [A o N·m]',
                               (0.0, 5.0))
                self._declarar(f'{n}.limite_mando', float(c.limite[g]),
                               'Máximo del mando [A o N·m]',
                               (0.01, self._limite_max(a)))
                self._declarar(f'{n}.limite_mando_inf',
                               float(c.limite_inf[g]),
                               'Mínimo del mando [A o N·m] (< 0)',
                               (-self._limite_max(a), -0.01))
            sh = cfg.shaper
            self._declarar('shaper.tipo', str(sh['tipo']),
                           'ninguno | zv | zvd | ei')
            self._declarar('shaper.frecuencia_hz', float(sh['frecuencia_hz']),
                           'Frecuencia del modo [Hz]', (0.05, 50.0))
            self._declarar('shaper.amortiguamiento',
                           float(sh['amortiguamiento']),
                           'Amortiguamiento del modo', (0.0, 0.9))
            self._declarar('shaper.tolerancia_ei', float(sh['tolerancia_ei']),
                           'Vibración residual tolerada (EI)', (0.0, 0.3))
            self._declarar('supervisor.habilitado',
                           bool(cfg.supervisor['habilitado']),
                           'Supervisor que baja wn si hay sobreimpulso')
            self._sintonias_publicadas = list(c.gpi.sintonias)
            for g, k in enumerate(c.k_gpi):
                for aviso in c.gpi.sintonias[g].advertencias():
                    self.get_logger().warning(f'{c.nombres[k]}: {aviso}')
        finally:
            self._cargando_params = False

    def _limite_max(self, a: cfgmod.Articulacion) -> float:
        """Límite máximo permitido (corriente continua y par del reductor)."""
        motor = (self.cfg.crudo.get('motores', {}) or {}).get(a.motor, {})
        tope = float(motor.get('corriente_continua', a.limite_mando * 1.0))
        par = motor.get('par_continuo_salida')
        if par is not None and a.k_tau > 0:
            tope = min(tope, float(par) / a.k_tau)
        return max(tope, a.limite_mando)

    def _on_set_params(self, params) -> SetParametersResult:
        if getattr(self, '_cargando_params', False):
            return SetParametersResult(successful=True)
        c = self.ctrl
        cambios = []
        sintonias: Dict[str, dict] = {}
        lim_pos: Dict[str, dict] = {}
        lim_vel: Dict[str, dict] = {}
        global_lim = None
        for p in params:
            nombre = p.name
            if nombre in ('brazo', 'plataforma', 'archivo_ajustes',
                          'montadas', 'estados', 'autoarranque',
                          'use_sim_time'):
                continue          # se aplican en el próximo configure
            if c is None:
                return SetParametersResult(
                    successful=False, reason='Nodo sin configurar')
            try:
                if nombre == 'velocidad_pct_defecto':
                    v = float(p.value)
                    if not c.pct_min <= v <= c.pct_max:
                        raise ValueError(f'fuera de [{c.pct_min}, '
                                         f'{c.pct_max}]')
                    cambios.append(lambda v=v: setattr(c, 'pct_defecto', v))
                elif nombre == 'trayectoria.modo':
                    v = str(p.value)
                    if v not in cfgmod.MODOS_TRAYECTORIA:
                        raise ValueError(
                            f'usa uno de {list(cfgmod.MODOS_TRAYECTORIA)}')
                    cambios.append(lambda v=v: setattr(c, 'modo_tray', v))
                elif nombre == 'trayectoria.duracion_defecto':
                    v = float(p.value)
                    if not c.traj.t_min <= v <= c.duracion_max:
                        raise ValueError(f'fuera de [{c.traj.t_min}, '
                                         f'{c.duracion_max}] s')
                    cambios.append(lambda v=v: setattr(
                        c, 'duracion_defecto', v))
                elif nombre == 'trayectoria.velocidad_movimiento':
                    v = float(p.value)
                    if not v >= 0.0:
                        raise ValueError('debe ser >= 0 (0 = automática)')
                    cambios.append(lambda v=v: setattr(c, 'v_mov_pedida', v))
                elif nombre == 'sintonia.predeterminada':
                    v = str(p.value)
                    if v not in MODOS_SINTONIA:
                        raise ValueError(f'usa uno de {list(MODOS_SINTONIA)}')
                    cambios.append(lambda v=v: c.cfg.ganancias.__setitem__(
                        'predeterminada', v))
                elif nombre == 'limites.habilitados':
                    global_lim = bool(p.value)
                elif nombre in INTERRUPTORES:
                    cambios.append(lambda k=INTERRUPTORES[nombre],
                                   v=bool(p.value):
                                   c.configurar_seguridad(**{k: v}))
                elif nombre == 'seguridad.error_max_deg':
                    v = float(p.value)
                    if not v > 0.0:
                        raise ValueError('debe ser > 0')
                    cambios.append(lambda v=v: setattr(c, 'error_max',
                                                       math.radians(v)))
                elif nombre == 'seguridad.accion_error':
                    v = str(p.value)
                    if v not in ('sostener', 'sin_corriente'):
                        raise ValueError('usa sostener | sin_corriente')
                    cambios.append(lambda v=v: setattr(c, 'accion_error', v))
                elif nombre == 'seguridad.paro_accion':
                    v = str(p.value)
                    if v not in cfgmod.PAROS:
                        raise ValueError(f'usa uno de {list(cfgmod.PAROS)}')
                    cambios.append(lambda v=v: setattr(c, 'paro_accion', v))
                elif nombre.startswith('shaper.'):
                    cambios.append(self._cambio_shaper(nombre, p.value))
                elif nombre == 'supervisor.habilitado':
                    cambios.append(lambda v=bool(p.value): setattr(
                        c.supervisor, 'habilitado', v))
                elif '.' in nombre:
                    art, campo = nombre.split('.', 1)
                    if campo in CAMPOS_SINTONIA:
                        sintonias.setdefault(art, {})[campo] = p.value
                    elif campo in CAMPOS_LIM_POS:
                        lim_pos.setdefault(art, {})[campo] = p.value
                    elif campo in CAMPOS_LIM_VEL:
                        lim_vel.setdefault(art, {})[campo] = p.value
                    else:
                        cambios.append(self._cambio_articulacion(
                            art, campo, p.value))
            except (ValueError, KeyError, RuntimeError) as exc:
                return SetParametersResult(successful=False,
                                           reason=f'{nombre}: {exc}')
        for art, campos in sintonias.items():
            try:
                cambios.append(self._cambio_sintonia(art, campos))
            except (ValueError, KeyError, TypeError) as exc:
                return SetParametersResult(successful=False,
                                           reason=f'{art}: {exc}')
        try:
            cambios.extend(self._cambios_limites(lim_pos, lim_vel,
                                                 global_lim))
        except (ValueError, KeyError, TypeError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        with self.lock:
            for aplicar in cambios:
                if aplicar is not None:
                    aplicar()
        self.version_config += 1
        return SetParametersResult(successful=True)

    def _cambios_limites(self, lim_pos: Dict[str, dict],
                         lim_vel: Dict[str, dict], global_lim):
        """Valida los límites de posición y velocidad pedidos.

        Se combinan con los actuales; devuelve las funciones que los
        aplican (no aplica nada si alguno es inválido).
        """
        c = self.ctrl
        cambios = []
        sin_lim = lambda v, signo: (signo * math.inf if v is None or  # noqa
                                    math.isnan(float(v)) else float(v))
        habil = c.limites_on if global_lim is None else global_lim
        for art, campos in lim_pos.items():
            if art not in c.nombres:
                raise KeyError(f'{art} no es una articulación activa')
            k = c.nombres.index(art)
            pmin = sin_lim(campos.get('posicion_min', c.pos_min[k]), -1.0)
            pmax = sin_lim(campos.get('posicion_max', c.pos_max[k]), 1.0)
            lim = bool(campos.get('limitar_posicion', c.limitar_pos[k]))
            if not pmin < pmax:
                raise ValueError(f'{art}: el mínimo de posición debe ser '
                                 f'menor que el máximo')
            if lim and habil:
                self._verificar_dentro(k, pmin, pmax)
            cambios.append(lambda art=art, a=pmin, b=pmax, on=lim:
                           c.fijar_limite_posicion(art, a, b, on))
        for art, campos in lim_vel.items():
            if art not in c.nombres:
                raise KeyError(f'{art} no es una articulación activa')
            k = c.nombres.index(art)
            vmin = float(campos.get('velocidad_min', -c.v_lim_neg[k]))
            vmax = float(campos.get('velocidad_max', c.v_lim_pos[k]))
            amax = float(campos.get('aceleracion_max', c.a_lim[k]))
            lim = bool(campos.get('limitar_velocidad', c.limitar_vel[k]))
            if not (vmax > 0.0 > vmin) or not amax > 0.0:
                raise ValueError(f'{art}: debe cumplirse velocidad mín < 0 < '
                                 f'máx y aceleración > 0')
            cambios.append(lambda art=art, a=vmin, b=vmax, m=amax, on=lim:
                           c.fijar_limite_velocidad(art, a, b, m, on))
        if global_lim is not None:
            if global_lim:
                for k in range(c.n):
                    nom = c.nombres[k]
                    pmin, pmax = c.pos_min[k], c.pos_max[k]
                    lim = c.limitar_pos[k]
                    if nom in lim_pos:
                        continue              # ya se revisó arriba
                    if lim:
                        self._verificar_dentro(k, pmin, pmax)
            cambios.append(lambda v=global_lim:
                           c.fijar_limites_globales(v))
        return cambios

    def _verificar_dentro(self, k: int, pmin: float, pmax: float) -> None:
        """ValueError si la postura actual queda fuera de [pmin, pmax].

        Se cuenta el margen de la pared virtual: encender ese límite daría
        un tirón.
        """
        c = self.ctrl
        if not c.cero_fijado:
            return
        q = float(c.q[k])
        m = float(c.margen[k])
        if q < pmin + m or q > pmax - m:
            off = float(c.offset_usuario()[k])
            raise ValueError(
                f'{c.nombres[k]}: la postura actual '
                f'({math.degrees(q - off):.1f}°) queda fuera del rango '
                f'[{math.degrees(pmin - off):.1f}, '
                f'{math.degrees(pmax - off):.1f}]° (margen '
                f'{math.degrees(m):.1f}°); muévela primero')

    def _cambio_articulacion(self, art: str, campo: str, valor):
        c = self.ctrl
        if art not in c.nombres:
            return None
        a = c.movibles[c.nombres.index(art)]
        if campo in CAMPOS_ARTICULACION:
            v = float(valor)
            lo, hi = RANGOS[campo]
            if not (lo <= v <= hi) or math.isnan(v):
                raise ValueError(f'fuera de [{lo}, {hi}]')
            if campo == 'limite_mando' and v > self._limite_max(a) + 1e-9:
                raise ValueError(f'supera el máximo del motor '
                                 f'({self._limite_max(a):.2f})')
            if campo == 'limite_mando_inf' and \
                    -v > self._limite_max(a) + 1e-9:
                raise ValueError(f'supera el máximo del motor '
                                 f'(-{self._limite_max(a):.2f})')
            if campo == 'beta' and v < 0.6:
                self.get_logger().warning(
                    f'{art}: beta={v} < 0.6; con kappa bajo el lazo pierde '
                    f'amortiguamiento (ver guía)')
            return lambda: c.fijar(art, campo, v)
        raise ValueError(f'campo desconocido "{campo}"')

    def _cambio_sintonia(self, art: str, campos: dict):
        """Nueva sintonía de `art` a partir de los campos que llegaron."""
        c = self.ctrl
        if art not in c.nombres:
            return None
        k = c.nombres.index(art)
        if k not in c.k_gpi:
            raise ValueError('no usa el lazo GPI')
        actual = c.gpi.sintonias[list(c.k_gpi).index(k)].completa()
        modo = campos.get('sintonia')
        if modo is None:
            modo = 'polos' if 'polos' in campos else 'zeta'
        modo = str(modo)
        if modo not in MODOS_SINTONIA:
            raise ValueError(f'sintonia="{modo}" no válida; usa '
                             f'{list(MODOS_SINTONIA)}')
        if modo == 'polos':
            polos = [float(x) for x in campos.get('polos', actual.polos)]
            if len(polos) != 4:
                raise ValueError('se necesitan 4 polos')
            if modo != actual.modo and 'polos' not in campos and \
                    not actual.polos_reales():
                raise ValueError('con zeta < 1 los polos son complejos; '
                                 'escribe los 4 polos reales que quieras')
            nueva = Sintonia.desde_polos(polos)
        else:
            nueva = Sintonia.desde_zeta(
                float(campos.get('wn', actual.wn)),
                float(campos.get('zeta', actual.zeta)),
                float(campos.get('eps', actual.eps)))
        nueva.validar(c.dt_nominal)
        for aviso in nueva.advertencias():
            self.get_logger().warning(f'{art}: {aviso}')

        def aplicar(nueva=nueva):
            c.fijar_sintonia(art, nueva)
            self.get_logger().info(f'{art}: sintonía {nueva.describir()} '
                                   f'(polos {self._texto_polos(nueva)})')
        return aplicar

    @staticmethod
    def _texto_polos(s: Sintonia) -> str:
        """Polos como texto: '8.00, 8.00, ...' o '5.60±5.71j, ...'."""
        partes = []
        for z in s.raices():
            if z.imag < -1e-9:
                continue          # el conjugado ya se escribió con ±
            im = f'±{z.imag:.2f}j' if z.imag > 1e-9 else ''
            partes.append(f'{-z.real:.2f}{im}')
        return ', '.join(partes)

    def _cambio_shaper(self, nombre: str, valor):
        c = self.ctrl
        sh = dict(c.cfg.shaper)
        clave = nombre.split('.', 1)[1]
        if clave == 'tipo':
            if valor not in cfgmod.SHAPERS:
                raise ValueError(f'usa uno de {cfgmod.SHAPERS}')
            sh['tipo'] = valor
        else:
            sh[clave] = float(valor)
        if c.traj.active:
            raise RuntimeError('espera a que el brazo esté quieto')
        return lambda: c.configurar_shaper(sh['tipo'], sh['frecuencia_hz'],
                                           sh['amortiguamiento'],
                                           sh['tolerancia_ei'])

    # ==================================================================
    # Medición y lazo
    # ==================================================================
    def _cb_estado(self, msg: JointState) -> None:
        if not self.activo:
            return
        ctrl = self.ctrl
        if ctrl is None:
            return
        nombres = tuple(msg.name)
        if self._idx_estado is None or nombres != self._nombres_msg:
            buscados = [ctrl.movibles[k].nombre_en_estado
                        for k in ctrl.k_med]
            faltan = [n for n in buscados if n not in nombres]
            if faltan:
                self.get_logger().warning(
                    f'{self.cfg.interfaz["topico_estado"]}: no encuentro '
                    f'{faltan}. Nombres recibidos: {list(nombres)}. Ajusta '
                    f'"nombre_en_estado" en la plataforma.',
                    throttle_duration_sec=5.0)
                return
            self._idx_estado = np.array([nombres.index(n) for n in buscados],
                                        dtype=int)
            self._nombres_msg = nombres
        if len(msg.position) < len(nombres):
            return
        raw = np.asarray(msg.position, dtype=float)[self._idx_estado]
        self._paso_medicion(raw, self._tiempo_medicion(msg), time.monotonic())

    def _paso_medicion(self, raw: np.ndarray, t: float, t_rx: float) -> None:
        """Un paso del lazo con la medición `raw` (orden k_med, unidades de
        la convención del driver, ya en rad) tomada en el tiempo t.
        `t_rx`: llegada (reloj monótono) que vigila el watchdog."""
        ctrl = self.ctrl
        with self.lock:
            if ctrl.t_med is not None and t < ctrl.t_med - 1.0:
                self.get_logger().warning('El tiempo de la medición retrocedió '
                                          '(¿reinicio de Gazebo?); se '
                                          'reinicia el reloj del lazo')
                ctrl.t_med = None
                ctrl.t_prev = None
            self.t_rx = t_rx
            if not ctrl.medir(raw, t):
                return
            mando = ctrl.paso(t)
            self._publicar_mando(mando)
            self._k_paso += 1
            if self._k_paso % self._n_diag == 0:
                self._publicar_diagnostico()
        if self._k_paso % self._n_diag == 0:
            self._revisar_sintonias()
        self._log_periodico()

    # --- medición por Float64 de cada articulación ---------------------
    def _descripcion_estado(self) -> str:
        itf = self.cfg.interfaz
        if itf['tipo_estado'] == 'float64_por_articulacion':
            pub = itf.get('topico_publicar_estado')
            return (f'{self._topicos_estado or itf["patron_topico_estado"]} '
                    f'(Float64 [{itf["unidad_estado"]}])'
                    + (f'; re-publica JointState en {pub}' if pub else ''))
        return f'{itf["topico_estado"]} (JointState [rad])'

    def _cb_estado_float(self, j: int, msg: Float64) -> None:
        """Muestra de una articulación; con todas nuevas, un paso."""
        sinc = self._sinc
        if not self.activo or self.ctrl is None or sinc is None:
            return
        ahora = time.monotonic()
        if sinc.recibir(j, msg.data * self._escala_estado, ahora):
            self._paso_float(ahora)

    def _cb_sincronizar(self) -> None:
        """Si alguna articulación se atrasa, ejecuta el paso con el último
        valor de las demás (si no están viejas) y avisa de las que no
        llegan (como hacía arm_feedback_translator)."""
        sinc = self._sinc
        if not self.activo or self.ctrl is None or sinc is None:
            return
        ahora = time.monotonic()
        if sinc.vencido(ahora):
            self._paso_float(ahora)
        faltan = set(sinc.faltantes(ahora))
        if faltan != self._faltan_reportadas:
            nombre = lambda j: (  # noqa: E731
                f'{self.ctrl.movibles[self.ctrl.k_med[j]].nombre} '
                f'({self._topicos_estado[j]})')
            perdidas = sorted(faltan - self._faltan_reportadas)
            vueltas = sorted(self._faltan_reportadas - faltan)
            if perdidas:
                self.get_logger().warning(
                    'Medición no detectada: '
                    + ', '.join(nombre(j) for j in perdidas)
                    + '. No se ejecuta el lazo con ella (el watchdog '
                      'decide congelar o quitar la corriente).')
            if vueltas:
                self.get_logger().info(
                    'Medición detectada de nuevo: '
                    + ', '.join(nombre(j) for j in vueltas))
            self._faltan_reportadas = faltan

    def _paso_float(self, ahora: float) -> None:
        sinc = self._sinc
        raw = sinc.tomar(ahora)
        stamp = self.get_clock().now()
        t = stamp.nanoseconds * 1e-9
        if self._pub_js is not None:
            # misma salida que arm_feedback_translator: nombres del driver y
            # posición [rad] sin signo ni offset, sólo de las que llegan
            js = JointState()
            js.header.stamp = stamp.to_msg()
            js.name = list(self._nombres_js)
            js.position = raw.tolist()
            self._pub_js.publish(js)
        t_rx = sinc.t_mas_viejo()
        self._paso_medicion(raw, t, ahora if t_rx is None else t_rx)
        # Aviso si la medición llega más lento que el lazo: el dt se recorta
        # a 3 periodos nominales y el watchdog dispararía.
        per, dt_nom = sinc.periodo_medio, self.ctrl.dt_nominal
        if per is not None and per > 1.5 * dt_nom and \
                ahora - self._aviso_periodo > 10.0:
            self._aviso_periodo = ahora
            self.get_logger().warning(
                f'La medición llega a ~{1.0 / per:.0f} Hz pero '
                f'lazo.frecuencia_control = {1.0 / dt_nom:.0f} Hz. Pon '
                f'frecuencia_control igual a la de la medición (y revisa '
                f'seguridad.watchdog_congelar >= 3 periodos).')

    def _revisar_sintonias(self) -> None:
        """Si el supervisor, el autotuning o un cambio de modo movieron la
        sintonía, copia los valores a los parámetros ROS (vista polos y
        vista ζ siempre coherentes)."""
        c = self.ctrl
        previas = getattr(self, '_sintonias_publicadas', None)
        if c is None or previas is None:
            return
        if previas != c.gpi.sintonias:
            self._refrescar_parametros()

    def _tiempo_medicion(self, msg: JointState) -> float:
        st = msg.header.stamp
        t = st.sec + st.nanosec * 1e-9
        if self.cfg.interfaz.get('usar_stamp_medicion', True) and t > 0.0:
            return t
        return self.get_clock().now().nanoseconds * 1e-9

    def _cb_watchdog(self) -> None:
        if not self.activo or self.ctrl is None:
            return
        ahora = time.monotonic()
        with self.lock:
            ctrl = self.ctrl
            if self.modo_calibracion and ctrl.estado in ('habilitado',
                                                         'deshabilitado'):
                edad_hb = ahora - self.t_heartbeat
                if edad_hb > float(self.cfg.seguridad['heartbeat_timeout']):
                    ctrl.paro(f'se perdió el heartbeat de la interfaz '
                              f'({edad_hb:.2f} s) en modo calibración')
                    if self.autotune and not self.autotune.terminado:
                        self.autotune.cancelar('paro por heartbeat')
                    self._publicar_paro()
            if self.t_rx is None:
                return
            mando = ctrl.paso_sin_medicion(ahora - self.t_rx)
            if mando is not None:
                self._publicar_mando(mando)
                if self._k_paso % self._n_diag == 0:
                    self._publicar_diagnostico()
                self._k_paso += 1

    def _publicar_mando(self, mando) -> None:
        ctrl = self.ctrl
        if self.tipo_mando == 'float64_por_articulacion':
            for pub, val, pubb in zip(self.pubs_mando, mando.valores,
                                      mando.publicar):
                if pubb:
                    pub.publish(Float64(data=float(val)))
        elif self.tipo_mando == 'float64_multiarray':
            vals = np.where(mando.publicar, mando.valores, np.nan)
            self.pub_mando.publish(Float64MultiArray(data=vals.tolist()))
        else:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            for a, val, pubb in zip(ctrl.movibles, mando.valores,
                                    mando.publicar):
                if not pubb:
                    continue
                msg.name.append(a.nombre_en_mando)
                if a.mando == 'posicion_directa':
                    msg.position.append(float(val))
                    msg.effort.append(float('nan'))
                else:
                    msg.position.append(float('nan'))
                    msg.effort.append(float(val))
            self.pub_mando.publish(msg)

    def _publicar_cero(self) -> None:
        ctrl = self.ctrl
        from control_adrc_rover.nucleo.controlador import Mando
        valores = np.zeros(ctrl.n)
        publicar = np.ones(ctrl.n, dtype=bool)
        publicar[ctrl.k_pos] = False
        try:
            self._publicar_mando(Mando(valores, publicar,
                                       [a.mando for a in ctrl.movibles]))
        except Exception:  # noqa: BLE001 - publicadores ya destruidos
            pass

    def _publicar_diagnostico(self) -> None:
        ctrl = self.ctrl
        d = ctrl.diagnostico()
        m = EstadoControl()
        m.header.stamp = self.get_clock().now().to_msg()
        m.brazo = self.cfg.nombre
        m.plataforma = self.plataforma
        m.estado = d.estado
        m.motivo = ctrl.motivo
        m.watchdog = d.watchdog
        m.paro_emergencia = ctrl.estado == 'paro'
        m.modo_calibracion = self.modo_calibracion
        m.trayectoria_activa = d.trayectoria_activa
        at = self.autotune
        m.autotune_activo = bool(at and not at.terminado)
        m.autotune_progreso = float(at.progreso) if at else 0.0
        m.autotune_etapa = at.etapa if at else ''
        m.rampa_gravedad = float(d.rampa_gravedad)
        m.nombres_perfil = self.cfg.nombres
        m.estados_perfil = [a.estado for a in self.cfg.articulaciones]
        m.nombres = list(ctrl.nombres)
        m.mando = [a.mando for a in ctrl.movibles]
        f = lambda x: [float(v) for v in x]  # noqa: E731
        m.posicion_deg = f(np.degrees(d.q))
        m.referencia_deg = f(np.degrees(d.q_ref))
        m.error_deg = f(np.degrees(d.error))
        m.mando_valor = f(d.mando)
        lim = np.full(ctrl.n, np.nan)
        lim[ctrl.k_gpi] = ctrl.limite * ctrl.factor_limite
        m.limite_mando = f(lim)
        lim[ctrl.k_gpi] = ctrl.limite_inf * ctrl.factor_limite
        m.limite_mando_inf = f(lim)
        off = ctrl.offset_usuario()
        m.pos_min_deg = f(np.where(np.isfinite(ctrl.lo),
                                   np.degrees(ctrl.lo - off), np.nan))
        m.pos_max_deg = f(np.where(np.isfinite(ctrl.hi),
                                   np.degrees(ctrl.hi - off), np.nan))
        m.ise = f(ctrl.ise * GRAD2)
        m.phi_hat = f(d.phi_hat)
        m.kappa = f(d.kappa)
        m.wn = f(d.wn)
        polos = np.full((ctrl.n, 4), np.nan)
        polos[ctrl.k_gpi] = ctrl.gpi.polos
        m.polos = f(polos.ravel())
        polos[ctrl.k_gpi] = ctrl.gpi.polos_imag
        m.polos_imag = f(polos.ravel())
        st = [None] * ctrl.n
        for g, k in enumerate(ctrl.k_gpi):
            st[k] = ctrl.gpi.sintonias[g]
        m.sintonia = [s.modo if s else '' for s in st]
        nan = float('nan')
        m.zeta = [float(s.zeta) if s else nan for s in st]
        m.eps = [float(s.eps) if s else nan for s in st]
        m.wn_sintonia = [float(s.wn) if s else nan for s in st]
        m.beta = f(d.beta)
        for campo, arr in (('alfa', ctrl.alfa), ('armadura', ctrl.armadura),
                           ('alfa_gravedad', ctrl.alfa_g),
                           ('friccion_coulomb', ctrl.fc)):
            v = np.full(ctrl.n, np.nan)
            v[ctrl.k_gpi] = arr
            setattr(m, campo, f(v))
        m.sobreimpulso_deg = f(np.degrees(d.sobreimpulso))
        m.saturaciones = [int(x) for x in d.saturaciones]
        m.saturado = [bool(x) for x in d.saturado]
        m.energizada = [bool(x) for x in d.energizada]
        m.velocidad_pct_defecto = float(ctrl.pct_defecto)
        m.modo_trayectoria = ctrl.modo_tray
        m.duracion_defecto = float(ctrl.duracion_defecto)
        m.velocidad_movimiento = float(ctrl.velocidad_movimiento())
        m.sintonia_predeterminada = str(ctrl.cfg.ganancias['predeterminada'])
        m.prueba_activa = bool(self._prueba['activa'])
        m.prueba_texto = str(self._prueba['texto'])
        m.version_config = int(self.version_config) % (2 ** 32)
        m.supervisor_habilitado = bool(ctrl.supervisor.habilitado)
        m.shaper_tipo = ctrl.shaper.tipo
        m.shaper_frecuencia_hz = float(ctrl.shaper.frecuencia_hz)
        m.shaper_amortiguamiento = float(ctrl.shaper.zeta)
        m.eventos = ctrl.eventos[-12:]
        self.pub_estado.publish(m)
        if self.diag_heredado:
            for pub, e in zip(self.pubs_error, np.degrees(d.error)):
                pub.publish(Float64(data=float(e)))
            st = JointState(name=list(ctrl.nombres), position=f(d.q),
                            effort=f(d.mando))
            st.header.stamp = m.header.stamp
            self.pub_state.publish(st)
            ref = JointState(name=list(ctrl.nombres), position=f(d.q_ref),
                             velocity=f(ctrl.qd_d), effort=f(ctrl.qdd_d))
            ref.header.stamp = m.header.stamp
            self.pub_ref.publish(ref)

    def _publicar_paro(self) -> None:
        activo = self.ctrl is not None and self.ctrl.estado == 'paro'
        self.pub_paro.publish(Bool(data=activo))

    def _log_periodico(self) -> None:
        if self.periodo_log <= 0.0:
            return
        ahora = time.monotonic()
        if ahora - self._ultimo_log < self.periodo_log:
            return
        self._ultimo_log = ahora
        c = self.ctrl
        d = c.diagnostico()
        self.get_logger().info(
            f'[{d.estado}] q*[°]={np.degrees(d.q_ref).round(1).tolist()} '
            f'q[°]={np.degrees(d.q).round(1).tolist()} '
            f'e[°]={np.degrees(d.error).round(2).tolist()} '
            f'mando={np.round(d.mando, 2).tolist()}')

    # ==================================================================
    # Objetivos
    # ==================================================================
    def _mover(self, objetivo_usr: np.ndarray, pct: Optional[float],
               duracion: Optional[float] = None, desde_prueba: bool = False):
        """Planea fuera del lazo y aplica con lock. Devuelve (ok, msg)."""
        ctrl = self.ctrl
        if ctrl is None or not self.activo:
            return False, 'El control no está activo'
        if self.autotune and not self.autotune.terminado:
            return False, 'Autotuning en curso: objetivo ignorado'
        if self._prueba['activa'] and not desde_prueba:
            return False, 'Prueba en curso: pulsa Detener antes de mover'
        with self.lock_plan:
            ok, msg, tr = ctrl.planear(objetivo_usr, pct, duracion=duracion)
            if ok:
                with self.lock:
                    ctrl.aplicar_trayectoria(tr)
        if ok and ctrl.en_flujo:
            # señal en vivo (decenas de objetivos por segundo): poco log
            self.get_logger().info(msg, throttle_duration_sec=2.0)
        else:
            (self.get_logger().info if ok else self.get_logger().warning)(msg)
        return ok, msg

    def _cb_objetivo_deg(self, msg: Float64MultiArray) -> None:
        ctrl = self.ctrl
        if ctrl is None:
            return
        data = np.asarray(msg.data, dtype=float)
        n_total = len(self.cfg.articulaciones)
        n_act = ctrl.n
        pct = None
        if data.size in (n_total, n_total + 1):
            if data.size == n_total + 1:
                pct = data[-1]
            idx = [a.indice for a in ctrl.movibles]
            angulos = data[:n_total][idx]
        elif data.size in (n_act, n_act + 1):
            if data.size == n_act + 1:
                pct = data[-1]
            angulos = data[:n_act]
        else:
            self.get_logger().error(
                f'/brazo/objetivo_deg: se esperaban {n_total} valores (todas '
                f'las articulaciones del perfil) o {n_act} (sólo las activas: '
                f'{ctrl.nombres}), más un % opcional; llegaron {data.size}')
            return
        self._mover_extra(np.radians(angulos), pct)

    def _mover_extra(self, objetivo_usr: np.ndarray, extra: Optional[float]):
        """El valor extra de los tópicos es % en modo velocidad y segundos
        en modo tiempo."""
        if self.ctrl.modo_tray == 'tiempo':
            return self._mover(objetivo_usr, None, extra)
        return self._mover(objetivo_usr, extra)

    def _cb_objetivo_nombres(self, msg: JointState) -> None:
        ctrl = self.ctrl
        if ctrl is None:
            return
        try:
            obj = ctrl.objetivo_por_nombres(
                {n: math.radians(p) for n, p in zip(msg.name, msg.position)})
        except KeyError as exc:
            self.get_logger().error(f'objetivo por nombres: {exc}')
            return
        pct = msg.velocity[0] if len(msg.velocity) > 0 else None
        self._mover_extra(obj, pct)

    def _cb_objetivo_rad(self, msg: JointState) -> None:
        ctrl = self.ctrl
        if ctrl is None:
            return
        obj = np.full(ctrl.n, np.nan)
        for n, p in zip(msg.name, msg.position):
            if n in ctrl.nombres:
                obj[ctrl.nombres.index(n)] = p
        self._mover(obj, None)

    # ==================================================================
    # Paro, heartbeat, habilitar
    # ==================================================================
    def _hacer_paro(self, motivo: str) -> None:
        with self.lock:
            if self.ctrl is not None:
                self.ctrl.paro(motivo)
                if self.autotune and not self.autotune.terminado:
                    self.autotune.cancelar('paro de emergencia')
                if self.ctrl.paro_accion == 'sin_corriente':
                    self._publicar_cero()
        self._publicar_paro()

    def _cb_paro_topico(self, msg: Bool) -> None:
        if msg.data:
            self._hacer_paro('tópico /brazo/paro_emergencia')

    def _cb_heartbeat(self, _msg: Empty) -> None:
        self.t_heartbeat = time.monotonic()

    def _cb_imu(self, msg: Imu) -> None:
        a = msg.linear_acceleration
        st = msg.header.stamp
        self._imu.append((st.sec + st.nanosec * 1e-9,
                          math.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2)))

    def _srv_paro(self, _req, res):
        self._hacer_paro('servicio ~/paro_emergencia')
        res.success, res.message = True, 'Paro de emergencia activo'
        return res

    def _srv_liberar(self, _req, res):
        with self.lock:
            if self.ctrl is None:
                res.success, res.message = False, 'Nodo sin configurar'
                return res
            ok, msg = self.ctrl.liberar_paro()
        self._publicar_paro()
        res.success, res.message = ok, msg
        return res

    def _srv_habilitar(self, req, res):
        with self.lock:
            if self.ctrl is None or not self.activo:
                res.success, res.message = False, 'Nodo no activo'
                return res
            if req.data:
                ok, msg = self.ctrl.habilitar()
            else:
                self.ctrl.deshabilitar('servicio')
                self._publicar_cero()
                ok, msg = True, 'Deshabilitado'
        res.success, res.message = ok, msg
        return res

    def _srv_calibracion(self, req, res):
        self.modo_calibracion = bool(req.data)
        self.t_heartbeat = time.monotonic()
        res.success = True
        res.message = ('Modo calibración: se exige heartbeat cada '
                       f'{self.cfg.seguridad["heartbeat_timeout"]} s'
                       if req.data else 'Modo calibración desactivado')
        self.get_logger().info(res.message)
        return res

    # ==================================================================
    # Perfil y guardado
    # ==================================================================
    def _srv_cargar_perfil(self, req, res):
        from rclpy.parameter import Parameter
        if self.autotune and not self.autotune.terminado:
            res.exito, res.mensaje = False, 'Autotuning en curso'
            return res
        nuevos = [Parameter('montadas', Parameter.Type.INTEGER,
                            int(req.montadas)),
                  Parameter('estados', Parameter.Type.STRING,
                            str(req.estados))]
        if req.brazo:
            nuevos.append(Parameter('brazo', Parameter.Type.STRING,
                                    str(req.brazo)))
        anteriores = []
        for p in nuevos:
            actual = self.get_parameter(p.name).value
            anteriores.append(Parameter(p.name, p.type_, actual))
        self.set_parameters(nuevos)
        ok = self._reconfigurar()
        if not ok:
            self.set_parameters(anteriores)
            self._reconfigurar()
            res.exito = False
            res.mensaje = ('No se pudo cargar (ver el log del nodo); se '
                           'restauró la configuración anterior')
            return res
        res.exito = True
        res.mensaje = f'Cargado: {self.cfg.resumen()}'
        return res

    def _reconfigurar(self) -> bool:
        if self.activo:
            self._transicion('deactivate')
        if self.ctrl is not None:
            self._transicion('cleanup')
        self._transicion('configure')
        if self.ctrl is None:
            return False
        self._transicion('activate')
        return True

    def _yaml_ajustes(self, incluir_estados: bool) -> dict:
        c = self.ctrl
        arts: Dict[str, dict] = {}
        for g, k in enumerate(c.k_gpi):
            n = c.nombres[k]
            arts[n] = dict(c.gpi.sintonias[g].a_dict())
            arts[n].update({
                'beta': round(float(c.beta[g]), 4),
                'alfa': round(float(c.alfa[g]), 4),
                'armadura': round(float(c.armadura[g]), 4),
                'alfa_gravedad': round(float(c.alfa_g[g]), 4),
                'friccion_coulomb': round(float(c.fc[g]), 4),
                'limite_mando': round(float(c.limite[g]), 4),
                'limite_mando_inf': round(float(c.limite_inf[g]), 4),
            })
        for k, n in enumerate(c.nombres):
            arts.setdefault(n, {}).update({
                'velocidad_max': round(float(c.v_lim_pos[k]), 4),
                'velocidad_min': round(float(-c.v_lim_neg[k]), 4),
                'aceleracion_max': round(float(c.a_lim[k]), 4),
                'limitar_velocidad': bool(c.limitar_vel[k]),
                'posicion_min': self._redondear(c.pos_min[k]),
                'posicion_max': self._redondear(c.pos_max[k]),
                'limitar_posicion': bool(c.limitar_pos[k]),
            })
        if incluir_estados:
            for a in self.cfg.articulaciones:
                arts.setdefault(a.nombre, {})['estado'] = a.estado
        sh = c.cfg.shaper
        return {
            'articulaciones': arts,
            'trayectoria': {'velocidad_pct_defecto': float(c.pct_defecto),
                            'modo': c.modo_tray,
                            'duracion_defecto': float(c.duracion_defecto),
                            'velocidad_movimiento': float(c.v_mov_pedida),
                            'generar': bool(c.generar_trayectoria)},
            'ganancias': {'predeterminada':
                          str(c.cfg.ganancias['predeterminada'])},
            'limites': {'habilitados': bool(c.limites_on)},
            'seguridad': {
                'watchdog': bool(c.watchdog_on),
                'alargar_por_corriente': bool(c.alargar_por_corriente),
                'limitar_error': bool(c.limitar_error),
                'error_max_deg': round(math.degrees(c.error_max), 3),
                'accion_error': str(c.accion_error),
                'limitar_pendiente': bool(c.limitar_pendiente),
                'filtrar_saltos': bool(c.filtrar_saltos),
                'paro_accion': str(c.paro_accion)},
            'shaper': {'tipo': str(sh['tipo']),
                       'frecuencia_hz': float(sh['frecuencia_hz']),
                       'amortiguamiento': float(sh['amortiguamiento']),
                       'tolerancia_ei': float(sh['tolerancia_ei'])},
            'supervisor': {'habilitado': bool(c.supervisor.habilitado)},
        }

    @staticmethod
    def _redondear(x: float) -> float:
        """Redondea para el YAML (±inf se escribe .inf / -.inf)."""
        return float(x) if not math.isfinite(x) else round(float(x), 5)

    def _escribir_ajustes(self, ruta: str, datos: dict) -> None:
        """Escribe el YAML de ajustes con su encabezado (OSError si falla)."""
        os.makedirs(os.path.dirname(ruta), exist_ok=True)
        encabezado = (
            f'# Ajustes del brazo "{self.cfg.nombre}" en la plataforma '
            f'"{self.nombre_plataforma}"\n# (ganancias, calibración y cambios '
            f'de plataforma guardados desde la interfaz o el\n# autotuning). '
            f'Se aplican ENCIMA del perfil y de la plataforma al arrancar.\n'
            f'# Editable a mano. Si lo borras, el control arranca con los '
            f'valores de fábrica.\n'
            f'# Guardado: {time.strftime("%Y-%m-%d %H:%M:%S")}\n')
        with open(ruta, 'w', encoding='utf-8') as fh:
            fh.write(encabezado)
            yaml.dump(datos, fh, Dumper=_DumperAjustes, allow_unicode=True,
                      sort_keys=False, default_flow_style=False)

    def _ajustes_actuales(self) -> dict:
        """Contenido del archivo de ajustes que se cargó (o {} si no hay)."""
        ruta = self._rutas.get('ajustes', '')
        if ruta and os.path.isfile(ruta):
            return cfgmod.leer_yaml(ruta)
        return {}

    def guardar(self, archivo: str = '', incluir_estados: bool = False):
        """Guarda las ganancias actuales. Devuelve (ok, mensaje, ruta).

        Se FUSIONAN con lo que ya tenga el archivo, así no se pierden los
        cambios de plataforma (signos, encoders, tópicos) guardados ahí.
        """
        if self.ctrl is None:
            return False, 'Nodo sin configurar', ''
        ruta = archivo or self.archivo_ajustes
        with self.lock:
            nuevos = self._yaml_ajustes(incluir_estados)
        try:
            base = (cfgmod.leer_yaml(ruta) if os.path.isfile(ruta)
                    else self._ajustes_actuales() if not archivo else {})
            self._escribir_ajustes(ruta, cfgmod.fusionar(base, nuevos))
        except (OSError, cfgmod.ErrorConfig) as exc:
            return False, f'No se pudo escribir {ruta}: {exc}', ruta
        if not archivo:
            self._rutas['ajustes'] = ruta
        if '/install/' in ruta:
            aviso = (' (ojo: está en install/; compila con --symlink-install '
                     'para que se guarde en src/)')
        else:
            aviso = ''
        return True, (f'Guardado en {ruta}{aviso}. El control arrancará con '
                      f'estos valores.'), ruta

    # ------------------------------------------------------------------
    # Configuración: leer, restaurar y editar la plataforma
    # ------------------------------------------------------------------
    def _srv_configuracion(self, req, res):
        res.archivo = getattr(self, 'archivo_ajustes', '')
        if self.ctrl is None:
            res.exito, res.mensaje = False, 'Nodo sin configurar'
            return res
        try:
            if req.accion == 'leer':
                res.datos = json.dumps(self._info_config(),
                                       ensure_ascii=False)
                res.exito, res.mensaje = True, ''
            elif req.accion in ('restaurar_guardadas', 'restaurar_fabrica'):
                res.exito, res.mensaje = self._restaurar(
                    req.accion == 'restaurar_guardadas')
            elif req.accion == 'guardar_plataforma':
                res.exito, res.mensaje = self._guardar_plataforma(
                    req.datos, bool(req.reiniciar))
            else:
                res.exito = False
                res.mensaje = f'Acción desconocida: {req.accion}'
        except (cfgmod.ErrorConfig, ValueError, TypeError, OSError) as exc:
            res.exito, res.mensaje = False, str(exc)
        (self.get_logger().info if res.exito
         else self.get_logger().warning)(f'configuracion/{req.accion}: '
                                         f'{res.mensaje}')
        return res

    def _info_config(self) -> dict:
        cfg = self.cfg
        aj = self._rutas.get('ajustes', '')
        return {
            'brazo': cfg.nombre, 'plataforma': self.nombre_plataforma,
            'archivos': {
                'perfil': self._rutas.get('perfil', ''),
                'plataforma': self._rutas.get('plataforma', ''),
                'ajustes': self.archivo_ajustes,
                'ajustes_cargados': aj if aj and os.path.isfile(aj) else '',
            },
            'interfaz': {k: cfg.interfaz.get(k) for k in EDITABLE_INTERFAZ},
            'articulaciones': [
                dict({k: getattr(a, k) for k in EDITABLE_ARTICULACION},
                     nombre=a.nombre, estado=a.estado, mando=a.mando,
                     medida=a.medida)
                for a in cfg.articulaciones],
            'opciones': {'tipo_mando': list(cfgmod.TIPOS_MANDO_ROS),
                         'tipo_estado': list(cfgmod.TIPOS_ESTADO_ROS),
                         'unidad_estado': ['rad', 'deg'],
                         'encoder': ['incremental', 'absoluto'],
                         'unidad_posicion': ['rad', 'deg']},
            'limites': self._info_limites(),
            'movimiento': self._info_movimiento(),
            'seguridad': self._info_seguridad(),
            'sintonia_predeterminada': str(cfg.ganancias['predeterminada']),
            'version': int(self.version_config),
        }

    def _info_limites(self) -> dict:
        """Límites para la pestaña Límites.

        Posición en grados del usuario; None = sin límite.
        """
        c = self.ctrl
        off = c.offset_usuario()
        grados = lambda x, k: (round(math.degrees(x - off[k]), 4)  # noqa
                               if math.isfinite(x) else None)
        arts = []
        for k, a in enumerate(c.movibles):
            d = {'nombre': a.nombre, 'mando': a.mando,
                 'cero_rad': float(off[k]),
                 'pos_min_deg': grados(c.pos_min[k], k),
                 'pos_max_deg': grados(c.pos_max[k], k),
                 'urdf_min_deg': grados(c.lim_urdf_lo[k], k),
                 'urdf_max_deg': grados(c.lim_urdf_hi[k], k),
                 'limitar_posicion': bool(c.limitar_pos[k]),
                 'margen_deg': round(math.degrees(c.margen[k]), 3),
                 'velocidad_max': float(c.v_lim_pos[k]),
                 'velocidad_min': float(-c.v_lim_neg[k]),
                 'aceleracion_max': float(c.a_lim[k]),
                 'limitar_velocidad': bool(c.limitar_vel[k])}
            if k in c.k_gpi:
                g = list(c.k_gpi).index(k)
                d.update({'limite_mando': float(c.limite[g]),
                          'limite_mando_inf': float(c.limite_inf[g]),
                          'limite_motor': float(self._limite_max(a)),
                          'unidad_mando': ('A' if a.mando ==
                                           'corriente_con_modelo' else
                                           'N·m')})
            arts.append(d)
        return {'habilitados': bool(c.limites_on), 'articulaciones': arts}

    def _info_movimiento(self) -> dict:
        c = self.ctrl
        tope = c.tope_velocidad()
        return {'velocidad_movimiento': float(c.v_mov_pedida),
                'velocidad_efectiva': float(c.velocidad_movimiento()),
                'tope': None if not math.isfinite(tope) else float(tope),
                'modo': c.modo_tray, 'pct_defecto': float(c.pct_defecto),
                'duracion_defecto': float(c.duracion_defecto),
                'duracion_minima': float(c.traj.t_min),
                'duracion_max': float(c.duracion_max),
                'pct_min': float(c.pct_min), 'pct_max': float(c.pct_max)}

    def _info_seguridad(self) -> dict:
        c = self.ctrl
        seg = self.cfg.seguridad
        return {'watchdog': bool(c.watchdog_on),
                'watchdog_congelar': float(seg['watchdog_congelar']),
                'watchdog_quitar': float(seg['watchdog_quitar']),
                'alargar_por_corriente': bool(c.alargar_por_corriente),
                'generar': bool(c.generar_trayectoria),
                'limitar_error': bool(c.limitar_error),
                'error_max_deg': math.degrees(c.error_max),
                'accion_error': str(c.accion_error),
                'limitar_pendiente': bool(c.limitar_pendiente),
                'filtrar_saltos': bool(c.filtrar_saltos),
                'paro_accion': str(c.paro_accion),
                'supervisor': bool(c.supervisor.habilitado),
                'heartbeat_timeout': float(seg['heartbeat_timeout']),
                'plataforma': self.nombre_plataforma}

    def _cargar_capas(self, ajustes: str) -> cfgmod.ConfigBrazo:
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        return cfgmod.cargar(self._rutas['perfil'], self._rutas['plataforma'],
                             ajustes, int(gp('montadas')),
                             cfgmod.parsear_estados(str(gp('estados'))))

    def _restaurar(self, guardadas: bool):
        c = self.ctrl
        if self.autotune and not self.autotune.terminado:
            return False, 'Autotuning en curso'
        if c.traj.active:
            return False, 'Espera a que el brazo esté quieto'
        ajustes = self._rutas.get('ajustes', '') if guardadas else ''
        if guardadas and not (ajustes and os.path.isfile(ajustes)):
            return False, ('No hay ganancias guardadas para la plataforma '
                           f'"{self.nombre_plataforma}"; usa "Guardar '
                           f'ajustes" primero')
        cfg = self._cargar_capas(ajustes)
        with self.lock:
            n = self._aplicar_ganancias(cfg)
        self._refrescar_parametros()
        self.version_config += 1
        origen = (f'los valores guardados ({ajustes})' if guardadas else
                  'los de fábrica (perfil + plataforma); no se guardan '
                  'hasta que pulses "Guardar"')
        avisos = getattr(self, '_avisos_restaurar', [])
        return True, (f'{n} articulaciones con {origen}'
                      + (' | ' + '; '.join(avisos) if avisos else ''))

    def _aplicar_ganancias(self, cfg: cfgmod.ConfigBrazo) -> int:
        """Copia al control las ganancias y la calibración de `cfg`."""
        c = self.ctrl
        incluir_armadura = bool(cfg.lazo.get('incluir_armadura', True))
        n = 0
        for g, k in enumerate(c.k_gpi):
            nom = c.nombres[k]
            if nom not in cfg.nombres:
                continue
            a = cfg.articulacion(nom)
            if not a.usa_gpi:
                continue
            c.fijar_sintonia(nom, a.sintonia)
            c.beta[g] = a.beta
            c.alfa[g] = a.alfa
            c.armadura[g] = a.armadura if incluir_armadura else 0.0
            c.alfa_g[g] = a.alfa_gravedad
            c.fc[g] = a.friccion_coulomb
            c.limite[g] = a.limite_mando
            n += 1
        c.pct_defecto = float(np.clip(cfg.trayectoria['velocidad_pct_defecto'],
                                      c.pct_min, c.pct_max))
        c.modo_tray = str(cfg.trayectoria['modo'])
        c.duracion_defecto = float(cfg.trayectoria['duracion_defecto'])
        c.v_mov_pedida = float(cfg.trayectoria['velocidad_movimiento'])
        c.supervisor.habilitado = bool(cfg.supervisor['habilitado'])
        c.cfg.ganancias['predeterminada'] = str(
            cfg.ganancias['predeterminada'])
        self._avisos_restaurar = self._aplicar_limites(cfg)
        sh = cfg.shaper
        c.configurar_shaper(sh['tipo'], float(sh['frecuencia_hz']),
                            float(sh['amortiguamiento']),
                            float(sh['tolerancia_ei']))
        return n

    def _aplicar_limites(self, cfg: cfgmod.ConfigBrazo) -> List[str]:
        """Copia al control límites e interruptores de `cfg`.

        Un límite de posición que dejaría la postura actual fuera se apaga
        (y se avisa).
        """
        c = self.ctrl
        avisos = []
        for g, k in enumerate(c.k_gpi):
            nom = c.nombres[k]
            if nom in cfg.nombres:
                c.limite_inf[g] = cfg.articulacion(nom).limite_mando_inf
        for k, nom in enumerate(c.nombres):
            if nom not in cfg.nombres:
                continue
            a = cfg.articulacion(nom)
            c.v_lim_pos[k], c.v_lim_neg[k] = a.velocidad_max, -a.velocidad_min
            c.a_lim[k] = a.aceleracion_max
            c.limitar_vel[k] = a.limitar_velocidad
            c.pos_min[k] = (c.lim_urdf_lo[k] if a.posicion_min is None
                            else a.posicion_min)
            c.pos_max[k] = (c.lim_urdf_hi[k] if a.posicion_max is None
                            else a.posicion_max)
            c.limitar_pos[k] = a.limitar_posicion
        c.limites_on = bool(cfg.limites['habilitados'])
        for k in range(c.n):
            if c.limitar_pos[k] and c.limites_on:
                try:
                    self._verificar_dentro(k, c.pos_min[k], c.pos_max[k])
                except ValueError as exc:
                    c.limitar_pos[k] = False
                    avisos.append(f'{exc}; su límite de posición queda '
                                  f'apagado')
        c._actualizar_limites()
        seg = cfg.seguridad
        c.configurar_seguridad(
            watchdog_on=seg['watchdog'],
            alargar_por_corriente=seg['alargar_por_corriente'],
            limitar_error=seg['limitar_error'],
            limitar_pendiente=seg['limitar_pendiente'],
            filtrar_saltos=seg['filtrar_saltos'],
            generar_trayectoria=cfg.trayectoria['generar'])
        c.error_max = math.radians(float(seg['error_max_deg']))
        c.accion_error = str(seg['accion_error'])
        c.paro_accion = str(seg['paro_accion'])
        return avisos

    def _filtrar_plataforma(self, datos: dict) -> dict:
        """Sólo las claves editables, con el tipo correcto."""
        out: dict = {}
        inter = datos.get('interfaz') or {}
        for k, v in inter.items():
            if k not in EDITABLE_INTERFAZ:
                raise ValueError(f'interfaz.{k} no se puede editar aquí')
            out.setdefault('interfaz', {})[k] = EDITABLE_INTERFAZ[k](v)
        nombres = self.cfg.nombres
        for art, campos in (datos.get('articulaciones') or {}).items():
            if art not in nombres:
                raise ValueError(f'articulación desconocida "{art}"')
            for k, v in (campos or {}).items():
                if k not in EDITABLE_ARTICULACION:
                    raise ValueError(f'{art}.{k} no se puede editar aquí')
                v = EDITABLE_ARTICULACION[k](v)
                if k == 'signo' and v not in (1.0, -1.0):
                    raise ValueError(f'{art}.signo debe ser 1 o -1')
                out.setdefault('articulaciones', {}).setdefault(art, {})[
                    k] = v
        return out

    def _guardar_plataforma(self, texto: str, reiniciar: bool):
        cambios = self._filtrar_plataforma(json.loads(texto or '{}'))
        if not cambios:
            return False, 'No hay cambios'
        if reiniciar and self.ctrl.estado == 'habilitado':
            return False, ('Deshabilita el control (con el brazo apoyado o '
                           'en una postura segura) antes de reiniciarlo')
        if self.autotune and not self.autotune.terminado:
            return False, 'Autotuning en curso'
        ruta = self.archivo_ajustes
        base = (cfgmod.leer_yaml(ruta) if os.path.isfile(ruta)
                else self._ajustes_actuales())
        nuevo = cfgmod.fusionar(base, cambios)
        # Valida ANTES de escribir: si la configuración resultante no
        # carga, no se toca el archivo.
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        capas = [cfgmod.leer_yaml(self._rutas['perfil'])]
        if self._rutas['plataforma']:
            capas.append(cfgmod.leer_yaml(self._rutas['plataforma']))
        capas.append(nuevo)
        cfgmod.construir(capas, [], int(gp('montadas')),
                         cfgmod.parsear_estados(str(gp('estados'))))
        self._escribir_ajustes(ruta, nuevo)
        self._rutas['ajustes'] = ruta
        if not reiniciar:
            return True, (f'Guardado en {ruta}; se aplica la próxima vez que '
                          f'arranque el control')
        if not self._reconfigurar():
            return False, (f'Se guardó en {ruta} pero el control no pudo '
                           f'reiniciar; revisa el log')
        return True, f'Guardado en {ruta} y control reiniciado'

    def _srv_guardar(self, req, res):
        ok, msg, ruta = self.guardar(req.archivo, req.incluir_estados)
        res.exito, res.mensaje, res.archivo = ok, msg, ruta
        (self.get_logger().info if ok else self.get_logger().error)(msg)
        return res

    def _srv_estimar_modo(self, _req, res):
        c = self.ctrl
        if c is None:
            res.success, res.message = False, 'Nodo sin configurar'
            return res
        with self.lock:
            reg = list(c.registro_phi)
            t_fin = c.t_fin_movimiento
        if len(reg) < 64:
            res.success, res.message = False, 'Muy pocos datos de phi_hat'
            return res
        t = np.array([r[0] for r in reg])
        phi = np.array([r[1] for r in reg])
        sel = t >= (t_fin if t_fin is not None else t[0])
        if sel.sum() < 64:
            sel = np.ones_like(t, dtype=bool)
        fs = 1.0 / max(np.median(np.diff(t)), 1e-4)
        lineas = []
        mejor = None
        for g, k in enumerate(c.k_gpi):
            r = estimar_modo(phi[sel, g], fs)
            if r is None:
                continue
            lineas.append(f'{c.nombres[k]}: f = {r["frecuencia_hz"]:.2f} Hz, '
                          f'ζ = {r["amortiguamiento"]:.3f} ({r["metodo"]})')
            if mejor is None or r['amplitud'] > mejor['amplitud']:
                mejor = r
        if len(self._imu) > 64:
            ti = np.array([x[0] for x in self._imu])
            ai = np.array([x[1] for x in self._imu])
            fsi = 1.0 / max(np.median(np.diff(ti)), 1e-4)
            r = estimar_modo(ai, fsi)
            if r is not None:
                lineas.append(f'IMU: f = {r["frecuencia_hz"]:.2f} Hz, ζ = '
                              f'{r["amortiguamiento"]:.3f}')
        if mejor is None:
            res.success, res.message = False, 'No se encontró un pico claro'
            return res
        lineas.append(f'Sugerencia: shaper.frecuencia_hz = '
                      f'{mejor["frecuencia_hz"]:.2f}, shaper.amortiguamiento '
                      f'= {max(mejor["amortiguamiento"], 0.0):.3f}')
        res.success, res.message = True, '\n'.join(lineas)
        return res

    # ==================================================================
    # Órdenes de operación: detener, set 0, ISE, probar, analizar
    # ==================================================================
    def _srv_comando(self, req, res):
        res.datos = ''
        c = self.ctrl
        if c is None or not self.activo:
            res.exito, res.mensaje = False, 'El control no está activo'
            return res
        try:
            datos = json.loads(req.datos or '{}')
        except ValueError:
            res.exito, res.mensaje = False, 'datos: JSON inválido'
            return res
        try:
            if req.accion == 'detener':
                res.exito, res.mensaje = self.detener()
            elif req.accion == 'fijar_cero':
                with self.lock:
                    res.exito, res.mensaje = c.fijar_cero()
                self.version_config += 1
            elif req.accion == 'energizar':
                res.exito, res.mensaje = self.energizar(datos)
            elif req.accion == 'reiniciar_ise':
                with self.lock:
                    c.reiniciar_ise()
                res.exito, res.mensaje = True, 'ISE en cero'
            elif req.accion == 'probar':
                res.exito, res.mensaje = self._iniciar_prueba(datos)
            elif req.accion == 'analizar':
                res.exito, res.mensaje, res.datos = self._analizar(datos)
            else:
                res.exito = False
                res.mensaje = f'Acción desconocida: {req.accion}'
        except (ValueError, KeyError, TypeError) as exc:
            res.exito, res.mensaje = False, str(exc)
        if req.accion != 'analizar':
            (self.get_logger().info if res.exito else
             self.get_logger().warning)(f'comando/{req.accion}: '
                                        f'{res.mensaje}')
        return res

    def energizar(self, pedidos: dict):
        """{"Joint_2": true, ...} o {"todas": false}. Devuelve (ok, msg)."""
        c = self.ctrl
        if not pedidos:
            return False, 'Indica qué articulación: {"Joint_2": true}'
        if 'todas' in pedidos:
            pedidos = {n: pedidos['todas'] for n in c.nombres}
        oks, msgs = [], []
        with self.lock:
            for nombre, on in pedidos.items():
                if isinstance(on, str):
                    on = on.strip().lower() in ('1', 'true', 'on', 'si', 'sí')
                ok, msg = c.energizar(str(nombre), bool(on))
                oks.append(ok)
                msgs.append(msg)
        return all(oks), '; '.join(msgs)

    def _cb_energizar(self, msg: String) -> None:
        if self.ctrl is None or not self.activo:
            return
        try:
            pedidos = {}
            for parte in msg.data.replace(';', ',').split(','):
                if parte.strip():
                    nom, val = parte.split('=', 1)
                    pedidos[nom.strip()] = val
            ok, texto = self.energizar(pedidos)
        except ValueError:
            ok, texto = False, (f'/brazo/energizar: "{msg.data}" debe ser '
                                f'"Joint_2=on", "Joint_2=off" o "todas=off"')
        (self.get_logger().info if ok else self.get_logger().warning)(texto)

    def detener(self):
        """Frena suave lo que esté en curso (movimiento o prueba)."""
        self._prueba['parar'] = True
        self._detenciones += 1
        with self.lock:
            return self.ctrl.detener()

    def _analizar(self, d: dict):
        """Robustez de una sintonía (no la aplica)."""
        c = self.ctrl
        if str(d.get('sintonia', 'polos')) == 'polos':
            s = Sintonia.desde_polos([float(x) for x in d['polos']])
        else:
            s = Sintonia.desde_zeta(float(d['wn']), float(d['zeta']),
                                    float(d['eps']))
        out = {'valida': True, 'motivo': '',
               'polos': [round(float(p), 4) for p in s.polos],
               'wn': s.wn, 'zeta': s.zeta, 'eps': s.eps,
               'vista_exacta': s.vista_zeta_exacta()}
        try:
            s.validar(c.dt_nominal)
        except ValueError as exc:
            out.update(valida=False, motivo=str(exc))
            return True, str(exc), json.dumps(out, ensure_ascii=False)
        out.update(analizar_robustez(s, c.dt_nominal))
        art = d.get('articulacion')
        if art in c.nombres and c.nombres.index(art) in c.k_gpi:
            g = list(c.k_gpi).index(c.nombres.index(art))
            kap = float(c.kappa[g])
            out['kappa_estimado'] = kap if math.isfinite(kap) else None
        return True, '', json.dumps(out, ensure_ascii=False)

    def _iniciar_prueba(self, d: dict):
        c = self.ctrl
        if self._prueba['activa']:
            return False, 'Ya hay una prueba en curso'
        if c.estado != 'habilitado':
            return False, f'El control está "{c.estado}"'
        if self.autotune and not self.autotune.terminado:
            return False, 'Autotuning en curso'
        p = {'velocidad_pct': float(d.get('velocidad_pct') or c.pct_defecto),
             'puntos': int(d.get('puntos') or 5),
             'espera_s': float(d.get('espera_s') if d.get('espera_s')
                               is not None else 5.0),
             'amplitud_deg': float(d.get('amplitud_deg') or 20.0),
             'semilla': int(d.get('semilla') if d.get('semilla')
                            is not None else 1)}
        if not 1 <= p['puntos'] <= 50:
            raise ValueError('puntos debe estar entre 1 y 50')
        if not 0.0 <= p['espera_s'] <= 120.0:
            raise ValueError('espera_s debe estar entre 0 y 120 s')
        if not 0.5 <= p['amplitud_deg'] <= 180.0:
            raise ValueError('amplitud_deg debe estar entre 0.5 y 180°')
        puntos = self._puntos_prueba(p)
        self._prueba = {'activa': True, 'parar': False,
                        'texto': f'Prueba: {len(puntos)} posiciones a '
                                 f'{p["velocidad_pct"]:.0f} %'}
        threading.Thread(target=self._correr_prueba, args=(p, puntos),
                         daemon=True).start()
        return True, (f'Prueba iniciada: {len(puntos)} posiciones, '
                      f'{p["espera_s"]:.1f} s en cada una, '
                      f'{p["velocidad_pct"]:.0f} %, semilla {p["semilla"]}')

    def _puntos_prueba(self, p: dict) -> List[np.ndarray]:
        """Posiciones (usuario, rad) de la prueba de seguimiento.

        Cada articulación toma un valor aleatorio propio en ±amplitud
        (misma semilla = misma secuencia, para comparar ganancias), dentro
        de sus límites. La última posición es el cero.
        """
        c = self.ctrl
        rng = np.random.default_rng(p['semilla'])
        with self.lock:
            off = c.offset_usuario()
            lo = c.lo + c.margen - off + math.radians(2.0)
            hi = c.hi - c.margen - off - math.radians(2.0)
        amp = math.radians(p['amplitud_deg'])
        puntos = [np.clip(rng.uniform(-amp, amp, c.n), lo, hi)
                  for _ in range(p['puntos'])]
        puntos.append(np.clip(np.zeros(c.n), lo, hi))
        return puntos

    def _correr_prueba(self, p: dict, puntos: List[np.ndarray]) -> None:
        c = self.ctrl
        pr = self._prueba
        total = len(puntos)
        texto_final = ''
        try:
            with self.lock:
                c.reiniciar_ise()
            for i, x in enumerate(puntos):
                if pr['parar']:
                    texto_final = 'Prueba detenida por el usuario'
                    break
                ok, msg = self._mover(x, p['velocidad_pct'],
                                      desde_prueba=True)
                if not ok:
                    texto_final = f'Prueba abortada en la posición {i + 1}: {msg}'
                    break
                pr['texto'] = f'Prueba: posición {i + 1}/{total}, moviendo'
                while True:
                    time.sleep(0.05)
                    if pr['parar'] or c.estado != 'habilitado':
                        break
                    with self.lock:
                        if not c.traj.active:
                            break
                with self.lock:
                    t0 = c.t_med or 0.0
                while not pr['parar'] and c.estado == 'habilitado':
                    with self.lock:
                        resta = p['espera_s'] - ((c.t_med or 0.0) - t0)
                    if resta <= 0.0:
                        break
                    pr['texto'] = (f'Prueba: posición {i + 1}/{total}, '
                                   f'esperando {resta:.1f} s')
                    time.sleep(0.05)
                if c.estado != 'habilitado':
                    texto_final = f'Prueba abortada: control {c.estado}'
                    break
                if pr['parar']:
                    texto_final = 'Prueba detenida por el usuario'
                    break
            else:
                with self.lock:
                    ise = c.ise * GRAD2
                texto_final = ('Prueba terminada | ISE [°²·s]: ' + ', '.join(
                    f'{n} {v:.3g}' for n, v in zip(c.nombres, ise)))
        except Exception as exc:  # noqa: BLE001 - nunca dejar la prueba colgada
            texto_final = f'Prueba abortada por error: {exc}'
        pr['texto'] = texto_final
        pr['activa'] = False
        with self.lock:
            c._evento(texto_final)

    # ==================================================================
    # Acciones
    # ==================================================================
    def _goal_ok(self, _goal) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _cancel_ok(self, _goal) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _exec_mover(self, gh):
        req = gh.request
        res = MoverA.Result()
        ctrl = self.ctrl
        if ctrl is None:
            res.exito, res.mensaje = False, 'Nodo sin configurar'
            gh.abort()
            return res
        try:
            if req.nombres:
                obj = ctrl.objetivo_por_nombres(
                    {n: math.radians(p) for n, p in
                     zip(req.nombres, req.posiciones_deg)})
            else:
                if len(req.posiciones_deg) != ctrl.n:
                    raise KeyError(f'se esperaban {ctrl.n} posiciones '
                                   f'({ctrl.nombres})')
                obj = np.radians(np.asarray(req.posiciones_deg, float))
        except KeyError as exc:
            res.exito, res.mensaje = False, str(exc)
            gh.abort()
            return res
        pct = req.velocidad_pct if req.velocidad_pct > 0.0 else None
        dur = req.duracion_s if req.duracion_s > 0.0 else None
        detenciones = self._detenciones
        ok, msg = self._mover(obj, pct, dur)
        if not ok:
            res.exito, res.mensaje = False, msg
            gh.abort()
            return res
        t_inicio = time.monotonic()
        fb = MoverA.Feedback()
        while True:
            time.sleep(0.05)
            with self.lock:
                estado = ctrl.estado
                tr = ctrl.traj
                prog = (min(1.0, (ctrl.t_prev - tr.t0) / tr.duration)
                        if tr.duration > 0 and ctrl.t_prev else 1.0)
                err = np.degrees(ctrl.q - ctrl.q_d)
                terminado = ctrl.movimiento_terminado()
            if gh.is_cancel_requested:
                with self.lock:
                    ctrl.detener()
                gh.canceled()
                res.exito, res.mensaje = False, 'Cancelado (frena y se queda)'
                return res
            if estado != 'habilitado':
                gh.abort()
                res.exito, res.mensaje = False, f'Control {estado}'
                return res
            fb.progreso = float(prog)
            fb.error_deg = [float(e) for e in err]
            gh.publish_feedback(fb)
            if terminado and self._detenciones != detenciones:
                gh.abort()
                res.exito, res.mensaje = False, 'Detenido por el usuario'
                return res
            if terminado:
                break
            if time.monotonic() - t_inicio > 600.0:
                gh.abort()
                res.exito, res.mensaje = False, 'Tiempo de espera agotado'
                return res
        # espera la ventana del supervisor para reportar el sobreimpulso
        time.sleep(float(self.cfg.supervisor['ventana']) + 0.1)
        with self.lock:
            res.error_final_deg = [float(e) for e in
                                   np.degrees(ctrl.q - ctrl.q_d)]
            res.sobreimpulso_deg = [float(s) for s in
                                    np.degrees(ctrl.sobreimpulso)]
        res.exito, res.mensaje = True, msg
        gh.succeed()
        return res

    def _exec_autotune(self, gh):
        req = gh.request
        res = AutotuneAccion.Result()
        ctrl = self.ctrl
        try:
            with self.lock:
                if ctrl is None:
                    raise ValueError('Nodo sin configurar')
                if self.autotune and not self.autotune.terminado:
                    raise ValueError('Ya hay un autotuning en curso')
                apagadas = [n for n, on in zip(ctrl.nombres, ctrl.energizada)
                            if not on and n not in [ctrl.nombres[k]
                                                    for k in ctrl.k_pos]]
                if apagadas:
                    raise ValueError(f'Enciende {", ".join(apagadas)} antes '
                                     f'del autotuning (mueve varias '
                                     f'articulaciones a sus posturas)')
                at = Autotune(ctrl, list(req.articulaciones) or None,
                              log=self.get_logger().info)
                at.iniciar()
                self.autotune = at
        except ValueError as exc:
            res.exito, res.mensaje = False, str(exc)
            gh.abort()
            return res
        fb = AutotuneAccion.Feedback()
        while not at.terminado:
            time.sleep(0.2)
            if gh.is_cancel_requested:
                with self.lock:
                    at.cancelar('cancelado por el usuario')
                gh.canceled()
                res.exito, res.mensaje = False, 'Cancelado; ganancias restauradas'
                return res
            fb.progreso = float(at.progreso)
            fb.etapa = at.etapa
            gh.publish_feedback(fb)
        res.resultados_yaml = yaml.safe_dump(at.resultados, allow_unicode=True,
                                             sort_keys=False)
        if not at.exito:
            res.exito, res.mensaje = False, at.mensaje
            gh.abort()
            return res
        mensaje = at.mensaje
        if not req.aplicar:
            with self.lock:
                at._terminar(True, at.mensaje, restaurar=True)
            mensaje += ' (resultados NO aplicados)'
        elif req.guardar:
            ok, msg_g, _ = self.guardar()
            mensaje += f'; {msg_g}'
        self._refrescar_parametros()
        res.exito, res.mensaje = True, mensaje
        gh.succeed()
        return res

    def _refrescar_parametros(self) -> None:
        """Copia a los parámetros ROS los valores actuales del control."""
        from rclpy.parameter import Parameter
        c = self.ctrl
        params = []
        for g, k in enumerate(c.k_gpi):
            n = c.nombres[k]
            st = c.gpi.sintonias[g]
            params.append(Parameter(f'{n}.sintonia',
                                    Parameter.Type.STRING, st.modo))
            params.append(Parameter(f'{n}.polos',
                                    Parameter.Type.DOUBLE_ARRAY,
                                    [float(p) for p in st.polos]))
            for campo in ('wn', 'zeta', 'eps'):
                params.append(Parameter(f'{n}.{campo}',
                                        Parameter.Type.DOUBLE,
                                        float(getattr(st, campo))))
            for campo, arr in (('beta', c.beta), ('alfa', c.alfa),
                               ('armadura', c.armadura),
                               ('alfa_gravedad', c.alfa_g),
                               ('friccion_coulomb', c.fc),
                               ('limite_mando', c.limite),
                               ('limite_mando_inf', c.limite_inf)):
                params.append(Parameter(f'{n}.{campo}',
                                        Parameter.Type.DOUBLE,
                                        float(arr[g])))
        D, B = Parameter.Type.DOUBLE, Parameter.Type.BOOL
        for k, n in enumerate(c.nombres):
            params += [
                Parameter(f'{n}.velocidad_max', D, float(c.v_lim_pos[k])),
                Parameter(f'{n}.velocidad_min', D, float(-c.v_lim_neg[k])),
                Parameter(f'{n}.aceleracion_max', D, float(c.a_lim[k])),
                Parameter(f'{n}.limitar_velocidad', B,
                          bool(c.limitar_vel[k])),
                Parameter(f'{n}.posicion_min', D, float(c.pos_min[k])),
                Parameter(f'{n}.posicion_max', D, float(c.pos_max[k])),
                Parameter(f'{n}.limitar_posicion', B,
                          bool(c.limitar_pos[k]))]
        for nombre, attr in INTERRUPTORES.items():
            params.append(Parameter(nombre, B, bool(getattr(c, attr))))
        params += [
            Parameter('limites.habilitados', B, bool(c.limites_on)),
            Parameter('trayectoria.velocidad_movimiento', D,
                      float(c.v_mov_pedida)),
            Parameter('sintonia.predeterminada', Parameter.Type.STRING,
                      str(c.cfg.ganancias['predeterminada'])),
            Parameter('seguridad.error_max_deg', D,
                      math.degrees(c.error_max)),
            Parameter('seguridad.accion_error', Parameter.Type.STRING,
                      str(c.accion_error)),
            Parameter('seguridad.paro_accion', Parameter.Type.STRING,
                      str(c.paro_accion))]
        params += [
            Parameter('velocidad_pct_defecto', Parameter.Type.DOUBLE,
                      float(c.pct_defecto)),
            Parameter('trayectoria.modo', Parameter.Type.STRING,
                      str(c.modo_tray)),
            Parameter('trayectoria.duracion_defecto', Parameter.Type.DOUBLE,
                      float(c.duracion_defecto)),
            Parameter('supervisor.habilitado', Parameter.Type.BOOL,
                      bool(c.supervisor.habilitado))]
        self._cargando_params = True
        try:
            self.set_parameters(params)
        finally:
            self._cargando_params = False
        self._sintonias_publicadas = list(c.gpi.sintonias)


def main(args=None) -> None:
    """Punto de entrada: crea el nodo, autoarranca y gira el executor."""
    rclpy.init(args=args)
    nodo = NodoControl()
    if nodo.get_parameter('autoarranque').value:
        nodo.arrancar()
    # lazo + watchdog + acciones largas (mover, autotune) + servicios
    ejecutor = MultiThreadedExecutor(num_threads=8)
    ejecutor.add_node(nodo)
    try:
        ejecutor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            with nodo.lock:
                if nodo.ctrl is not None:
                    nodo._publicar_cero()
        except Exception:  # noqa: BLE001
            pass
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
