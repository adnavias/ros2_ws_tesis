"""Carga, fusión y validación de la configuración del brazo.

La configuración se arma en capas (cada una sobrescribe a la anterior):

    1. Perfil del brazo      config/brazos/<brazo>.yaml
    2. Plataforma            config/plataformas/<sim|real>.yaml
    3. Ajustes guardados     config/autotune_<brazo>.yaml   (si existe)
    4. Sobrescrituras        parámetros `montadas` y `estados` del nodo

Dentro de cada capa, la sección `por_defecto` se aplica a todas las
articulaciones y `articulaciones.<nombre>` a una sola. El número de
articulaciones n sale del perfil (orden = orden de `articulaciones`).

Estados de una articulación:
    activa     se mueve y (si su mando lo usa) entra al modelo dinámico.
    bloqueada  existe y está fija en `posicion_bloqueo` [rad, URDF]; su
               masa cuenta en el modelo; no se manda nada.
    ausente    no está montada: su subárbol no tiene masa en el modelo y
               no se manda nada. Todo lo que cuelga de ella debe estar
               también ausente.

Tipos de mando (sólo para articulaciones activas):
    corriente_con_modelo  GPI + inversa de B con M(q), g(q); sale [A].
    torque_sin_modelo     GPI con inercia constante; sale [N·m].
    posicion_directa      se publica la referencia de posición (servo).

Límites (todos editables desde la interfaz, pestaña Límites):
    corriente  limite_mando (máx, > 0) y limite_mando_inf (mín, < 0; por
               defecto -limite_mando). Siempre activos; no pueden pasar la
               corriente continua del motor ni el par del reductor.
    velocidad  velocidad_max (> 0) / velocidad_min (< 0) [rad/s] y
               aceleracion_max [rad/s²] (por defecto v_max_fisica y
               a_max_100pct). Se apagan con limitar_velocidad: false.
    posición   posicion_min / posicion_max [rad, URDF] (por defecto los del
               URDF; .inf = sin límite). Se apagan con limitar_posicion:
               false (también las paredes virtuales).
    limites.habilitados: false apaga los de velocidad y posición de todas.

Encoders (articulaciones con `medida: true`):
    incremental  leen 0 al encender: q_urdf = signo*q_raw + postura_encendido_urdf
    absoluto     ya vienen en convención URDF: q_urdf = signo*q_raw + offset_absoluto

Autor: Adán Medina Covarrubias
"""

from __future__ import annotations

import copy
import math
import os
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

import yaml

from .gpi import MODOS_SINTONIA, Sintonia

ESTADOS = ('activa', 'bloqueada', 'ausente')
MANDOS = ('corriente_con_modelo', 'torque_sin_modelo', 'posicion_directa')
ENCODERS = ('incremental', 'absoluto')
MODOS_TRAYECTORIA = ('velocidad', 'tiempo')
TIPOS_MANDO_ROS = ('float64_por_articulacion', 'float64_multiarray',
                   'joint_state')
# Cómo llega la medición:
#   joint_state              -> un sensor_msgs/JointState en topico_estado
#   float64_por_articulacion -> un std_msgs/Float64 por articulación
#                               (patron_topico_estado), p. ej. los
#                               /arm_feedback/jointN_deg del robot real
TIPOS_ESTADO_ROS = ('joint_state', 'float64_por_articulacion')
SHAPERS = ('ninguno', 'zv', 'zvd', 'ei')
PAROS = ('sin_corriente', 'congelar')
REFERENCIAS = ('relativa_arranque', 'urdf')


class ErrorConfig(ValueError):
    """Error de configuración con mensaje pensado para el usuario."""


# ----------------------------------------------------------------------
# Utilidades de YAML
# ----------------------------------------------------------------------
def fusionar(base: dict, encima: Optional[dict]) -> dict:
    """Fusión profunda: los dicts se combinan, el resto se reemplaza."""
    out = copy.deepcopy(base)
    for clave, valor in (encima or {}).items():
        if isinstance(valor, dict) and isinstance(out.get(clave), dict):
            out[clave] = fusionar(out[clave], valor)
        else:
            out[clave] = copy.deepcopy(valor)
    return out


def leer_yaml(ruta: str) -> dict:
    """Lee un YAML y devuelve un dict (vacío si el archivo está vacío)."""
    if not os.path.isfile(ruta):
        raise ErrorConfig(f'No existe el archivo de configuración: {ruta}')
    with open(ruta, 'r', encoding='utf-8') as f:
        try:
            datos = yaml.safe_load(f) or {}
        except yaml.YAMLError as exc:
            raise ErrorConfig(f'{ruta}: YAML inválido: {exc}') from exc
    if not isinstance(datos, dict):
        raise ErrorConfig(f'{ruta}: se esperaba un diccionario en la raíz')
    return datos


def resolver_ruta(ruta: str, buscar_paquete=None) -> str:
    """Resuelve package://paquete/sub/ruta y ~ en rutas de archivos."""
    if ruta.startswith('package://'):
        resto = ruta[len('package://'):]
        paquete, _, sub = resto.partition('/')
        if buscar_paquete is None:
            from ament_index_python.packages import (
                get_package_share_directory)
            buscar_paquete = get_package_share_directory
        return os.path.join(buscar_paquete(paquete), sub)
    return os.path.expanduser(ruta)


# ----------------------------------------------------------------------
# Estructuras
# ----------------------------------------------------------------------
@dataclass
class Articulacion:
    """Configuración final (ya fusionada y validada) de una articulación."""

    nombre: str
    indice: int
    estado: str
    mando: str
    medida: bool
    # Motor / actuador
    motor: str
    k_tau: float
    armadura_nominal: float
    limite_mando: float
    corriente_vacio: float
    ancho_friccion: float
    pendiente_max: float           # [A/s] (o N·m/s, rad/s) 0 = sin límite
    inercia_constante: float
    amortiguamiento_viscoso: float  # [N·m·s/rad] feedforward b * q*'
    # Interfaz y medición
    signo: float
    encoder: str
    postura_encendido_urdf: float
    offset_absoluto: float
    nombre_en_estado: str
    nombre_en_mando: str
    unidad_posicion: str
    # Modelo
    posicion_bloqueo: float
    # Trayectoria y límites de movimiento
    v_max_fisica: float
    a_max_100pct: float
    jerk_max_100pct: float
    velocidad_max: float           # [rad/s] > 0 (sentido positivo)
    velocidad_min: float           # [rad/s] < 0 (sentido negativo)
    aceleracion_max: float         # [rad/s^2]
    limitar_velocidad: bool
    posicion_min: Optional[float]  # [rad, URDF] None = la del URDF
    posicion_max: Optional[float]
    limitar_posicion: bool
    limite_mando_inf: float        # [A o N·m] < 0
    # Control (GPI): por polos o por (ζ, wn, ε)
    sintonia: Sintonia
    beta: float
    # Calibración (autotune; editables a mano)
    alfa: float
    armadura: float                # la que usa el modelo del control
    friccion_coulomb: float        # [A] (o N·m) compensación de fricción
    alfa_gravedad: float
    # Seguridad
    margen_limite: float           # [rad] pared virtual antes del límite URDF
    rigidez_pared: float           # [1/s^2] aceleración por rad de penetración
    amortiguamiento_pared: float   # [1/s]
    salto_max: float               # [rad] salto máximo por muestra
    desenvolver: Optional[bool]    # None = automático (continuous)
    # Límites del URDF (los completa el modelo)
    limite_inferior: float = -math.inf
    limite_superior: float = math.inf
    continua: bool = False

    @property
    def polos(self) -> List[float]:
        """-Re de los 4 polos (= λi si son reales)."""
        return list(self.sintonia.polos)

    @property
    def movible(self) -> bool:
        """True si se le generan trayectorias (activa)."""
        return self.estado == 'activa'

    @property
    def en_modelo(self) -> bool:
        """True si es coordenada libre del modelo dinámico reducido."""
        return self.estado == 'activa' and self.mando == 'corriente_con_modelo'

    @property
    def usa_gpi(self) -> bool:
        """True si se controla con el lazo GPI (no posición directa)."""
        return self.estado == 'activa' and self.mando != 'posicion_directa'

    @property
    def requiere_medicion(self) -> bool:
        """True si el control debe recibir su posición para arrancar."""
        return self.estado == 'activa' and self.medida


@dataclass
class ConfigBrazo:
    """Configuración completa del brazo para el control."""

    nombre: str
    urdf: str
    articulaciones: List[Articulacion]
    interfaz: Dict[str, Any]
    lazo: Dict[str, Any]
    trayectoria: Dict[str, Any]
    seguridad: Dict[str, Any]
    shaper: Dict[str, Any]
    supervisor: Dict[str, Any]
    autotune: Dict[str, Any]
    diagnostico: Dict[str, Any]
    ganancias: Dict[str, Any]
    limites: Dict[str, Any]
    archivos: List[str] = field(default_factory=list)
    crudo: Dict[str, Any] = field(default_factory=dict)
    # cambios automáticos hechos al cargar (p. ej. ganancias escaladas a la
    # frecuencia del lazo); el control los escribe en el log
    notas: List[str] = field(default_factory=list)

    # --- vistas útiles ---
    @property
    def nombres(self) -> List[str]:
        """Nombres de todas las articulaciones del perfil."""
        return [a.nombre for a in self.articulaciones]

    def por_estado(self, estado: str) -> List[Articulacion]:
        """Articulaciones en un estado dado."""
        return [a for a in self.articulaciones if a.estado == estado]

    @property
    def movibles(self) -> List[Articulacion]:
        """Articulaciones activas, en orden."""
        return [a for a in self.articulaciones if a.movible]

    def articulacion(self, nombre: str) -> Articulacion:
        """Busca una articulación por nombre."""
        for a in self.articulaciones:
            if a.nombre == nombre:
                return a
        raise ErrorConfig(f'No existe la articulación "{nombre}" en el perfil')

    def resumen(self) -> str:
        """Texto corto con el estado de cada articulación."""
        partes = []
        for a in self.articulaciones:
            extra = f'/{a.mando}' if a.estado == 'activa' else ''
            partes.append(f'{a.nombre}={a.estado}{extra}')
        return ', '.join(partes)


# ----------------------------------------------------------------------
# Valores por defecto de cada articulación
# ----------------------------------------------------------------------
DEFAULTS_ARTICULACION: Dict[str, Any] = {
    'estado': 'activa',
    'mando': 'corriente_con_modelo',
    'medida': True,
    'motor': '',
    'limite_mando': 1.0,
    'ancho_friccion': 0.1,
    'pendiente_max': 0.0,
    'inercia_constante': 1.0,
    'amortiguamiento_viscoso': 0.0,
    'signo': 1.0,
    'encoder': 'incremental',
    'postura_encendido_urdf': 0.0,
    'offset_absoluto': 0.0,
    'nombre_en_estado': '',
    'nombre_en_mando': '',
    'unidad_posicion': 'rad',
    'posicion_bloqueo': 0.0,
    'v_max_fisica': 1.0,
    'a_max_100pct': 2.0,
    'jerk_max_100pct': 0.0,
    'velocidad_max': None,         # None: v_max_fisica
    'velocidad_min': None,         # None: -v_max_fisica
    'aceleracion_max': None,       # None: a_max_100pct
    'limitar_velocidad': True,
    'posicion_min': None,          # None: límite del URDF
    'posicion_max': None,
    'limitar_posicion': True,
    'limite_mando_inf': None,      # None: -limite_mando
    'sintonia': None,              # polos | zeta (None: polos)
    'polos': [],
    'wn': 10.0,
    'zeta': 1.0,
    'eps': 0.25,
    'relacion_observador': 5.0,    # sólo si no hay `polos` (formato viejo)
    'beta': 1.0,
    'alfa': 1.0,
    'armadura': None,
    'friccion_coulomb': None,
    'alfa_gravedad': 1.0,
    'margen_limite': 0.05,
    'rigidez_pared': 400.0,
    'amortiguamiento_pared': 40.0,
    'salto_max': 0.5,
    'desenvolver': None,
}

DEFAULTS_SECCIONES: Dict[str, Dict[str, Any]] = {
    'interfaz': {
        'tipo_estado': 'joint_state',
        'topico_estado': '/joint_states',
        # Sólo con tipo_estado float64_por_articulacion. {n} = número de la
        # articulación en el perfil (1, 2, ...); {articulacion} =
        # nombre_en_estado. Una articulación puede traer su `topico_estado`.
        'patron_topico_estado': '/arm_feedback/joint{n}_deg',
        'unidad_estado': 'deg',          # rad | deg (sólo Float64)
        # [s] tras la primera muestra nueva, cuánto se espera a las demás
        # antes de ejecutar el paso con las que haya (0 = 1 periodo).
        'espera_max_estado': 0.0,
        # Si no está vacío, el control re-publica ahí la medición como
        # sensor_msgs/JointState [rad] (lo que hacía arm_feedback_translator
        # en /joint_states), para RViz u otros nodos. "" = no publicar.
        'topico_publicar_estado': '',
        'qos_estado_best_effort': False,
        'tipo_mando': 'float64_por_articulacion',
        'patron_topico_mando': '/brazo/{articulacion}/cmd_actuador',
        'topico_mando_unico': '/brazo/cmd_actuador',
        'patron_topico_fuerza': '/model/mi_rover/joint/{articulacion}/cmd_force',
        'topico_objetivo_deg': '/brazo/objetivo_deg',
        'topico_objetivo_rad': '/target_joint_states',
        'topico_objetivo_nombres_deg': '/brazo/objetivo_nombres_deg',
        'topico_heartbeat': '/brazo/interfaz/heartbeat',
        'usar_stamp_medicion': True,
    },
    'lazo': {
        'frecuencia_control': 200.0,
        'referencia_objetivos': 'relativa_arranque',
        'feedforward_gravedad': True,
        'feedforward_aceleracion': True,
        'rampa_gravedad': 1.0,
        'antiwindup_ganancia': 1.0,
        'factor_inercia_sup': 1.25,
        'factor_gravedad_sup': 1.15,
        'margen_corriente_trayectoria': 0.9,
        'incluir_armadura': True,
        'habilitar_al_arrancar': True,
        # true: todas las articulaciones arrancan con el mando apagado
        # (corriente cero) y se encienden una por una; un paro o una
        # falla las vuelve a apagar.
        'arrancar_apagadas': False,
        # Si el polo más rápido no cabe en la frecuencia del lazo
        # (|λ|·dt > limite_polo_dt), escala las ganancias en vez de
        # rechazar la configuración (p. ej. ωn 8 -> 5.6 a 50 Hz).
        'ajustar_ganancias_a_frecuencia': True,
        'limite_polo_dt': 0.45,
        # C(q, q*') q*' en el feedforward (movimientos rápidos)
        'feedforward_coriolis': True,
    },
    'trayectoria': {
        'factor_100pct': 0.5,
        'velocidad_pct_defecto': 50.0,
        'velocidad_pct_min': 1.0,
        'duracion_minima': 0.5,
        'objetivo_fuera_de_rango': 'recortar',
        'modo': 'velocidad',          # velocidad (%) | tiempo (s)
        'duracion_defecto': 2.0,      # [s] modo tiempo
        'duracion_max': 60.0,         # [s] tope de lo que se puede pedir
        # Velocidad de movimiento [rad/s]: 100 % = esta velocidad para la
        # articulación que más se mueve. 0 = automática (la menor de las
        # velocidades máximas de las articulaciones activas).
        'velocidad_movimiento': 0.0,
        'generar': True,              # false = sin polinomio: ver abajo
        # Con generar: false, cómo entra el objetivo:
        #   td      -> diferenciador de seguimiento de Han (ADRC): el escalón
        #              o la señal se siguen en tiempo mínimo, sin
        #              sobreimpulso, con |q*''| <= a_max y |q*'| <= v
        #   ninguno -> escalón crudo al lazo (sólo para pruebas: se pasa)
        'filtro_escalon': 'td',
        'td_h0': 0.02,                # [s] factor de filtrado del TD
        # Con generar: true, si los objetivos llegan en FLUJO (cada
        # <= intervalo_flujo s, p. ej. una función que mandas en vivo) se
        # siguen con el TD (con la velocidad estimada de la señal); un
        # objetivo aislado (escalón) usa el polinomio. false = siempre
        # polinomio.
        'td_en_flujo': True,
        'intervalo_flujo': 0.25,      # [s]
        # tope de aceleración del TD según la corriente que sobra en la
        # postura: margen·I_lím·K - f_g·|g| (modelo nominal por defecto)
        'td_margen_corriente': 0.95,
        'td_factor_inercia': 1.0,
        'td_factor_gravedad': 1.0,
    },
    'seguridad': {
        'watchdog_congelar': 0.02,
        'watchdog_quitar': 0.10,
        'paro_accion': 'sin_corriente',
        'heartbeat_timeout': 0.5,
        'muestras_invalidas_max': 10,
        'error_max_deg': 30.0,
        'accion_error': 'sostener',
        'gracia_aborto': 1.5,
        # Interruptores de las protecciones (pestaña Límites > Seguridad)
        'watchdog': True,               # vigilar que llegue la medición
        'alargar_por_corriente': True,  # alargar trayectorias que saturarían
        'limitar_error': True,          # error de seguimiento máximo
        'limitar_pendiente': True,      # pendiente máxima del mando
        'filtrar_saltos': True,         # rechazar saltos del encoder
    },
    'shaper': {
        'tipo': 'ninguno',
        'frecuencia_hz': 2.0,
        'amortiguamiento': 0.05,
        'tolerancia_ei': 0.05,
        'ciclos_modo_min': 1.0,
    },
    'supervisor': {
        'habilitado': True,
        'umbral_sobreimpulso_deg': 0.5,
        'umbral_sobreimpulso_pct': 2.0,
        'cruces_max': 2,
        'factor_reduccion': 0.85,
        'wn_min': 2.0,
        'ventana': 1.5,
        'banda_cruces_deg': 0.05,
        'desplazamiento_min_deg': 3.0,
        'wn_min_relativo': 0.6,
    },
    'autotune': {
        'factor_corriente': 0.6,
        'amplitud_deg': 4.0,
        'velocidad_pct': 60.0,
        'repeticiones': 3,
        'error_aborto_deg': 8.0,
        'k_objetivo': 1.0,
        'paso_wn': 1.25,
        'wn_max': 30.0,
        'margen_wn': 0.35,
        'amplitud_wn_deg': 2.0,
        'posturas': {},
        'ajustar_ancho_banda': False,  # true: también sube wn (etapa 3)
    },
    'ganancias': {
        'predeterminada': 'polos',    # polos | zeta (vista de Inicio)
    },
    'limites': {
        'habilitados': True,          # false: sin límites de vel. y posición
    },
    'diagnostico': {
        'publicar': True,
        'frecuencia': 50.0,
        'periodo_log': 0.0,
    },
}


# ----------------------------------------------------------------------
# Construcción
# ----------------------------------------------------------------------
def _num(valor, nombre: str, ctx: str) -> float:
    try:
        x = float(valor)
    except (TypeError, ValueError) as exc:
        raise ErrorConfig(f'{ctx}: "{nombre}" debe ser un número '
                          f'(llegó {valor!r})') from exc
    if math.isnan(x):
        raise ErrorConfig(f'{ctx}: "{nombre}" no puede ser NaN')
    return x


def _elegir(valor, opciones, nombre: str, ctx: str) -> str:
    if valor not in opciones:
        raise ErrorConfig(f'{ctx}: {nombre}="{valor}" no válido; usa uno de '
                          f'{list(opciones)}')
    return valor


def polos_desde(datos: dict) -> List[float]:
    """Polos [λ1..λ4] (rad/s) desde `polos` o desde wn y la relación."""
    polos = datos.get('polos') or []
    if polos:
        return [float(p) for p in polos]
    wn = float(datos.get('wn', 10.0))
    r = float(datos.get('relacion_observador', 5.0))
    return [wn, wn, r * wn, r * wn]


def sintonia_desde(datos: dict, ctx: str = '') -> Sintonia:
    """Sintonía de una articulación.

    sintonia: "polos" (o sin indicar) -> `polos` (o wn y la relación, el
    formato viejo); sintonia: "zeta" -> wn, zeta, eps, zeta_observador.
    """
    modo = datos.get('sintonia') or 'polos'
    zo = datos.get('zeta_observador')
    if zo not in (None, 0, 0.0) and modo == 'zeta' and \
            abs(float(zo) - float(datos.get('zeta', 0.0))) > 1e-9:
        raise ErrorConfig(f'{ctx}: "zeta_observador" ya no existe (el '
                          f'observador usa el mismo ζ); bórralo del YAML')
    if modo not in MODOS_SINTONIA:
        raise ErrorConfig(f'{ctx}: sintonia="{modo}" no válida; usa '
                          f'{list(MODOS_SINTONIA)}')
    try:
        if modo == 'polos':
            polos = polos_desde(datos)
            if len(polos) != 4:
                raise ValueError(f'"polos" debe tener 4 valores (llegaron '
                                 f'{len(polos)})')
            s = Sintonia(modo='polos', polos=tuple(polos))
        else:
            s = Sintonia(modo='zeta', wn=_num(datos['wn'], 'wn', ctx),
                         zeta=_num(datos['zeta'], 'zeta', ctx),
                         eps=_num(datos['eps'], 'eps', ctx))
        s.validar()
    except ValueError as exc:
        raise ErrorConfig(f'{ctx}: {exc}') from None
    return s.completa()


def construir(capas: List[dict], nombres_archivo: List[str],
              montadas: int = 0, estados: Optional[Dict[str, str]] = None,
              buscar_paquete=None) -> ConfigBrazo:
    """Fusiona las capas y devuelve la configuración validada."""
    datos: dict = {}
    for capa in capas:
        datos = fusionar(datos, capa)
    nombre = str(datos.get('nombre', 'brazo'))
    if 'urdf' not in datos:
        raise ErrorConfig('El perfil debe indicar "urdf" (ruta o package://)')
    urdf = resolver_ruta(str(datos['urdf']), buscar_paquete)

    arts_datos = datos.get('articulaciones') or {}
    if not isinstance(arts_datos, dict) or not arts_datos:
        raise ErrorConfig('El perfil debe tener la sección "articulaciones" '
                          'con al menos una articulación')
    motores = datos.get('motores') or {}
    por_defecto = fusionar(DEFAULTS_ARTICULACION,
                           datos.get('por_defecto') or {})

    # Sobrescrituras de estado: montadas=N deja ausentes desde la N+1.
    nombres = list(arts_datos.keys())
    estados = dict(estados or {})
    if montadas and montadas > 0:
        if montadas > len(nombres):
            raise ErrorConfig(f'montadas={montadas} pero el perfil tiene '
                              f'{len(nombres)} articulaciones')
        for nom in nombres[montadas:]:
            estados.setdefault(nom, 'ausente')
    for nom in estados:
        if nom not in nombres:
            raise ErrorConfig(f'estados: la articulación "{nom}" no está en '
                              f'el perfil ({nombres})')

    articulaciones: List[Articulacion] = []
    for idx, nom in enumerate(nombres):
        crudo = fusionar(por_defecto, arts_datos[nom] or {})
        if nom in estados:
            crudo['estado'] = estados[nom]
        articulaciones.append(
            _construir_articulacion(nom, idx, crudo, motores))

    secciones = {}
    for sec, defaults in DEFAULTS_SECCIONES.items():
        secciones[sec] = fusionar(defaults, datos.get(sec) or {})

    cfg = ConfigBrazo(
        nombre=nombre, urdf=urdf, articulaciones=articulaciones,
        archivos=list(nombres_archivo), crudo=datos, **secciones)
    validar(cfg)
    return cfg


def _construir_articulacion(nom: str, idx: int, d: dict,
                            motores: dict) -> Articulacion:
    ctx = f'articulaciones.{nom}'
    estado = _elegir(d['estado'], ESTADOS, 'estado', ctx)
    mando = _elegir(d['mando'], MANDOS, 'mando', ctx)
    encoder = _elegir(d['encoder'], ENCODERS, 'encoder', ctx)

    # Parámetros del motor (k_tau, armadura nominal, i0) si se indicó uno.
    k_tau, armadura_nom, i0 = 1.0, 0.0, 0.0
    motor = str(d.get('motor') or '')
    if mando == 'corriente_con_modelo':
        if not motor:
            raise ErrorConfig(f'{ctx}: el mando "corriente_con_modelo" '
                              f'necesita "motor"')
        if motor not in motores:
            raise ErrorConfig(f'{ctx}: motor "{motor}" no está en la sección '
                              f'"motores" ({list(motores)})')
        m = motores[motor]
        ctxm = f'motores.{motor}'
        kt_caja = _num(m.get('k_t_caja'), 'k_t_caja', ctxm)
        n_s = _num(m.get('relacion_sinfin', 1.0), 'relacion_sinfin', ctxm)
        eta_s = _num(m.get('eficiencia_sinfin', 1.0), 'eficiencia_sinfin',
                     ctxm)
        n_c = _num(m.get('relacion_caja', 1.0), 'relacion_caja', ctxm)
        j_rot = _num(m.get('inercia_rotor', 0.0), 'inercia_rotor', ctxm)
        k_tau = kt_caja * n_s * eta_s
        armadura_nom = j_rot * (n_c * n_s) ** 2
        i0 = _num(m.get('corriente_vacio', 0.0), 'corriente_vacio', ctxm)
        i_cont = m.get('corriente_continua')
        par_cont = m.get('par_continuo_salida')
        lim = _num(d['limite_mando'], 'limite_mando', ctx)
        if i_cont is not None and lim > float(i_cont) + 1e-9:
            raise ErrorConfig(
                f'{ctx}: limite_mando={lim} A supera la corriente continua '
                f'del motor ({float(i_cont)} A)')
        if par_cont is not None and lim * k_tau > float(par_cont) + 1e-6:
            raise ErrorConfig(
                f'{ctx}: limite_mando={lim} A da {lim * k_tau:.1f} N·m '
                f'(K_tau={k_tau:.3f}) y supera el par continuo de la salida '
                f'({float(par_cont)} N·m). Máximo: '
                f'{float(par_cont) / k_tau:.2f} A')
    if d.get('k_tau') is not None:          # sobrescritura explícita
        k_tau = _num(d['k_tau'], 'k_tau', ctx)
    if d.get('corriente_vacio') is not None:
        i0 = _num(d['corriente_vacio'], 'corriente_vacio', ctx)

    armadura = d.get('armadura')
    armadura = armadura_nom if armadura is None else _num(
        armadura, 'armadura', ctx)
    fc = d.get('friccion_coulomb')
    fc = i0 if fc is None else _num(fc, 'friccion_coulomb', ctx)

    sintonia = sintonia_desde(d, ctx)
    lim_sup = _num(d['limite_mando'], 'limite_mando', ctx)
    lim_inf = (-lim_sup if d.get('limite_mando_inf') is None else
               _num(d['limite_mando_inf'], 'limite_mando_inf', ctx))
    if mando == 'corriente_con_modelo':
        i_cont = motores[motor].get('corriente_continua')
        par_cont = motores[motor].get('par_continuo_salida')
        if i_cont is not None and -lim_inf > float(i_cont) + 1e-9:
            raise ErrorConfig(f'{ctx}: limite_mando_inf={lim_inf} A supera la '
                              f'corriente continua del motor '
                              f'({float(i_cont)} A)')
        if par_cont is not None and -lim_inf * k_tau > float(par_cont) + 1e-6:
            raise ErrorConfig(f'{ctx}: limite_mando_inf={lim_inf} A supera el '
                              f'par continuo de la salida (mínimo '
                              f'{-float(par_cont) / k_tau:.2f} A)')
    v_fis = _num(d['v_max_fisica'], 'v_max_fisica', ctx)
    v_max = v_fis if d.get('velocidad_max') is None else _num(
        d['velocidad_max'], 'velocidad_max', ctx)
    v_min = -v_fis if d.get('velocidad_min') is None else _num(
        d['velocidad_min'], 'velocidad_min', ctx)
    a_fis = _num(d['a_max_100pct'], 'a_max_100pct', ctx)
    a_max = a_fis if d.get('aceleracion_max') is None else _num(
        d['aceleracion_max'], 'aceleracion_max', ctx)
    p_min = None if d.get('posicion_min') is None else _num(
        d['posicion_min'], 'posicion_min', ctx)
    p_max = None if d.get('posicion_max') is None else _num(
        d['posicion_max'], 'posicion_max', ctx)

    signo = _num(d['signo'], 'signo', ctx)
    if signo not in (1.0, -1.0):
        raise ErrorConfig(f'{ctx}: signo debe ser 1.0 o -1.0')
    unidad = _elegir(d['unidad_posicion'], ('rad', 'deg'), 'unidad_posicion',
                     ctx)
    desenv = d.get('desenvolver')

    art = Articulacion(
        nombre=nom, indice=idx, estado=estado, mando=mando,
        medida=bool(d['medida']), motor=motor, k_tau=k_tau,
        armadura_nominal=armadura_nom,
        limite_mando=lim_sup, limite_mando_inf=lim_inf,
        corriente_vacio=i0,
        ancho_friccion=_num(d['ancho_friccion'], 'ancho_friccion', ctx),
        pendiente_max=_num(d['pendiente_max'], 'pendiente_max', ctx),
        inercia_constante=_num(d['inercia_constante'], 'inercia_constante',
                               ctx),
        amortiguamiento_viscoso=_num(d['amortiguamiento_viscoso'],
                                     'amortiguamiento_viscoso', ctx),
        signo=signo, encoder=encoder,
        postura_encendido_urdf=_num(d['postura_encendido_urdf'],
                                    'postura_encendido_urdf', ctx),
        offset_absoluto=_num(d['offset_absoluto'], 'offset_absoluto', ctx),
        nombre_en_estado=str(d['nombre_en_estado'] or nom),
        nombre_en_mando=str(d['nombre_en_mando'] or nom),
        unidad_posicion=unidad,
        posicion_bloqueo=_num(d['posicion_bloqueo'], 'posicion_bloqueo', ctx),
        v_max_fisica=v_fis, a_max_100pct=a_fis,
        jerk_max_100pct=_num(d['jerk_max_100pct'], 'jerk_max_100pct', ctx),
        velocidad_max=v_max, velocidad_min=v_min, aceleracion_max=a_max,
        limitar_velocidad=bool(d['limitar_velocidad']),
        posicion_min=p_min, posicion_max=p_max,
        limitar_posicion=bool(d['limitar_posicion']),
        sintonia=sintonia, beta=_num(d['beta'], 'beta', ctx),
        alfa=_num(d['alfa'], 'alfa', ctx), armadura=armadura,
        friccion_coulomb=fc,
        alfa_gravedad=_num(d['alfa_gravedad'], 'alfa_gravedad', ctx),
        margen_limite=_num(d['margen_limite'], 'margen_limite', ctx),
        rigidez_pared=_num(d['rigidez_pared'], 'rigidez_pared', ctx),
        amortiguamiento_pared=_num(d['amortiguamiento_pared'],
                                   'amortiguamiento_pared', ctx),
        salto_max=_num(d['salto_max'], 'salto_max', ctx),
        desenvolver=None if desenv is None else bool(desenv),
    )
    return art


def topico_estado_de(cfg: 'ConfigBrazo', a: Articulacion) -> str:
    """Tópico Float64 de la medición de `a` (tipo_estado
    float64_por_articulacion): el `topico_estado` propio de la articulación
    o el patrón de la interfaz con {n} (1, 2, ...) y {articulacion}."""
    propio = ((cfg.crudo.get('articulaciones') or {}).get(a.nombre) or {}
              ).get('topico_estado')
    if propio:
        return str(propio)
    try:
        return str(cfg.interfaz['patron_topico_estado']).format(
            n=a.indice + 1, articulacion=a.nombre_en_estado)
    except (KeyError, IndexError, ValueError) as exc:
        raise ErrorConfig(f'interfaz.patron_topico_estado: sólo admite '
                          f'{{n}} y {{articulacion}} ({exc})') from None


def validar(cfg: ConfigBrazo) -> None:
    """Revisa rangos y coherencia; lanza ErrorConfig con mensaje claro."""
    for a in cfg.articulaciones:
        ctx = f'articulaciones.{a.nombre}'
        if a.limite_mando <= 0.0:
            raise ErrorConfig(f'{ctx}: limite_mando debe ser > 0')
        if a.limite_mando_inf >= 0.0:
            raise ErrorConfig(f'{ctx}: limite_mando_inf debe ser < 0 (el '
                              f'mínimo de la corriente, p. ej. -2.5)')
        if a.movible and not (a.velocidad_max > 0.0 > a.velocidad_min):
            raise ErrorConfig(f'{ctx}: debe cumplirse velocidad_min < 0 < '
                              f'velocidad_max')
        if a.movible and a.aceleracion_max <= 0.0:
            raise ErrorConfig(f'{ctx}: aceleracion_max debe ser > 0')
        if (a.posicion_min is not None and a.posicion_max is not None
                and not a.posicion_min < a.posicion_max):
            raise ErrorConfig(f'{ctx}: posicion_min debe ser menor que '
                              f'posicion_max')
        if not 0.05 <= a.beta <= 1.5:
            raise ErrorConfig(f'{ctx}: beta={a.beta} fuera de [0.05, 1.5]')
        if not 0.05 <= a.alfa <= 20.0:
            raise ErrorConfig(f'{ctx}: alfa={a.alfa} fuera de [0.05, 20]')
        if a.armadura < 0.0:
            raise ErrorConfig(f'{ctx}: armadura no puede ser negativa')
        if a.movible and (a.v_max_fisica <= 0.0 or a.a_max_100pct <= 0.0):
            raise ErrorConfig(f'{ctx}: v_max_fisica y a_max_100pct deben '
                              f'ser > 0')
        if a.mando == 'torque_sin_modelo' and a.inercia_constante <= 0.0:
            raise ErrorConfig(f'{ctx}: inercia_constante debe ser > 0')
    f = float(cfg.lazo['frecuencia_control'])
    if f <= 0.0:
        raise ErrorConfig('lazo.frecuencia_control debe ser > 0')
    dt = 1.0 / f
    lim_dt = float(cfg.lazo.get('limite_polo_dt', 0.45))
    for a in cfg.articulaciones:
        if a.usa_gpi and cfg.lazo.get('ajustar_ganancias_a_frecuencia', True):
            # Las ganancias se ajustan solas a la frecuencia del lazo: si el
            # polo más rápido no cabe (|λ|·dt > limite_polo_dt), se escalan
            # todos los polos (misma forma: mismo ζ y ε) en vez de rechazar.
            rapido = max(abs(complex(x)) for x in a.sintonia.raices())
            if rapido * dt > lim_dt:
                factor = lim_dt / (rapido * dt)
                antes = a.sintonia.wn_efectivo()
                a.sintonia = a.sintonia.escalada(factor)
                cfg.notas.append(
                    f'{a.nombre}: a {f:.0f} Hz el polo rápido '
                    f'({rapido:.0f} rad/s) no cabe; ωn {antes:.2f} -> '
                    f'{a.sintonia.wn_efectivo():.2f} rad/s (misma forma)')
        if a.usa_gpi:
            try:
                a.sintonia.validar(dt)
            except ValueError as exc:
                raise ErrorConfig(f'articulaciones.{a.nombre}: {exc}. O sube '
                                  f'la frecuencia.') from None
    _elegir(cfg.interfaz['tipo_mando'], TIPOS_MANDO_ROS, 'tipo_mando',
            'interfaz')
    _elegir(cfg.interfaz['tipo_estado'], TIPOS_ESTADO_ROS, 'tipo_estado',
            'interfaz')
    _elegir(cfg.interfaz['unidad_estado'], ('rad', 'deg'), 'unidad_estado',
            'interfaz')
    if _num(cfg.interfaz['espera_max_estado'], 'espera_max_estado',
            'interfaz') < 0.0:
        raise ErrorConfig('interfaz.espera_max_estado debe ser >= 0')
    if cfg.interfaz['tipo_estado'] == 'float64_por_articulacion':
        vistos: Dict[str, str] = {}
        for a in cfg.articulaciones:
            if not a.requiere_medicion:
                continue
            t = topico_estado_de(cfg, a)
            if t in vistos:
                raise ErrorConfig(
                    f'interfaz: {a.nombre} y {vistos[t]} leerían el mismo '
                    f'tópico de estado "{t}". Usa {{n}} o {{articulacion}} '
                    f'en patron_topico_estado o da a cada una su '
                    f'`topico_estado`.')
            vistos[t] = a.nombre
        pub = cfg.interfaz.get('topico_publicar_estado')
        if pub and pub in vistos:
            raise ErrorConfig(f'interfaz.topico_publicar_estado "{pub}" es '
                              f'el tópico de medición de {vistos[pub]}')
    _elegir(cfg.shaper['tipo'], SHAPERS, 'tipo', 'shaper')
    _elegir(cfg.seguridad['paro_accion'], PAROS, 'paro_accion', 'seguridad')
    _elegir(cfg.seguridad['accion_error'], ('sostener', 'sin_corriente'),
            'accion_error', 'seguridad')
    _elegir(cfg.lazo['referencia_objetivos'], REFERENCIAS,
            'referencia_objetivos', 'lazo')
    _elegir(cfg.trayectoria['modo'], MODOS_TRAYECTORIA, 'modo', 'trayectoria')
    _elegir(cfg.ganancias['predeterminada'], MODOS_SINTONIA, 'predeterminada',
            'ganancias')
    if float(cfg.trayectoria['velocidad_movimiento']) < 0.0:
        raise ErrorConfig('trayectoria.velocidad_movimiento debe ser >= 0 '
                          '(0 = automática)')
    dd = float(cfg.trayectoria['duracion_defecto'])
    dmax = float(cfg.trayectoria['duracion_max'])
    if not 0.0 < dd <= dmax:
        raise ErrorConfig(f'trayectoria: debe cumplirse 0 < duracion_defecto '
                          f'({dd}) <= duracion_max ({dmax})')
    _elegir(cfg.trayectoria['objetivo_fuera_de_rango'],
            ('recortar', 'rechazar'), 'objetivo_fuera_de_rango',
            'trayectoria')
    wc, wq = (float(cfg.seguridad['watchdog_congelar']),
              float(cfg.seguridad['watchdog_quitar']))
    if not 0.0 < wc < wq:
        raise ErrorConfig('seguridad: debe cumplirse 0 < watchdog_congelar '
                          '< watchdog_quitar')
    if not cfg.movibles:
        raise ErrorConfig('No hay ninguna articulación activa: revisa '
                          '"estado" y los parámetros montadas/estados')


def validar_arbol(cfg: ConfigBrazo, padres: Dict[str, Optional[str]]) -> None:
    """Todo lo que cuelga de una articulación ausente debe estar ausente.

    Args:
        padres: nombre -> nombre de la articulación padre (None en la raíz),
            sólo para articulaciones del perfil.
    """
    estado = {a.nombre: a.estado for a in cfg.articulaciones}
    for nom, est in estado.items():
        if est == 'ausente':
            continue
        p = padres.get(nom)
        while p is not None:
            if estado.get(p) == 'ausente':
                raise ErrorConfig(
                    f'{nom} está "{est}" pero cuelga de {p}, que está '
                    f'"ausente". Si {p} no está montada, {nom} tampoco: '
                    f'márcala "ausente".')
            p = padres.get(p)


def cargar(perfil: str, plataforma: str = '', ajustes: str = '',
           montadas: int = 0, estados: Optional[Dict[str, str]] = None,
           buscar_paquete=None) -> ConfigBrazo:
    """Lee los archivos de cada capa y construye la configuración."""
    capas, archivos = [], []
    for ruta in (perfil, plataforma, ajustes):
        if not ruta:
            continue
        if ruta == ajustes and not os.path.isfile(ruta):
            continue            # los ajustes guardados son opcionales
        capas.append(leer_yaml(ruta))
        archivos.append(ruta)
    if not capas:
        raise ErrorConfig('No se indicó ningún perfil de brazo')
    return construir(capas, archivos, montadas, estados, buscar_paquete)


def parsear_estados(texto: str) -> Dict[str, str]:
    """Convierte "Joint_2=ausente,Joint_3=bloqueada" en un dict."""
    out: Dict[str, str] = {}
    for parte in (texto or '').replace(';', ',').split(','):
        parte = parte.strip()
        if not parte:
            continue
        if '=' not in parte:
            raise ErrorConfig(f'estados: "{parte}" debe tener la forma '
                              f'Nombre=estado')
        nom, est = (s.strip() for s in parte.split('=', 1))
        _elegir(est, ESTADOS, f'estado de {nom}', 'estados')
        out[nom] = est
    return out
