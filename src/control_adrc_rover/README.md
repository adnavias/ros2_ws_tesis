# Guía de uso — Control del brazo del rover (versión 2)

Paquetes ROS 2: `control_adrc_rover`, `control_adrc_interfaces`, `control_adrc_gui`
Autor del sistema: Ing. Adán Medina Covarrubias

Esta guía está pensada para alguien que nunca ha visto el código. Explica qué hace el sistema, cómo arrancarlo (en simulación y en el robot), cómo mandarle posiciones al brazo, cómo usar la interfaz web, qué entra y qué sale, cómo se configura y qué hacer si algo falla. No hace falta saber Python para usarlo.

## Contenido

1. ¿Qué es esto? (resumen en un minuto)
2. Qué cambió respecto a la versión anterior
3. Conceptos mínimos de ROS 2
4. Cómo fluye la información
5. Archivos del sistema y dónde están
6. Instalación y compilación
7. Uso en simulación, paso a paso
8. Cómo mandar posiciones al brazo
9. La interfaz web
10. Qué entra y qué sale (tópicos, servicios, acciones, parámetros)
11. Qué hace cada programa
12. Configuración: perfil, plataforma y ajustes
13. El control por dentro: polos, kappa, beta y protecciones
14. Robot real (Jetson)
15. Autotuning y supervisor
16. Base elástica: conformador y estimación del modo
17. Pruebas automáticas
18. Problemas comunes
19. Reglas de seguridad
20. Valores supuestos que conviene verificar
21. Glosario

---

## 1. ¿Qué es esto? (resumen en un minuto)

El control sirve para cualquier brazo serial de hasta 5 articulaciones descrito por un URDF. El brazo principal tiene:

| Art. | Función | Actuador | Mando |
|---|---|---|---|
| J1 | Base giratoria | Yellow Jacket + sinfín | corriente [A] |
| J2 | Hombro | Maxon EC 60 flat + GSW 62 A 100:1 | corriente [A] |
| J3 | Codo | Maxon EC 60 flat + GSW 62 A 100:1 | corriente [A] |
| J4 | Muñeca | Yellow Jacket + sinfín | corriente [A] |
| J5 | Actuador final | Servo de rotación continua | posición directa |

Tú le dices al brazo "ve a estos ángulos" (en grados). El sistema:

1. Calcula una trayectoria suave (polinomio de 9.º grado) desde donde va hasta donde quieres.
2. Mide la posición de cada articulación (200 veces por segundo).
3. Con un compensador GPI (Sira-Ramírez, familia ADRC) calcula la aceleración necesaria y la convierte en corriente con el modelo del brazo, i = K⁻¹ (β·M(q)·v + g(q)).
4. Limita la corriente para proteger motores y reductores y publica el mando.

Cada articulación puede estar **activa** (se controla), **bloqueada** (fija, su masa cuenta) o **ausente** (no está montada, su masa no cuenta). Así funciona igual con el brazo completo, con sólo J1 y J2, o con sólo J1.

Además hay una **interfaz web** opcional que corre en paralelo. El control funciona completo sin ella.

## 2. Qué cambió respecto a la versión anterior

| Antes | Ahora |
|---|---|
| Arreglos fijos de 5 valores en el YAML | Configuración por articulación; n sale del perfil |
| El modelo siempre incluía las 5 masas | Estados activa/bloqueada/ausente; modelo reducido con Pinocchio |
| `brazo_adrc.yaml` / `brazo_real.yaml` | Perfil del brazo + plataforma (sim/real) + ajustes guardados |
| zeta del par dominante | Los 4 polos reales del GPI, configurables |
| Polos [10, 10, 50, 50] (aprox.) | Polos por defecto [8, 8, 32, 32]: más margen de robustez |
| Sin watchdog de medición | Watchdog 20/100 ms (sim 50/500 ms) |
| Anti-windup sólo en s1 | Back-calculation en s1 + integración condicional en s2 |
| Gravedad completa al arrancar | Integradores inicializados en gravedad y feedforward en rampa |
| dt del reloj de pared | dt del timestamp de la medición (sigue a Gazebo) |
| Lazo y replaneo en el mismo hilo | Lazo, watchdog y servicios en grupos de callbacks separados |
| Sin límites articulares | Paredes virtuales y recorte de objetivos con los límites del URDF |
| — | Sanidad del encoder (NaN, saltos, vueltas) |
| Mismo M(q) para controlar y verificar | Cota baja (β·M) para controlar y cota alta para verificar trayectorias |
| — | Lifecycle node, servicios, acciones, paro latched, heartbeat |
| — | Supervisor que baja wn si hay sobreimpulso; autotuning |
| — | Conformador ZV/ZVD/EI y estimación del modo de la base |
| — | Interfaz web (sin instalar nada) |
| J2/J3 límite 7.35 A | 6.85 A: con K_tau = 3.94 N·m/A, 7.35 A daba 28.9 N·m > 27 N·m del reductor |

Hallazgo importante (sección 13.3): el rango de k = M_modelo/M_real en el que el lazo es estable no es sólo k < 2. Con la medición retrasada 1–2 muestras es aproximadamente **0.15 < k < 3**, y **bien amortiguado sólo para 0.7 ≲ k ≲ 1.3**. Un modelo que subestima la inercia también oscila, y bajar wn no lo corrige.

### 2.1 Versión 3: interfaz en pestañas, límites y seguridad

| Antes | Ahora |
|---|---|
| Una sola página con todas las tarjetas | 5 pestañas: Inicio, Gráficas, Ganancias, Límites, Configuración (sec. 9) |
| "Copiar actual" | **Set 0**: la postura actual pasa a ser el cero (servicio `~/comando`, `fijar_cero`) |
| "Detener" cancelaba sólo la acción de la página | **Detener** frena suave cualquier movimiento (también la prueba) y se queda donde para |
| 100 % = 0.5 · `v_max_fisica` de cada articulación (dependía de la articulación y de la distancia) | 100 % = `trayectoria.velocidad_movimiento` [rad/s] para la que más se mueve; tope = la menor velocidad máxima (sec. 8.5) |
| Límite de corriente simétrico | `limite_mando` (máx) y `limite_mando_inf` (mín) por articulación |
| Límites de posición = URDF, siempre | `posicion_min/max` y `velocidad_min/max`, `aceleracion_max` por articulación, con interruptores por articulación y uno general (`limites.habilitados`) |
| Protecciones fijas | Interruptores: generación de trayectoria (apagada = escalón), alargar por corriente, error máximo, supervisor, watchdog, filtro de saltos, pendiente del mando |
| ζ<sub>obs</sub> (zeta del observador) | Eliminado: el observador usa el mismo ζ |
| ζ, ε y \|λ\|·dt con rangos obligatorios | Sólo se rechaza lo imposible; lo demás son **recomendaciones** con el rango de κ estable/bien amortiguado (sec. 13.1) |
| El autotuning también subía ω<sub>n</sub> | Sólo calibra el modelo (α, armadura, fricción, α<sub>g</sub>) y β; las ganancias las eliges tú (`autotune.ajustar_ancho_banda: true` para la etapa vieja) |
| — | **Probar**: secuencia de seguimiento repetible (semilla) e **ISE** por articulación |

## 3. Conceptos mínimos de ROS 2

- **Nodo**: un programa. Aquí: `adrc_simple` (control), `actuador_sim` (sólo simulación), `control_gui` (interfaz web).
- **Tópico**: canal con nombre por el que un nodo publica y otro escucha.
- **Servicio**: pregunta-respuesta (habilitar, paro, guardar…).
- **Acción**: tarea larga con progreso (mover a, autotuning).
- **Parámetro**: valor de configuración; algunos se cambian en vivo (`ros2 param set`).
- **Lifecycle node**: nodo con estados (sin configurar → inactivo → activo). El control se configura y activa solo al arrancar.
- **`source`**: cada terminal debe cargar ROS y el workspace:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

## 4. Cómo fluye la información

```text
SIMULACIÓN (Gazebo)

 Tú / interfaz web / otro sistema
     │ objetivo [°] (tópico, acción MoverA o página web)
     ▼
 ┌──────────────────────────────┐   EstadoControl, paro latched
 │ adrc_simple (control)        │──────────────────────────► control_gui ──► navegador
 │ trayectoria → GPI → β·M(q) → │
 │ límites → mando              │
 └──────────────────────────────┘
     │ corriente [A] (J1–J4), posición (J5)
     ▼
 actuador_sim  (corriente → torque, servo simulado)
     │ torque [N·m]
     ▼
 ros_gz_bridge ◄──► Gazebo ──► posición [rad] ──► adrc_simple

ROBOT REAL (Jetson): igual, pero los drivers publican la posición y
reciben el mando directamente; actuador_sim no se lanza.
```

El nodo de control es el mismo en ambos casos; sólo cambia la plataforma (`sim:=true/false`).

## 5. Archivos del sistema y dónde están

```text
~/ros2_ws/src/
├── mi_rover_description/
│   ├── urdf/brazo.urdf                 Brazo completo (lo usa el modelo del control)
│   ├── urdf/brazo_gz.urdf.xacro        NUEVO: brazo para Gazebo con montadas y escala_masa
│   ├── urdf/rover_completo.urdf.xacro  Rover + brazo + plugins (acepta montadas)
│   ├── scripts/generar_brazo_gz.py     NUEVO: regenera brazo_gz.urdf.xacro
│   └── launch/gazebo.launch.py         Gazebo + puente ros_gz_bridge (montadas, escala_masa)
│
├── control_adrc_interfaces/            NUEVO (ament_cmake)
│   ├── msg/EstadoControl.msg
│   ├── srv/CargarPerfil.srv, GuardarConfiguracion.srv
│   └── action/MoverA.action, Autotune.action
│
├── control_adrc_rover/
│   ├── config/brazos/principal.yaml    PERFIL del brazo (física, motores, ganancias)
│   ├── config/plataformas/sim.yaml     Lo que cambia en simulación
│   ├── config/plataformas/real.yaml    Lo que cambia en la Jetson (# <-- AJUSTAR)
│   ├── config/ajustes/                 <brazo>_<plataforma>.yaml: ganancias y cambios guardados
│   ├── launch/brazo.launch.py          un comando para todo (detecta sim/real)
│   ├── launch/sim.launch.py, real.launch.py  explícitos
│   ├── launch/brazo_sim.launch.py      Compatibilidad (mismo comando de antes)
│   ├── control_adrc_rover/
│   │   ├── control_node.py             Nodo de control (lifecycle "adrc_simple")
│   │   ├── actuador_sim_node.py        Motores simulados (generalizado a n)
│   │   ├── estimar_modo_node.py        Herramienta para el modo de la base
│   │   ├── rutas.py                    Rutas de config
│   │   └── nucleo/                     Lógica sin ROS (se prueba con pytest)
│   │       ├── config.py               Carga y validación por capas
│   │       ├── modelo.py               M(q), g(q) con articulaciones ausentes/bloqueadas
│   │       ├── gpi.py                  Compensador GPI, polos, anti-windup, phi_hat
│   │       ├── trayectoria.py          Polinomio de 9.º grado
│   │       ├── seguridad.py            Encoder, watchdog, paredes, pendiente
│   │       ├── shaper.py               Conformador y estimación del modo
│   │       ├── supervisor.py           Sobreimpulso, reducción de wn, kappa en línea
│   │       ├── identificacion.py       Mínimos cuadrados (autotuning)
│   │       ├── autotune.py             Rutina de autotuning
│   │       ├── controlador.py          Une todo
│   │       └── planta.py               Brazo simulado en Python (pruebas)
│   └── test/                           pytest (sin ROS), Monte Carlo
│
└── control_adrc_gui/                   NUEVO: interfaz web
    └── control_adrc_gui/
        ├── gui_node.py                 Nodo puente (sólo interfaces públicas)
        ├── servidor.py                 Servidor HTTP (biblioteca estándar)
        └── web/index.html, app.js, app.css
```

**Regla de oro:** para usar y ajustar el sistema sólo se editan los YAML de `config/`. Los `.py` no se tocan.

Archivos que se ELIMINAN: `config/brazo_adrc.yaml`, `config/brazo_real.yaml`, `control_adrc_rover/adrc_simple_node.py`, `control_adrc_rover/trayectoria.py` y `control_adrc_rover/modelo_dinamico.py` (su contenido vive ahora en `nucleo/`).

## 6. Instalación y compilación

No hay que instalar nada nuevo: todo usa ROS 2 Humble, numpy, PyYAML, Pinocchio (ya requerido) y la biblioteca estándar de Python. El paquete de interfaces sólo necesita `rosidl_default_generators`, que viene con ROS 2 (también en `ros-humble-ros-base` de la Jetson).

Como cambiaron archivos y paquetes, la primera vez compila desde cero:

```bash
cd ~/ros2_ws
rm -rf build/control_adrc_rover install/control_adrc_rover
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`control_adrc_interfaces` se compila primero automáticamente. Con `--symlink-install` los YAML se editan y basta relanzar; los ajustes que guardes desde la interfaz quedan en `src/control_adrc_rover/config/`.

## 7. Uso en simulación, paso a paso

Dos terminales (con los `source` hechos):

**Terminal 1 — Gazebo (ya incluye el puente):**

```bash
ros2 launch mi_rover_description gazebo.launch.py
```

Si ya corres tu propio `parameter_bridge`, usa `puente:=false` para no duplicarlo.

**Terminal 2 — Control + motores simulados + interfaz web:**

```bash
ros2 launch control_adrc_rover brazo.launch.py
```

Se abre el navegador de Windows en `http://localhost:8080`. Mensajes esperados:

```text
Modelo dinámico: .../brazo.urdf | coordenadas libres ['Joint_1', ..., 'Joint_4']
Configurado: brazo "principal" | Joint_1=activa/corriente_con_modelo, ...
Cero fijado en la postura actual: [...] rad (URDF)
Control habilitado
Interfaz web lista: http://localhost:8080 ...
```

Variantes:

```bash
ros2 launch control_adrc_rover sim.launch.py                     # igual, forzando simulación
ros2 launch control_adrc_rover brazo.launch.py gui:=false          # sólo el control
ros2 launch control_adrc_rover brazo_sim.launch.py                 # comando de antes (sin interfaz)
```

**Sólo J1 en simulación** (como la prueba real): Gazebo y el control deben coincidir.

```bash
ros2 launch mi_rover_description gazebo.launch.py montadas:=1
ros2 launch control_adrc_rover brazo.launch.py montadas:=1
```

**Prueba de robustez**: Gazebo con masas distintas a las del modelo del control:

```bash
ros2 launch mi_rover_description gazebo.launch.py escala_masa:=1.4
```

**El cero**: al arrancar, la postura actual es (0, 0, …). Los ángulos que mandas son relativos a ella (`lazo.referencia_objetivos: relativa_arranque`). Para usar ángulos absolutos del URDF pon `"urdf"`.

## 8. Cómo mandar posiciones al brazo

### 8.1 Comando principal (grados)

```bash
ros2 topic pub --once /brazo/objetivo_deg std_msgs/msg/Float64MultiArray "{data: [90.0, 30.0, -45.0, 0.0, 0.0]}"
```

- Puedes mandar un valor por cada articulación del **perfil** (5 aquí; las no activas se ignoran) o uno por cada articulación **activa** (con `montadas:=1`, basta `{data: [45.0]}`).
- Un valor extra al final es el % de velocidad: `{data: [0.0, 135.0, -135.0, 0.0, 0.0, 20.0]}`.
- `.nan` deja esa articulación en su objetivo actual.
- Siempre con punto decimal y con `--once`.

### 8.2 Por nombres

```bash
ros2 topic pub --once /brazo/objetivo_nombres_deg sensor_msgs/msg/JointState "{name: ['Joint_2'], position: [45.0], velocity: [30.0]}"
```

`position` va en grados; `velocity[0]` (opcional) es el %.

### 8.3 Acción MoverA (con progreso y resultado)

```bash
ros2 action send_goal --feedback /adrc_simple/mover_a control_adrc_interfaces/action/MoverA "{nombres: ['Joint_1'], posiciones_deg: [30.0], velocidad_pct: 40.0}"
```

Devuelve el error final y el sobreimpulso medido. Cancelarla deja el brazo donde va.

### 8.4 Radianes (compatibilidad)

```bash
ros2 topic pub --once /target_joint_states sensor_msgs/msg/JointState "{name: ['Joint_2'], position: [0.5]}"
```

### 8.5 Velocidad o tiempo

Hay dos modos de generar la trayectoria (en la interfaz, pestañas "Por velocidad" y "Por tiempo" de la tarjeta Mover; ambos sirven para "Mover sólo ésta" y "Mover todas"):

- **Por velocidad (%)**: la duración sale de la distancia y del %; un movimiento corto tarda poco y uno largo, más.
- **Por tiempo (s)**: todas las articulaciones tardan lo que pidas (5 s, 1 s, 0.5 s...), sin importar la distancia. Si es muy poco para la velocidad máxima de alguna articulación (según el sentido), su aceleración máxima o la corriente, se alarga y el mensaje lo dice ("pediste 0.50 s, pero ... pide al menos 1.84 s"). Rango: `duracion_minima` (0.5 s) a `duracion_max` (60 s).

El modo **predeterminado** (`trayectoria.modo`, `velocidad_pct_defecto`, `duracion_defecto`) es el que usan los tópicos y la acción cuando no dicen nada; en los tópicos el valor extra (`[ángulos..., x]` o `velocity[0]`) es % en modo velocidad y segundos en modo tiempo. La acción MoverA tiene `velocidad_pct` y `duracion_s` (si das `duracion_s > 0` gana). Se cambia en la interfaz (pestaña Límites › "Velocidad de movimiento y movimiento predeterminado") o con `ros2 param set /adrc_simple trayectoria.modo tiempo` y `trayectoria.duracion_defecto 2.0`; "Guardar" lo guarda.

```yaml
trayectoria:
  modo: "velocidad"          # velocidad | tiempo
  velocidad_pct_defecto: 50.0
  duracion_defecto: 2.0      # [s]
  duracion_max: 60.0         # [s]
  velocidad_movimiento: 0.0  # [rad/s] del 100 %; 0 = automática
```

Modo velocidad:

- Rango 1 % a 100 %. **100 % = `velocidad_movimiento`** [rad/s] para la articulación que más se mueve; las demás se ajustan para llegar a la vez. 50 % es siempre la mitad: con `velocidad_movimiento` = 1.0 rad/s y 50 %, la que más se mueve llega a 0.5 rad/s de pico (no depende de cuál articulación sea).
- `velocidad_movimiento` no puede pasar la menor de las velocidades máximas (`velocidad_max`/`velocidad_min`) de las articulaciones activas con el límite encendido; con 0 se usa justo esa. Con los límites de velocidad apagados puede valer lo que quieras.
- La aceleración se limita con `aceleracion_max` · (%/100)² (el movimiento se escala en el tiempo); en movimientos cortos manda la aceleración y el pico de velocidad queda por debajo.
- En el robot real `plataformas/real.yaml` usa `velocidad_movimiento: 0.6` (50 % ≈ lo que antes daba 50 % en J1).
- Si la trayectoria pediría más corriente de la permitida (con la cota ALTA del modelo), se alarga: "alargada para no exceder la corriente".
- Si sostener alguna postura del camino ya excede el límite, el objetivo se rechaza.
- Cambiar la velocidad por defecto en vivo: `ros2 param set /adrc_simple velocidad_pct_defecto 30.0`.

### 8.6 Límites articulares

Los objetivos fuera de los límites de posición (menos `margen_limite`) se recortan (o se rechazan con `objetivo_fuera_de_rango: rechazar`). Cerca de los límites actúa una pared virtual suave. Los límites son `posicion_min/max` [rad, URDF] de cada articulación (por defecto los del URDF; `.inf` = sin límite) y se apagan con `limitar_posicion: false` o con el interruptor general `limites.habilitados: false`. No se deja encender un rango que deje fuera la postura actual (la pared daría un tirón).

## 9. La interfaz web

### 9.1 Cómo abrirla

- **Simulación (WSL):** `ros2 launch control_adrc_rover brazo.launch.py` abre sola `http://localhost:8080`.
- **Robot:** en la Jetson `ros2 launch control_adrc_rover real.launch.py` (o `brazo.launch.py`, que detecta la Jetson sola). En la terminal aparece la dirección, p. ej. `http://192.168.1.20:8080`; ábrela en la computadora conectada a la red del rover. No hace falta ROS en esa computadora, sólo un navegador.
- Funciona sin internet (no carga nada de fuera). Puerto: `puerto:=8090`.

### 9.2 Qué tiene

Siempre visible arriba: **PARO** (también con la tecla Espacio; queda trabado hasta "Liberar paro" y después hay que "Habilitar"), Habilitar/Deshabilitar y el estado (habilitado/paro/falla, watchdog, saturación, límites ON/OFF, modo calibración). Debajo, 5 pestañas (la página recuerda la última; también se abren con `#inicio`, `#graficas`, ... en la dirección):

- **Inicio**: gráficas en vivo de la articulación elegida (posición real y deseada con sus límites de posición — o ±180° si no tiene —, error, y corriente con sus límites mín/máx); **Mover** (por velocidad o por tiempo, "Mover sólo ésta", "Mover todas", "Ir a cero", **Set 0** y **Detener** arriba a la derecha); **Ganancias** en la forma predeterminada (polos o ζ, ω<sub>n</sub>, ε) con "Aplicar" por articulación y "Guardar ganancias"; **Resumen** numérico (posición, error, corriente de todas; en rojo si satura).
- **Gráficas**: una fila por articulación y columnas trayectoria real vs. deseada, corriente, error y (con **ISE** marcado) ∫e² dt. "Límites" muestra los rangos completos con sus límites; sin marcar, cada gráfica se ajusta a los datos (zoom). **Probar** corre una secuencia de seguimiento: cada articulación va a un valor aleatorio propio dentro de ±amplitud y de sus límites, todas llegan a la vez, esperan (5 s por defecto) y siguen; al final regresan a cero. Con la misma semilla la secuencia es idéntica, así se compara el ISE entre ganancias. El ISE se pone en cero al empezar y el resultado queda en el mensaje de la prueba y en los eventos. Detener también para la prueba.
- **Ganancias**: la forma predeterminada (la que se ve en Inicio); arriba la tabla por ζ, ω<sub>n</sub>, ε y abajo por polos, cada una con su "Aplicar", su equivalente y su análisis; **Recomendaciones** de la articulación que estés editando (rango de κ estable y bien amortiguado con 1 y 2 muestras de retardo, κ estimado, avisos); Guardar / Volver a las guardadas / Valores de fábrica; **Modelo y calibración** (β, α, armadura, α<sub>g</sub>, fricción, κ, sobreimpulso, saturaciones); **Autotuning del modelo**.
- **Límites** (secciones plegables): interruptor general de límites de velocidad y posición; corriente mín/máx (siempre activa, con el tope del motor); velocidad mín/máx y aceleración por articulación con interruptor; posición mín/máx en grados del cero actual con interruptor y botón "URDF"; **velocidad de movimiento** [rad/s] y movimiento predeterminado; **Seguridad**: generación de trayectoria, ajuste por corriente, error máximo (valor y acción), supervisor, watchdog, filtro de saltos, pendiente del mando, acción del PARO y modo calibración, cada uno con lo que hace encendido y apagado.
- **Configuración**: perfil y articulaciones (activa/bloqueada/ausente, "Guardar como arranque"), conformador, configuración de la plataforma (tópicos, signos, encoders, nombres) y eventos.

### 9.3 Modo calibración y heartbeat

Al marcar "Modo calibración" el control exige que la página siga abierta: el navegador manda un latido cada 0.2 s y el nodo de la interfaz publica `/brazo/interfaz/heartbeat`. Si se cierra la pestaña o se cae la red por más de `heartbeat_timeout` (0.5 s real, 1.0 s sim), el control pasa a **paro**. Fuera del modo calibración la interfaz no es necesaria para nada.

### 9.4 Por qué web y no rqt/PyQt

La PC no necesita ROS ni que el DDS cruce la red (WSL detrás de NAT y routers Wi-Fi suelen bloquear el multicast). La web usa una sola conexión TCP, funciona con Wi-Fi del rover, cable directo o hotspot, y sirve aunque la Jetson no tenga pantalla.

## 10. Qué entra y qué sale

Prefijo `~` = `/adrc_simple/`.

**Entradas (tópicos)**

| Tópico | Tipo | Unidades |
|---|---|---|
| `interfaz.topico_estado` (sim: `/world/empty/model/mi_rover/joint_state`), con `tipo_estado: joint_state` | sensor_msgs/JointState | rad |
| `interfaz.patron_topico_estado` (real: `/arm_feedback/joint1_deg` … `joint4_deg`), con `tipo_estado: float64_por_articulacion` | std_msgs/Float64, uno por articulación | `unidad_estado` (real: °) |
| `/brazo/objetivo_deg` | std_msgs/Float64MultiArray | ° (+ %) |
| `/brazo/objetivo_nombres_deg` | sensor_msgs/JointState | ° (velocity[0] = %) |
| `/target_joint_states` | sensor_msgs/JointState | rad |
| `/brazo/paro_emergencia` | std_msgs/Bool | true = paro |
| `/brazo/interfaz/heartbeat` | std_msgs/Empty | (modo calibración) |
| `interfaz.topico_imu` (opcional) | sensor_msgs/Imu | m/s² |

**Salidas**

| Tópico | Tipo | Contenido |
|---|---|---|
| `/brazo/<J>/cmd_actuador` (patrón) | std_msgs/Float64 | J1–J4 corriente [A]; J5 posición [rad o °] |
| `/brazo/cmd_actuador` (formatos únicos) | Float64MultiArray o JointState | igual; en JointState la corriente va en `effort` y la posición del servo en `position` |
| `~/estado` | control_adrc_interfaces/EstadoControl | todo el estado (50 Hz) |
| `/brazo/paro_emergencia/estado` | std_msgs/Bool (latched) | paro activo |
| `~/error_deg/<J>`, `~/state`, `~/reference` | Float64, JointState | diagnóstico heredado |

**Servicios**: `~/habilitar` (std_srvs/SetBool), `~/paro_emergencia` y `~/liberar_paro` (std_srvs/Trigger), `~/modo_calibracion` (SetBool), `~/cargar_perfil` (CargarPerfil), `~/guardar_configuracion` (GuardarConfiguracion), `~/estimar_modo` (Trigger), `~/configuracion` (Configuracion: leer, restaurar, guardar plataforma) y `~/comando` (Comando: `detener`, `fijar_cero`, `reiniciar_ise`, `probar`, `analizar`).

**Acciones**: `~/mover_a` (MoverA), `~/autotune` (Autotune).

**Parámetros dinámicos** (se validan antes de aplicarse):

| Parámetro | Rango | Significado |
|---|---|---|
| `<J>.sintonia` | polos, zeta | cómo se eligen las ganancias (sec. 13.1) |
| `<J>.polos` | 4 valores > 0 (y lazo estable con modelo perfecto) | polos del GPI [rad/s]; al cambiarlo pasa a modo polos |
| `<J>.wn`, `<J>.zeta`, `<J>.eps` | > 0 (lo demás son recomendaciones) | al cambiar cualquiera pasa a modo zeta; los que no cambies se toman del equivalente actual |
| `sintonia.predeterminada` | polos, zeta | forma que se ve y edita en Inicio |
| `<J>.beta` | 0.05–1.5 (avisa si < 0.6) | margen de inercia |
| `<J>.alfa` | 0.05–20 | escala de inercia de eslabones |
| `<J>.armadura` | 0–20 | inercia de rotores [kg·m²] |
| `<J>.alfa_gravedad` | 0–3 | escala de gravedad |
| `<J>.friccion_coulomb` | 0–5 | compensación [A] |
| `<J>.limite_mando`, `<J>.limite_mando_inf` | máx > 0, mín < 0; \|valor\| ≤ corriente continua y ≤ par continuo/K_tau | límites de corriente [A] |
| `<J>.velocidad_max`, `<J>.velocidad_min`, `<J>.aceleracion_max`, `<J>.limitar_velocidad` | máx > 0, mín < 0, acel > 0, bool | límites de velocidad [rad/s] y aceleración [rad/s²] |
| `<J>.posicion_min`, `<J>.posicion_max`, `<J>.limitar_posicion` | rad URDF (±inf o NaN = sin límite), bool | límites de posición; no se acepta si la postura actual queda fuera |
| `limites.habilitados` | bool | apaga/enciende todos los de velocidad y posición |
| `velocidad_pct_defecto` | 1–100 | % por defecto |
| `trayectoria.velocidad_movimiento` | ≥ 0 rad/s | velocidad del 100 % (0 = automática) |
| `trayectoria.generar` | bool | false = escalón (sin trayectoria) |
| `seguridad.watchdog`, `seguridad.alargar_por_corriente`, `seguridad.limitar_error`, `seguridad.limitar_pendiente`, `seguridad.filtrar_saltos` | bool | interruptores de las protecciones |
| `seguridad.error_max_deg`, `seguridad.accion_error`, `seguridad.paro_accion` | > 0; sostener \| sin_corriente; sin_corriente \| congelar | error máximo y acciones |
| `shaper.tipo`, `shaper.frecuencia_hz`, `shaper.amortiguamiento`, `shaper.tolerancia_ei` | — | conformador (con el brazo quieto) |
| `supervisor.habilitado` | bool | supervisor |

Ejemplos:

```bash
ros2 param set /adrc_simple Joint_2.polos "[6.0, 6.0, 24.0, 24.0]"
ros2 param set /adrc_simple Joint_2.zeta 1.2       # pasa a modo zeta
ros2 param set /adrc_simple Joint_2.sintonia polos # vuelve a polos (si son reales)
ros2 service call /adrc_simple/paro_emergencia std_srvs/srv/Trigger
ros2 service call /adrc_simple/liberar_paro std_srvs/srv/Trigger
ros2 service call /adrc_simple/habilitar std_srvs/srv/SetBool "{data: true}"
ros2 service call /adrc_simple/cargar_perfil control_adrc_interfaces/srv/CargarPerfil "{brazo: '', montadas: 2, estados: ''}"
ros2 service call /adrc_simple/guardar_configuracion control_adrc_interfaces/srv/GuardarConfiguracion "{archivo: '', incluir_estados: false}"
ros2 topic echo /adrc_simple/estado
```

## 11. Qué hace cada programa

**`control_node.py` (nodo `adrc_simple`)** — En cada medición nueva (200 Hz):

1. Revisa la medición (NaN, saltos, vueltas) y la convierte a convención URDF según el encoder.
2. Evalúa la trayectoria y, si está activo, el conformador.
3. GPI: aceleración virtual v con los 4 polos; paredes virtuales cerca de los límites.
4. Inversa de B: τ = β·M_cal(q)·v + r(t)·g_cal(q) con el modelo reducido (sólo articulaciones activas con modelo; ausentes sin masa; bloqueadas fijas).
5. Corriente = τ/K_tau + compensación de fricción; saturación; límite de pendiente; anti-windup.
6. Publica el mando y, cada 4 ciclos, el estado.

Un temporizador a 100 Hz vigila la medición (watchdog) y el heartbeat. Los objetivos se planean en otro hilo y se aplican de golpe.

**`actuador_sim_node.py`** — Sólo simulación. Lee el mismo perfil y plataforma. Corriente → torque con zona muerta i0; servo J5 simulado con un PD; articulaciones bloqueadas/ausentes que existan en Gazebo se sostienen rígidas. Si no llega mando 0.1 s, torque cero.

**`gui_node.py` (nodo `control_gui`)** — Sirve la página y la conecta con el control usando sólo sus interfaces públicas.

**`estimar_modo`** — Herramienta de línea de comandos (sección 16).

**`brazo.launch.py`** — Argumentos: `brazo`, `sim`, `plataforma`, `montadas`, `estados`, `archivo_ajustes`, `gui`, `abrir_navegador`, `puerto`. Si no se da `sim` ni `plataforma`, decide así: variable `BRAZO_PLATAFORMA` (sim o real) → si es una Jetson, real → si no, sim. La terminal imprime cuál eligió y por qué.

**`sim.launch.py`, `real.launch.py`** — Lo mismo con la plataforma fija; aceptan los demás argumentos (`montadas`, `estados`, `gui`, ...).

## 12. Configuración: perfil, plataforma y ajustes

### 12.1 Capas

La configuración se arma en capas; cada una sobrescribe a la anterior:

1. `config/brazos/<brazo>.yaml` — el brazo (URDF, motores, articulaciones, ganancias).
2. `config/plataformas/<sim|real>.yaml` — tópicos, encoders, signos, límites de la plataforma.
3. `config/ajustes/<brazo>_<plataforma>.yaml` (p. ej. `principal_sim.yaml`, `principal_real.yaml`) — lo guardado desde la interfaz o por el autotuning (si existe). **Cada plataforma tiene el suyo**: lo afinado en Gazebo no se aplica al robot real. Si sólo existe el archivo viejo `config/autotune_<brazo>.yaml`, la simulación lo carga y al guardar escribe el nuevo; el real nunca lo usa.
4. Parámetros `montadas` y `estados` del launch.

En cada capa, `por_defecto` aplica a todas las articulaciones y `articulaciones.<nombre>` a una sola. El orden de `articulaciones` es el orden de los objetivos.

Reglas: números con punto decimal; espacios, no tabuladores; tras editar, relanzar.

### 12.1.1 Guardar y restaurar desde la interfaz

- **Guardar ajustes** (tarjeta de ganancias): escribe sintonía, β, calibración, límites, modo de trayectoria predeterminado (y su % y duración), conformador y supervisor en el archivo de ajustes de la plataforma. El control arrancará con esos valores. Se fusiona con lo que ya tenga el archivo (no borra los cambios de plataforma).
- **Volver a las guardadas**: descarta lo que cambiaste sin guardar y vuelve a lo último guardado, sin reiniciar el control ni mover el cero.
- **Valores de fábrica**: carga las ganancias del perfil + plataforma (sin el archivo de ajustes). No borra lo guardado; si no te convencen, "Volver a las guardadas".
- **Configuración de la plataforma** (tarjeta propia, desplegable): tópicos, QoS, tipo de mando, `signo`, encoder, `offset_absoluto`, `postura_encendido_urdf`, nombres y unidad. Se guardan en el mismo archivo de ajustes (no se toca `config/plataformas/*.yaml`) y se aplican al reiniciar el control: "Guardar (al próximo arranque)" o "Guardar y reiniciar el control" (exige el control deshabilitado). Antes de escribir se valida que la configuración resultante cargue.

Para volver por completo a lo de fábrica de una plataforma, borra su archivo en `config/ajustes/`.

### 12.2 Motores

```yaml
motores:
  maxon_ec60_gsw62:
    k_t_caja: 3.9375          # N·m/A a la salida de la caja
    relacion_caja: 100.0
    relacion_sinfin: 1.0
    eficiencia_sinfin: 1.0
    inercia_rotor: 8.404e-5   # kg·m²
    corriente_vacio: 0.497
    corriente_continua: 9.34
    par_continuo_salida: 27.0
```

K_tau = k_t_caja · relacion_sinfin · eficiencia_sinfin; armadura = inercia_rotor · (relacion_caja · relacion_sinfin)². El control rechaza un `limite_mando` mayor que `corriente_continua` o que `par_continuo_salida / K_tau`.

### 12.3 Por articulación

| Clave | Valores | Significado |
|---|---|---|
| `estado` | activa, bloqueada, ausente | ver sección 1 |
| `mando` | corriente_con_modelo, torque_sin_modelo, posicion_directa | tipo de mando |
| `motor` | nombre en `motores` | obligatorio con corriente_con_modelo |
| `limite_mando`, `limite_mando_inf` | A (o N·m); mín por defecto = −máx | protege motor y reductor |
| `sintonia` | polos, zeta | cómo se eligen las ganancias (por defecto polos) |
| `polos` | [λ1, λ2, λ3, λ4] | modo polos (formato viejo: `wn` y `relacion_observador`) |
| `wn`, `zeta`, `eps` | rad/s, —, — | modo zeta (el observador usa el mismo ζ; `zeta_observador` ya no existe) |
| `beta` | ≤ 1 | margen de inercia |
| `alfa`, `armadura`, `alfa_gravedad`, `friccion_coulomb` | — | calibración (autotuning) |
| `encoder` | incremental, absoluto | convención de la medición |
| `postura_encendido_urdf` | rad | postura física al encender (incremental) |
| `offset_absoluto` | rad | cero del encoder absoluto respecto al URDF |
| `signo` | 1.0 / -1.0 | invierte medición y mando |
| `nombre_en_estado`, `nombre_en_mando` | texto | nombres en los mensajes del driver |
| `medida` | bool | si el driver reporta su posición |
| `unidad_posicion` | rad, deg | sólo posicion_directa |
| `posicion_bloqueo` | rad | postura si está bloqueada |
| `v_max_fisica`, `a_max_100pct`, `jerk_max_100pct` | rad/s, rad/s², rad/s³ | físicos (jerk 0 = sin límite); `a_max_100pct` también se usa para frenar con Detener |
| `velocidad_max`, `velocidad_min`, `aceleracion_max`, `limitar_velocidad` | rad/s, rad/s, rad/s², bool | límites (por defecto ±`v_max_fisica` y `a_max_100pct`) |
| `posicion_min`, `posicion_max`, `limitar_posicion` | rad URDF, bool | límites de posición (por defecto los del URDF; `.inf` = sin límite) |
| `margen_limite`, `rigidez_pared`, `amortiguamiento_pared` | — | paredes virtuales |
| `salto_max` | rad | salto creíble por muestra |
| `pendiente_max` | A/s | límite de pendiente del mando (0 = sin límite) |
| `topico_mando` | texto | tópico propio (si no sigue el patrón) |

Reglas de estado: lo que cuelga de una articulación ausente debe estar ausente (se valida con el árbol del URDF y el mensaje lo explica).

### 12.4 Encoders: incremental o absoluto

- **Incremental** (por defecto en el robot): lee 0 al encender, así que q_urdf = signo · q_medida + `postura_encendido_urdf`. Importante: esa postura debe ser la real al encender; con ella el modelo sabe hacia dónde jala la gravedad.
- **Absoluto**: q_urdf = signo · q_medida + `offset_absoluto`.

Para cambiar una articulación basta una línea en `plataformas/real.yaml`:

```yaml
articulaciones:
  Joint_1:
    encoder: "absoluto"
    offset_absoluto: 0.0
```

### 12.5 Secciones globales

- `lazo`: `frecuencia_control`, `referencia_objetivos`, `feedforward_gravedad`, `feedforward_aceleracion`, `rampa_gravedad` (s), `antiwindup_ganancia`, `factor_inercia_sup`, `factor_gravedad_sup`, `margen_corriente_trayectoria`, `incluir_armadura` (false en sim), `modelo_friccion` (zona_muerta | velocidad), `habilitar_al_arrancar`.
- `trayectoria`: `velocidad_movimiento` (rad/s, 0 = automática), `velocidad_pct_defecto` (1–100), `velocidad_pct_min`, `modo`, `duracion_defecto`, `duracion_minima`, `duracion_max`, `objetivo_fuera_de_rango`, `generar` (false = escalón). (`factor_100pct` ya no se usa.)
- `seguridad`: `watchdog_congelar`, `watchdog_quitar`, `paro_accion` (sin_corriente | congelar), `heartbeat_timeout`, `muestras_invalidas_max`, `error_max_deg`, `accion_error` (sostener | sin_corriente) e interruptores `watchdog`, `alargar_por_corriente`, `limitar_error`, `limitar_pendiente`, `filtrar_saltos`.
- `limites`: `habilitados` (false = sin límites de velocidad ni posición). `ganancias`: `predeterminada` (polos | zeta).
- `shaper`, `supervisor`, `autotune`, `diagnostico`: ver secciones 15 y 16.
- `interfaz` (plataforma): `topico_estado`, `qos_estado_best_effort`, `tipo_mando` (float64_por_articulacion | float64_multiarray | joint_state), `patron_topico_mando` (`{articulacion}` se sustituye), `topico_mando_unico`, `patron_topico_fuerza`, tópicos de objetivos, `topico_heartbeat`, `topico_imu`, `usar_stamp_medicion`.
- `actuador_sim` (plataforma sim): motores "reales" de la planta, servo y sostén.

### 12.6 Agregar otro brazo

1. Copia `config/brazos/principal.yaml` como `config/brazos/<nombre>.yaml`.
2. Cambia `nombre`, `urdf` (ruta o `package://...`) y `articulaciones` (con los nombres del URDF y en orden base → efector).
3. Si la plataforma tiene otros tópicos, crea `config/plataformas/<otra>.yaml`.
4. `ros2 launch control_adrc_rover brazo.launch.py brazo:=<nombre> plataforma:=<otra>`.

Aparece también en la lista de la interfaz.

## 13. El control por dentro: polos, kappa, beta y protecciones

### 13.1 Ley GPI y polinomio característico

Cada articulación se trata como q'' = κ v + φ, con e = q − q*:

```text
s2' = e − k3 s2,   s1' = s2,
v   = q*'' − (k2 s2' + k1 s2 + k0 s1).
```

Con κ = 1 el error cumple p(s) = s⁴ + k3 s³ + k2 s² + k1 s + k0 = (s+λ1)(s+λ2)(s+λ3)(s+λ4). Los cuatro λi se configuran (reales, positivos):

k3 = Σλi, k2 = Σ_{i<j} λiλj, k1 = Σ_{i<j<k} λiλjλk, k0 = Πλi.

Por defecto [8, 8, 32, 32] (wn = 8, observador 4 veces más rápido).

**Dos formas de dar las ganancias** (clave `sintonia` por articulación; en la interfaz, una tabla para cada una en la pestaña Ganancias):

- `polos`: los cuatro λi reales directamente.
- `zeta`: se eligen ζ, ω<sub>n</sub> y ε, y el polinomio es

```text
p(s) = (s² + 2 ζ ωn s + ωn²) · (s² + 2 ζ ωp s + ωp²),    ωp = ωn / ε
```

  El primer par (lento) fija cómo se cierra el error de seguimiento; el segundo (rápido) es la parte "observador" que estima la perturbación φ. ε dice cuántas veces más rápido es el observador (ε = 0.25 → 4 veces). Los dos pares usan el mismo ζ (ya no hay ζ<sub>obs</sub>).

Equivalencias útiles:

| ζ, ε | Polos (−λ) | Comentario |
|---|---|---|
| ζ = 1, ε = 0.25 | ωn, ωn, 4ωn, 4ωn | idéntico al defecto [8, 8, 32, 32] con ωn = 8 |
| ζ > 1 | ωn(ζ ± √(ζ²−1)), … | reales y distintos; el más lento baja (con ζ = 1.5, 0.38 ωn): más amortiguado pero converge más lento |
| ζ < 1 | −ζωn ± j ωn√(1−ζ²), … | complejos: el error puede sobrepasar; la interfaz avisa si ζ < 0.7 |

Al revés, de 4 polos reales λ1 ≤ λ2 ≤ λ3 ≤ λ4 se toma ωn = √(λ1λ2), ζ = (λ1+λ2)/(2ωn), ε = ωn/√(λ3λ4). Es exacto si el par rápido tiene el mismo ζ que el lento (p. ej. [8, 8, 32, 32]); si no, es una aproximación y la interfaz lo dice. De zeta a polos sólo se puede pasar directo si los polos son reales (ζ ≥ 1); si no, escribe los 4 polos que quieras.

**Validación y recomendaciones.** Sólo se rechaza una sintonía imposible: polos ≤ 0, ω<sub>n</sub>, ζ o ε ≤ 0, o un lazo discreto que es inestable incluso con el modelo perfecto (κ = 1) y sin retardo. Todo lo demás (ζ < 0.7, ε fuera de 0.12–0.5, |λ|·dt > 0.5, ω<sub>n</sub> alto, poco margen en κ) se aplica y se muestra como recomendación. El análisis (`nucleo/gpi.py: analizar_robustez`, servicio `~/comando` acción `analizar`) calcula los polos del lazo discreto (doble integrador, GPI integrado con Euler como en el código y 1 o 2 muestras de retardo) para κ de 0.02 a 20 y reporta el rango estable y el bien amortiguado (ζ ≥ 0.6); reproduce la tabla de la sección 13.3.

El supervisor y el autotuning conservan la "forma" (la relación entre polos, o ζ y ε) y sólo mueven ωn.

Cómo afectan a la robustez (simulación del doble integrador con 2 muestras de retardo a 200 Hz, ωn = 8; rango de κ = M_ctrl/M_real en que converge):

| Sintonía | κ mínimo | κ máximo |
|---|---|---|
| ζ = 1, ε = 0.25 (defecto) | ~0.2 | ~3 |
| ζ = 0.7, ε = 0.25 | ~0.3 | ~3 |
| ζ = 1.3, ε = 0.25 | ~0.15 | ~3 |
| ζ = 1, ε = 0.5 | ~0.3 | > 5 |
| ζ = 1, ε = 0.15 | ~0.15 | ~2 |

Reglas prácticas: ζ entre 1 y 1.3; ε = 0.25. Si el modelo **subestima** la inercia (κ bajo, oscilación lenta), baja ε (observador más rápido) o sube ζ. Si la **sobreestima** (κ alto, vibración rápida) o hay mucho retardo/ruido, sube ε hacia 0.4–0.5. El polo más rápido debe cumplir |λ|·dt ≤ 0.5 (a 200 Hz, ωn/ε ≤ 100 rad/s).

La perturbación estimada es φ̂ = k0 s1 + (k1 − k2 k3) s2 [rad/s²]. Se publica y sirve para estimar el modo de la base y kappa.

Importante: con un escalón de referencia el GPI sí se pasa (sus ceros); por eso todos los movimientos usan la trayectoria de 9.º grado con feedforward.

### 13.2 Inversa de B y las dos cotas del modelo

```text
M_cal(q) = D M(q) D + diag(J_a),  D = diag(√α)       (calibración)
control:     τ = S M_cal S v + r(t) α_g⊙g(q),  S = diag(√β)   (cota baja)
trayectoria: i = |f_M M_cal q*''|/K + |f_g g| /K + i0 ≤ margen·límite  (cota alta)
```

La cota baja (β ≤ 1) mantiene κ pequeño para la estabilidad; la cota alta (`factor_inercia_sup` 1.25, `factor_gravedad_sup` 1.15) evita trayectorias que saturarían.

### 13.3 Rango de κ = M_ctrl/M_real

Con κ ≠ 1 el polinomio es s³(s+k3) + κ(k2 s² + k1 s + k0). Se analizó el lazo discreto a 200 Hz con 1 y 2 muestras de retardo de medición:

| Polos | Retardo | Estable para κ en | Bien amortiguado (ζ ≳ 0.6) |
|---|---|---|---|
| [8, 8, 32, 32] | 1 muestra | 0.15 – 5.0 | ≈ 0.7 – 1.3 |
| [8, 8, 32, 32] | 2 muestras | 0.16 – 3.1 | ≈ 0.7 – 1.1 |
| [10, 10, 50, 50] | 1 muestra | 0.14 – 3.7 | ≈ 0.7 – 1.1 |
| [10, 10, 50, 50] | 2 muestras | 0.15 – 2.3 | ninguno (ζ máx ≈ 0.58) |

Consecuencias:

- El límite superior (~2–3) explica las oscilaciones de la prueba con J1 y J2: el modelo tenía las masas de J3–J5 y daba κ ≈ 3 en J2 (de 1.0 a 3.2 en J1 según la postura). Con J3–J5 "ausentes", κ = 1. En la planta de pruebas con 15 ms de retardo el caso viejo oscila 16° pico a pico y el corregido no oscila.
- También hay **límite inferior**: con κ < ~0.5 el amortiguamiento cae aunque sea estable, y esto no depende de wn (bajar wn no lo arregla). Por eso β no se baja a ciegas: lo elige el autotuning con la incertidumbre de α.
- Con la medición retrasada, los polos [8, 8, 32, 32] tienen bastante más margen que [10, 10, 50, 50]: en el Monte Carlo (±50 % en masas, armadura y K_tau, 3 muestras de retardo) los primeros no fallaron ningún caso y los segundos fallaron 6 de 27.

### 13.4 Anti-windup

Cuando la corriente satura, Δv = (i_sat − i)·K/M_ii se realimenta a s1 (back-calculation, ganancia `antiwindup_ganancia`·λ1) y s2 se congela si seguiría empujando hacia la saturación.

### 13.5 Arranque suave

Al habilitar, los integradores se inicializan para que la primera corriente sea exactamente la de sostener el peso. Después el feedforward de gravedad entra en rampa (`rampa_gravedad`, 1 s) mientras los integradores le ceden lo mismo, sin salto de corriente.

### 13.6 Tiempo, dt y watchdog

- El tiempo del lazo es el `header.stamp` de la medición: en Gazebo es tiempo simulado, así que el control sigue a la simulación aunque corra más lento que el tiempo real. Si el driver no llena el stamp, se usa la hora de llegada.
- dt = diferencia de stamps (acotado entre 0.2 y 3 veces el nominal). Mediciones repetidas se ignoran; si llegan más rápido que el lazo, se diezman.
- Watchdog (reloj monótono): sin medición más de `watchdog_congelar` → se congelan los integradores y se sostiene la gravedad; más de `watchdog_quitar` → corriente cero y estado **falla** (se sale con Habilitar cuando vuelve la medición).

### 13.7 Otras protecciones

- Encoder: NaN o saltos mayores que `salto_max` se rechazan; más de `muestras_invalidas_max` seguidas → falla. Las articulaciones continuas se desenvuelven.
- Error de seguimiento mayor que `error_max_deg` → con `accion_error: sostener` (por defecto) se aborta el movimiento y se sostiene la postura actual; si vuelve a pasar en menos de 3 s, falla con corriente cero (`sin_corriente` corta de inmediato).
- Paredes virtuales en los límites del URDF.
- Límite de pendiente del mando (`pendiente_max`).
- Paro de emergencia (servicio, tópico, interfaz): latched; `paro_accion: sin_corriente` (por defecto) o `congelar`. Ojo: con corriente cero J2/J3 (reductor strain wave) pueden bajar por su peso; J1/J4 (sinfín) normalmente no.

### 13.8 Escalones y señales suaves: sintonía y referencia (2026-12-02)

**Sintonía.** En las 4 articulaciones: ζ = 1, ωn = 8 rad/s, ε = 0.25, es decir polos [8, 8, 32, 32]. Antes, en el real, ωn era 0.5–1.0. Con ζ = 1 los cuatro polos son reales, así que el error no oscila. En `real.yaml` también va `modelo_friccion: "velocidad"`: la fricción se compensa con la velocidad deseada, así que en reposo no empuja y al llegar no se pasa.

**Feedforward completo.** τ = β·M(q)·v + C(q, q*')·q*' + g(q) + fricción. El término de Coriolis y centrífugas (`lazo.feedforward_coriolis`) usa la velocidad deseada, sin ruido de encoder.

**Cómo entra el objetivo.**

| Caso | Generador | Por qué |
|---|---|---|
| Objetivo aislado (un escalón), `generar: true` | Polinomio de 9.º grado | El más suave (jerk continuo): no excita la unión elástica |
| Objetivos en **flujo** (cada ≤ `intervalo_flujo` = 0.25 s), `generar: true` | **TD de Han** con la velocidad de la señal | Sigue la señal casi sin retraso y da q*', q*'' para el feedforward |
| `generar: false` (cualquier objetivo) | **TD de Han** | Escalón en tiempo mínimo, monótono, sin sobrepaso |
| `generar: false` + `filtro_escalon: ninguno` | Escalón crudo | Sólo para pruebas: con acción integral **siempre** se pasa |

El cambio entre polinomio y TD es automático y sin saltos: cada uno arranca del estado del otro.

**TD (diferenciador de seguimiento, ADRC).** x1' = x2, x2' = fhan(x1 − q_obj, x2 − q_obj', r, h0), con |x2| ≤ v. La función `fhan` (Han, 2009) es la ley de tiempo mínimo discreta del doble integrador. El tope r es el menor entre `a_max`·p² y la **aceleración que el motor puede dar en la postura**:

```text
τ_i  = 0.95·I_lím,i·K_i − |g_i(q)| − I_fricc,i·K_i        (corriente que sobra)
a_j  = min_i τ_i / |M_ij(q)|                              (|M_ij| ≥ 5 % de √(M_ii M_jj))
```

Así la referencia nunca pide más corriente de la que hay, contando lo que mover el codo le exige al hombro. Sin saturación no hay windup, y sin windup no hay sobreimpulso. Parámetros: `trayectoria.td_h0` (0.02 s), `td_margen_corriente` (0.95), `td_en_flujo`, `intervalo_flujo`.

**Resultados del banco** (`python3 test/banco_respuesta.py`): configuración real; planta con masas ±30 %, K_τ ±20 %, fricción seca, 2 muestras de retardo y encoder de 0.01°; peor caso de 6.

| | J1 | J2 | J3 | J4 |
|---|---|---|---|---|
| Escalón 30° (100 %): sobreimpulso | 0.11° | 0.05° | 0.03° | 0.02° |
| Error de seguimiento máx. | 0.45° | 0.10° | 0.27° | 0.11° |
| Error final | 0.02° | 0.01° | 0.01° | 0.00° |
| Senoidal ±20° a 0.25 Hz en vivo: error rms | 0.26° | 0.14° | 0.10° | 0.10° |

Antes (ωn ≈ 1): error de seguimiento de 15–30° y, a los 6 s, todavía faltaban 2–23°.

**β = 1 (2026-12-02).** Antes el autotuning bajaba β (hasta 0.6) para "cubrir la incertidumbre" de la inercia. En el banco, con masas ±30 % y ±50 %, y en casos extremos de 0.4× y 2.5×, β = 1 siempre fue lo mejor: los integradores del GPI ya absorben el error de inercia, y bajar β sólo empeora el seguimiento (β = 0.75: hasta 70 % más error). Ahora β = 1 en todos los archivos y el autotuning lo deja en 1. Sólo lo baja, nunca de 0.85, si la incertidumbre identificada pasa del 25 %.

**Ganancias que se ajustan solas a la frecuencia.** Con `lazo.ajustar_ganancias_a_frecuencia: true` (por defecto), si el polo más rápido no cabe en el lazo (|λ|·dt > `limite_polo_dt` = 0.45), todos los polos se escalan con la misma forma, en lugar de rechazar la configuración, y se avisa en el log. Basta con poner `frecuencia_control` igual a la de la medición: a 200 y 100 Hz queda ωn = 8; a 50 Hz, ωn ≈ 5.6 (banco a 50 Hz: sobreimpulso ≤ 0.28°, error final ≤ 0.18°).

**¿Por qué no una librería (ros2_control)?** Su `joint_trajectory_controller` sobre esfuerzo es un PID por articulación sin modelo: no compensa la gravedad (J2 necesita ~5 A sólo para sostenerse) ni el acoplamiento. Este control ya es par calculado con Pinocchio, más observador de perturbación, más referencia con forma, que es lo que haría una implementación "de libro".

**Límites honestos.**
- Pon `frecuencia_control` igual a la frecuencia real de la medición; las ganancias se ajustan solas.
- Una señal que pida más aceleración que `a_max` (p. ej. J1 ±20° a 0.5 Hz pide 3.4 rad/s² con un tope de 2) no se puede seguir. El TD la recorta y la sigue con retraso.
- La unión elástica de J2 no la ven los encoders, así que estos errores son en las articulaciones. Si J2 vibra en el real, baja su ωn a 5–6 o usa el conformador (sección 16).
- En posturas donde sostener el peso ya casi agota la corriente (brazo estirado y horizontal: ~5.6 A de 6.85 A en J2), el TD se mueve lento a propósito.

## 14. Robot real (Jetson)

1. Copiar el workspace (o `git pull`) y compilar (sección 6).
2. Con los drivers encendidos, descubrir los nombres:

```bash
ros2 topic list
ros2 topic info -v <tópico>
ros2 topic echo --once <tópico>
```

3. Editar `config/plataformas/real.yaml`, sólo las líneas `# <-- AJUSTAR`: tópicos, QoS, `tipo_mando`, nombres, `signo`, `unidad_posicion` del servo y el tipo de encoder de cada articulación.
4. Revisar en `config/brazos/principal.yaml` las `postura_encendido_urdf` (postura física al encender).
5. Verificar la frecuencia de la medición: `ros2 topic hz /arm_feedback/joint1_deg` y poner `lazo.frecuencia_control` igual (sección 14.1).
6. Lanzar:

```bash
ros2 launch control_adrc_rover real.launch.py
```

7. Abrir la interfaz en la PC del rover con la dirección que imprime la terminal.

**Prueba con sólo J1** (J2–J5 desmontadas):

```bash
ros2 launch control_adrc_rover real.launch.py montadas:=1
```

Objetivo de prueba: `{data: [10.0, 5.0]}` (un ángulo + 5 %) o desde la interfaz "Mover sólo ésta". Con J1 y J2: `montadas:=2`.

Antes de la primera prueba, revisa la sección 19.

### 14.1 Medición del robot real: `/arm_feedback/jointN_deg` (sin traductor)

El robot publica la posición de cada articulación en su propio `std_msgs/Float64`, en grados (`/arm_feedback/joint1_deg` … `joint5_deg`). Antes un nodo aparte, `arm_feedback_translator`, los juntaba en un JointState a 50 Hz fijos (`/arm_feedbacks`). Ahora el control los lee directo:

```yaml
interfaz:
  tipo_estado: "float64_por_articulacion"
  patron_topico_estado: "/arm_feedback/joint{n}_deg"   # {n} = 1..5, o {articulacion}
  unidad_estado: "deg"
  espera_max_estado: 0.0     # 0 = 1 periodo del lazo
```

Así queda el grafo de nodos en el robot:

```text
ANTES:  talon_joints_node / epos4_torque_node ──/arm_feedback/jointN_deg──► arm_feedback_translator ──/joint_states──► adrc_simple ──/arm_teleop/jointN/current──► drivers
AHORA:  talon_joints_node / epos4_torque_node ──/arm_feedback/jointN_deg──► adrc_simple ──/arm_teleop/jointN/current──► drivers
                                                                           └──/joint_states (opcional, para RViz u otros)
```

Con `topico_publicar_estado: "/joint_states"` (así viene en `real.yaml`) el control re-publica la medición igual que el traductor: JointState con los nombres del driver y la posición en rad, sin signo ni offset, sólo de las articulaciones que llegan. Si nadie usa `/joint_states`, pon `""` y te ahorras ese mensaje.

Una articulación puede tener su propio tópico con `articulaciones.<J>.topico_estado`. Sólo se suscribe a las articulaciones activas y medidas (con `montadas:=2`, sólo J1 y J2). **Ya no hay que lanzar `arm_feedback_translator`. Si sigue corriendo, deténlo**: él y el control publicarían los dos en `/joint_states`.

Cómo junta las muestras:

- El paso del lazo se ejecuta **en cuanto llega una muestra nueva de todas** las articulaciones medidas. No hay temporizador intermedio, así que no se añade retardo ni se repiten muestras (el traductor añadía hasta 20 ms y re-publicaba valores viejos).
- Si una se atrasa, se espera `espera_max_estado` y se usa el último valor de las demás, siempre que ninguna sea más vieja que `seguridad.watchdog_congelar`.
- Si una articulación **no llega**, el traductor la publicaba como 0.0: el cero se fijaba mal y el control veía un salto. Ahora no se ejecuta el lazo con ella. Se avisa ("Medición no detectada: Joint_2 …") y el watchdog congela y, tras `watchdog_quitar`, quita la corriente. Cuando vuelve, se avisa y hay que "Habilitar".
- La hora del paso es la de llegada (Float64 no trae stamp).

**Frecuencia.** `lazo.frecuencia_control` debe ser la frecuencia real de la medición. Compruébala con:

```bash
ros2 topic hz /arm_feedback/joint1_deg
```

Si la medición llega más lento, el control lo avisa ("La medición llega a ~50 Hz pero lazo.frecuencia_control = 200 Hz…"). En ese caso, en `plataformas/real.yaml`, pon por ejemplo `lazo.frecuencia_control: 50.0` y `seguridad.watchdog_congelar: 0.08` / `watchdog_quitar: 0.25` (3–5 periodos). A 50 Hz el polo más rápido debe cumplir |λ| ≤ 25 rad/s; con ε = 0.25, ωn ≤ 6.

Para volver a un JointState (otro driver o el traductor): `tipo_estado: "joint_state"` y `topico_estado`. También se cambia desde la interfaz, en la tarjeta de plataforma.

### 14.2 Calibración una por una: arrancar con los motores apagados

En `plataformas/real.yaml` viene `lazo.arrancar_apagadas: true`. El control arranca habilitado pero con **todas las articulaciones apagadas**: corriente 0 en J1–J4 y nada al servo J5. La medición sí se lee, así que la postura en la que arranca queda como el cero (0°) del usuario.

Cada articulación se enciende y se apaga por separado:

- **Interfaz web:** botón *Motor* (Encendida/Apagada) de cada articulación, en la tarjeta Mover.
- **Tópico:**
  ```bash
  ros2 topic pub --once /brazo/energizar std_msgs/msg/String "{data: 'Joint_2=on'}"
  ros2 topic pub --once /brazo/energizar std_msgs/msg/String "{data: 'Joint_2=off'}"
  ros2 topic pub --once /brazo/energizar std_msgs/msg/String "{data: 'todas=off'}"
  ```
- **Servicio:** `~/comando` con `accion: energizar` y `datos: {"Joint_2": true}`.

Qué hace:

- **Al encender**, la articulación se queda donde está. Su referencia es la posición medida y su integrador arranca en la gravedad, así que la corriente sube (con `pendiente_max`) a la necesaria para sostener el peso, sin salto. Sólo se puede encender con el control habilitado y el brazo quieto.
- **Apagada**, la corriente es 0 y su referencia sigue a la medición, aunque la muevas con la mano. Su masa sigue en el modelo con la postura real, así que las encendidas compensan bien la gravedad.
- Los objetivos de una articulación apagada **se ignoran**. Si sólo pides apagadas, el movimiento se rechaza.
- Un **paro** o una **falla** vuelven a apagar todas. Al liberar y habilitar hay que encenderlas otra vez, una por una.
- El **autotuning** pide que estén encendidas todas las articulaciones con corriente.

**Cuidado:** apagada significa corriente 0. Si el reductor no se sostiene solo, el eslabón cae por su peso. J1 y J4 (sinfín) normalmente no caen; J2 y J3 sí pueden. Arranca con el brazo apoyado o en una postura donde el peso no lo haga caer, y enciende primero J2 y J3. Con el brazo completo y el hombro horizontal (`postura_encendido_urdf` de J2 = −1.5707), J2 necesita unos 6 A sólo para sostener el peso, y su límite es 6.85 A. Si la postura de encendido es otra, corrige `postura_encendido_urdf`, porque con ella el modelo sabe hacia dónde jala la gravedad.

Para arrancar con todo encendido, como antes: `arrancar_apagadas: false`.

### 14.3 Ganancias del robot real

`config/ajustes/principal_real.yaml` es el archivo de ajustes con que corre la Jetson. Se copió de ella el 2026-12-01. Tiene J1 calibrada por autotuning (α = 0.59, armadura = 0.46, fricción = 0.28 A, β = 0.97, ωn = 0.85) y J1 y J2 con encoder incremental. Lo que guardes desde la interfaz en el robot se escribe ahí: súbelo a git para que la laptop y la Jetson tengan lo mismo.

## 15. Autotuning y supervisor

### 15.1 Autotuning

Desde la interfaz (botón) o:

```bash
ros2 action send_goal --feedback /adrc_simple/autotune control_adrc_interfaces/action/Autotune "{articulaciones: ['Joint_1', 'Joint_2'], aplicar: true, guardar: false}"
```

Etapas:

1. **Identificación**: en las posturas `autotune.posturas` (retraída, media, extendida) mueve cada articulación ±`amplitud_deg` con corriente reducida (la de sostener la postura más `factor_corriente` del margen restante). Con la aceleración de referencia (sin derivar el encoder) resuelve por mínimos cuadrados α, J_a, fricción y α_g. Si M_ii no cambia entre posturas (p. ej. J3, J4), identifica un solo factor de inercia total.
2. **β**: tras calibrar, κ ≈ 1; β cubre la incertidumbre de α (±2σ), sin bajar de 0.6.
3. **Ancho de banda** (apagado por defecto; `autotune.ajustar_ancho_banda: true`): en la postura media sube wn por pasos (`paso_wn`) hasta que aparece sobreimpulso u oscilación (o `wn_max`) y deja wn 35 % abajo (`margen_wn`). Por defecto el autotuning **no cambia las ganancias**: sólo calibra el modelo y β.

Se aborta (y restaura todo) si el error supera `error_aborto_deg`, si el control sale de habilitado o si la corriente queda saturada más de 0.5 s.

Los resultados quedan en `config/ajustes/<brazo>_<plataforma>.yaml` si se guardan (se carga al arrancar y se edita a mano).

**Antes de correrlo**: verifica que las posturas no choquen con el rover (q2 = 0 es vertical hacia arriba; q2 = −1.5707 horizontal hacia adelante).

### 15.2 Supervisor

Se enciende o apaga en Límites › Seguridad (`supervisor.habilitado`). Apágalo para comparar sintonías o medir el ISE: si no, puede cambiar ω<sub>n</sub> a mitad de una prueba.

Tras cada movimiento observa `supervisor.ventana` segundos. Si el sobreimpulso supera max(`umbral_sobreimpulso_deg`, `umbral_sobreimpulso_pct`·|Δq|) o hay más de `cruces_max` cruces del error, multiplica los polos de esa articulación por `factor_reduccion` (0.85) sin bajar de `wn_min`, y lo registra en los eventos. **Nunca sube ganancias.** Si κ estimado es < 0.6, no baja wn (no ayudaría) y pide el autotuning.

κ se estima en línea con mínimos cuadrados recursivos de φ̂ contra q*'' (sección 13.1); aparece en la interfaz y en `EstadoControl.kappa`.

## 16. Base elástica: conformador y estimación del modo

El chasis con suspensión se comporta como un modo poco amortiguado. El conformador (input shaper) filtra la referencia para no excitarlo:

| Tipo | Retardo | Comentario |
|---|---|---|
| ninguno | 0 | sin filtro |
| zv | Td/2 | sensible a error de frecuencia |
| zvd | Td | más robusto (recomendado) |
| ei | Td | tolera vibración residual V |

La duración mínima de cada movimiento queda ligada al periodo del modo (`ciclos_modo_min`/f).

Para estimar el modo:

1. Haz un movimiento rápido del brazo.
2. Desde la interfaz, "Estimar modo", o `ros2 service call /adrc_simple/estimar_modo std_srvs/srv/Trigger`, o:

```bash
ros2 run control_adrc_rover estimar_modo --segundos 8
```

Se toma φ̂ (perturbación estimada) tras el movimiento, se busca el pico del espectro (0.8–20 Hz) y se estima ζ (decremento logarítmico o media potencia). Si el pico no destaca del ruido se informa "sin pico claro".

3. Aplica: `shaper.tipo zvd`, `shaper.frecuencia_hz`, `shaper.amortiguamiento` (con el brazo quieto).

**IMU (más adelante)**: pon `interfaz.topico_imu` (p. ej. `/imu_data`); el servicio `estimar_modo` también analiza su aceleración. El diseño ya separa la estimación (`nucleo/shaper.py`) del origen de la señal.

## 17. Pruebas automáticas

En la PC (sin ROS corriendo):

```bash
cd ~/ros2_ws/src/control_adrc_rover
python3 -m pytest -q test --ignore=test/test_flake8.py --ignore=test/test_pep257.py --ignore=test/test_copyright.py
cd ../control_adrc_gui && python3 -m pytest -q test
```

Incluyen: configuración y validación, GPI (rechazo de perturbación, φ̂, anti-windup, cambio de polos sin salto), trayectoria (fronteras, límites, replaneo continuo), protecciones, conformador (ZVD elimina > 95 % de la vibración) y estimación del modo, supervisor, estimador de κ, identificación, modelo reducido (ausentes, sólo J1, validación del árbol), lazo completo con una planta en Python (sin sobreimpulso, sólo J1, el caso J1+J2 con masas de más que oscila y su corrección, watchdog, paro), Monte Carlo con masas, armadura y K_tau ±50 % (`MC_N=30` para más casos) y el autotuning.

Gazebo con masas distintas: `escala_masa:=0.6` o `1.4` en `gazebo.launch.py`.

## 18. Problemas comunes

- **Nunca dice "Cero fijado"**: no llega la medición. Revisa `ros2 topic hz` del `topico_estado`; si sale "no encuentro [...] Nombres recibidos: [...]", copia esos nombres a `nombre_en_estado`; en la Jetson prueba `qos_estado_best_effort: true`; en sim revisa que corra el puente (`gazebo.launch.py` ya lo lanza).
- **"Configuración inválida: …"**: el mensaje dice el archivo, la clave y el valor. Casi siempre es un número sin punto decimal, un límite por encima del motor o una articulación activa que cuelga de una ausente.
- **Oscila**: revisa que los estados coincidan con lo montado (κ). Mira κ en la interfaz: > 1.4 → baja β o corre el autotuning; < 0.6 → el modelo subestima la inercia: autotuning (bajar wn no sirve). Revisa la frecuencia de la medición y `signo`.
- **Estado falla "sin medición"**: el watchdog quitó la corriente. Cuando vuelva la medición, "Habilitar".
- **Objetivo rechazado "sostener el brazo… pide X A"**: esa postura excede el límite de corriente; es un límite físico.
- **Muy lento / "alargada para no exceder la corriente"**: el motor no da para más en esa postura (típico: hombro con el brazo estirado).
- **La interfaz no abre**: en WSL usa la IP que imprime la terminal (`http://172.x.x.x:8080`); a veces Windows no reenvía `localhost` a WSL. Si quedó un proceso viejo ocupando el puerto, ciérralo (`pkill -f control_gui`).
- **El paro no se quita**: "Liberar paro" y después "Habilitar" (son dos pasos a propósito).
- **colcon falla en control_adrc_interfaces**: compila desde `~/ros2_ws` y verifica `ros-humble-rosidl-default-generators` (viene con ROS).

## 19. Reglas de seguridad (robot real)

1. Primero en simulación con el mismo perfil (sólo cambia la plataforma).
2. Paro de emergencia FÍSICO a la mano y fuente con límite de corriente. El paro de la interfaz es de software.
3. Primeras pruebas: sin carga, 10 % de velocidad, 5–10°, una articulación a la vez (`.nan` o "Mover sólo ésta").
4. Verifica el sentido de giro de cada motor ANTES de cerrar el lazo (`signo`).
5. Configura también el límite de corriente en el propio driver.
6. Nunca subas `limite_mando` por encima de la corriente continua (Maxon 9.34 A) ni del par continuo del reductor (27 N·m → 6.86 A con K_tau = 3.94). El control lo rechaza.
7. Con encoders incrementales, enciende el brazo SIEMPRE en la postura de `postura_encendido_urdf`.
8. Si al arrancar el brazo no está quieto, detenlo: el cero se fija con la primera medición.
9. Usa el modo calibración para autotuning y ajustes: si se cierra la página, el control se para.
10. El autotuning mueve el brazo: revisa las posturas antes.

## 20. Valores supuestos que conviene verificar

- Sinfín de J1 y J4: 10:1 con eficiencia 0.5; caja Yellow Jacket 50.9:1 (`motores.yellow_jacket_sinfin`).
- Inercia del rotor Yellow Jacket: 3e-6 kg·m² (armadura ≈ 0.777).
- Corriente segura Yellow Jacket: 2.5 A en el robot (`plataformas/real.yaml`); 6.54 A en simulación.
- Eficiencia del GSW 62 A: 0.75 (K_tau = 3.94 N·m/A).
- J5 (servo): se manda posición; se supuso que no reporta posición (`medida: false`) y que su driver espera radianes.
- Posturas del autotuning.

El autotuning identifica la inercia, la armadura y la fricción "vistas" por el lazo (ya incluyen el error de K_tau).

## 21. Glosario

- **ADRC / GPI**: control por rechazo activo de perturbaciones; el GPI (Sira-Ramírez) usa integrales del error en lugar de un observador explícito.
- **φ̂ (phi_hat)**: perturbación estimada por los integradores [rad/s²].
- **κ (kappa)**: M_ctrl/M_real; 1 es ideal.
- **β (beta)**: factor ≤ 1 de la inercia usada por el control.
- **α, α_g**: escalas de inercia y gravedad identificadas.
- **Armadura**: inercia del rotor × reducción².
- **Activa / bloqueada / ausente**: se controla / fija con masa / no montada.
- **Inversa de B**: i = K⁻¹(M v + g).
- **Anti-windup**: evita que los integradores crezcan mientras la corriente satura.
- **Watchdog**: vigila que la medición siga llegando.
- **Conformador (input shaper)**: filtro de la referencia que no excita un modo de vibración.
- **Lifecycle**: estados configurar/activar/desactivar de un nodo.
- **Heartbeat**: latido periódico que prueba que la interfaz sigue viva.
- **Latched (transient_local)**: el último valor publicado llega también a quien se suscribe después.
- 1 rad = 57.3°. ROS trabaja en radianes; tú mandas grados.
