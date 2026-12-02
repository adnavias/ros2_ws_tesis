"""Generador de trayectorias multiarticulares de 9.º grado (mínimo snap-dot).

Para cada articulación se construye el polinomio de 9.º grado

    q*(t) = sum_{k=0}^{9} a_k t^k,   t in [0, T],

con diez condiciones de frontera (posición y sus primeras cuatro derivadas
en ambos extremos):

    q*(0) = q0,  q*'(0) = v0,  q*''(0) = acc0,  q*'''(0) = j0,  q*''''(0) = s0,
    q*(T) = qf,  q*'(T) = 0,   q*''(T) = 0,     q*'''(T) = 0,   q*''''(T) = 0.

Con condiciones iniciales nulas se reduce a q0 + (qf - q0) s(tau), tau = t/T,

    s(tau) = 126 tau^5 - 420 tau^6 + 540 tau^7 - 315 tau^8 + 70 tau^9,

equivalente a una curva de Bézier de grado 9 con puntos de control
(q0, q0, q0, q0, q0, qf, qf, qf, qf, qf). Frente a la quíntica, la
referencia es continua hasta el snap (4.ª derivada) y el jerk arranca y
termina en cero; el contenido espectral de la aceleración, y por tanto del
torque de feedforward, decae más rápido en alta frecuencia, lo que reduce
la excitación de modos flexibles y holguras de la transmisión.

Replaneación a mitad de movimiento: si llega un objetivo nuevo mientras la
trayectoria está activa, el jerk y el snap iniciales se toman de la propia
trayectoria en curso (salvo que se den explícitamente), de modo que la
nueva curva no tiene saltos hasta la 4.ª derivada.

Duración automática y sincronizada: para un movimiento reposo-reposo,
    |q*'|_max  = 2.4609 |dq| / T        (315/128)
    |q*''|_max = 9.3720 |dq| / T^2,
    |q*'''|_max = 78.75 |dq| / T^3,
de modo que la duración mínima que respeta V_MAX, A_MAX y (opcional)
J_MAX en la articulación j es
    T_j = max(2.4609 |dq_j| / V_MAX_j, sqrt(9.3720 |dq_j| / A_MAX_j),
              cbrt(78.75 |dq_j| / J_MAX_j)).
Todas las articulaciones usan T = max(T_min, max_j T_j / p), donde p es la
escala de velocidad (1.0 = 100 %). A igual desplazamiento y límites, el
movimiento dura ~31 % más que con la quíntica (cota de velocidad) o ~27 %
más (cota de aceleración): es el precio de la mayor suavidad.

Los coeficientes se calculan en tiempo normalizado tau in [0, 1] para
evitar el mal condicionamiento de las potencias altas de T.

El módulo es independiente de ROS: se puede probar y graficar por separado.

Nota: versiones anteriores de la guía la llamaban "quíntica"; es de 9.º
grado (mínimo snap-dot).

Autor: Adán Medina Covarrubias
"""

import math
from math import factorial
from typing import Optional, Tuple

import numpy as np

ORDEN: int = 9
N_COEF: int = ORDEN + 1

PEAK_VEL_FACTOR: float = 315.0 / 128.0          # 2.4609375
PEAK_ACC_FACTOR: float = 9.371973879            # max |s''(tau)|, tau ~ 0.3110
PEAK_JERK_FACTOR: float = 78.75                 # max |s'''(tau)| (tau = 0.5)


def _matriz_final() -> np.ndarray:
    """Matriz 5x5 que liga b5..b9 con s^(m)(1), m = 0..4 (tau normalizado)."""
    A = np.zeros((5, 5))
    for m in range(5):
        for i, k in enumerate(range(5, N_COEF)):
            A[m, i] = factorial(k) / factorial(k - m)
    return A


_A_FIN_INV: np.ndarray = np.linalg.inv(_matriz_final())


class TrayectoriaNonica:
    """Trayectoria de 9.º grado sincronizada para N articulaciones."""

    def __init__(self, v_max: np.ndarray, a_max: np.ndarray,
                 t_min: float, j_max: Optional[np.ndarray] = None) -> None:
        """Guarda los límites y deja la trayectoria inactiva.

        Args:
            v_max: velocidad máxima por articulación [rad/s].
            a_max: aceleración máxima por articulación [rad/s^2].
            t_min: duración mínima de cualquier movimiento [s].
            j_max: jerk máximo al 100 % [rad/s^3]; 0 o None = sin límite.
        """
        self.v_max = np.asarray(v_max, dtype=float)
        self.j_max = (np.zeros_like(self.v_max) if j_max is None
                      else np.asarray(j_max, dtype=float))
        self.a_max = np.asarray(a_max, dtype=float)
        self.t_min = float(t_min)
        n = self.v_max.size
        self.coef = np.zeros((N_COEF, n))   # filas: b0..b9 en tau normalizado
        self.q_final = np.zeros(n)
        self.t0 = 0.0
        self.duration = 0.0
        self.active = False

    # ------------------------------------------------------------------
    def duracion(self, delta_q: np.ndarray, escala: float = 1.0) -> float:
        """Duración sincronizada que respeta escala*V_MAX y escala^2*A_MAX."""
        dq = np.abs(delta_q)
        t_vel = PEAK_VEL_FACTOR * dq / self.v_max
        t_acc = np.sqrt(PEAK_ACC_FACTOR * dq / self.a_max)
        t_req = max(float(np.max(t_vel, initial=0.0)),
                    float(np.max(t_acc, initial=0.0)))
        con_j = self.j_max > 0.0
        if np.any(con_j):
            t_jerk = np.cbrt(PEAK_JERK_FACTOR * dq[con_j] / self.j_max[con_j])
            t_req = max(t_req, float(np.max(t_jerk)))
        return max(self.t_min, t_req / escala)

    def planear(self, t_now: float, q0: np.ndarray, v0: np.ndarray,
                acc0: np.ndarray, q_final: np.ndarray,
                escala: float = 1.0,
                jerk0: Optional[np.ndarray] = None,
                snap0: Optional[np.ndarray] = None,
                duracion_min: float = 0.0) -> float:
        """Calcula los coeficientes de un nuevo movimiento.

        Args:
            escala: escala de velocidad p (1.0 = 100 %, 0.1 = 10 %).
            jerk0, snap0: 3.ª y 4.ª derivadas iniciales. Si son None y hay
                una trayectoria activa, se toman de ella en t_now; si no,
                se suponen cero.
            duracion_min: duración mínima adicional [s] (p. ej. la que
                exige la corriente o el periodo del modo de la base).

        Returns:
            Duración T del movimiento [s].
        """
        q0 = np.asarray(q0, dtype=float)
        v0 = np.asarray(v0, dtype=float)
        acc0 = np.asarray(acc0, dtype=float)
        q_final = np.asarray(q_final, dtype=float)

        if jerk0 is None or snap0 is None:
            if self.active and (t_now - self.t0) < self.duration:
                d = self.derivadas(t_now - self.t0, 4)
                j_act, s_act = d[3], d[4]
            else:
                j_act = s_act = np.zeros_like(q0)
            jerk0 = j_act if jerk0 is None else np.asarray(jerk0, float)
            snap0 = s_act if snap0 is None else np.asarray(snap0, float)

        h = q_final - q0
        T = max(self.duracion(h, escala), float(duracion_min))

        # Condiciones iniciales en tau: b_k = q^(k)(0) T^k / k!
        b = self.coef
        b[0] = q0
        b[1] = v0 * T
        b[2] = acc0 * T ** 2 / 2.0
        b[3] = jerk0 * T ** 3 / 6.0
        b[4] = snap0 * T ** 4 / 24.0

        # Condiciones finales: s^(m)(1) = qf (m=0), 0 (m=1..4)
        rhs = np.zeros((5, q0.size))
        for m in range(5):
            objetivo = q_final if m == 0 else 0.0
            aporte = np.zeros(q0.size)
            for k in range(m, 5):
                aporte += factorial(k) / factorial(k - m) * b[k]
            rhs[m] = objetivo - aporte
        b[5:] = _A_FIN_INV @ rhs

        self.q_final = q_final.copy()
        self.t0 = t_now
        self.duration = T
        self.active = True
        return T

    # ------------------------------------------------------------------
    def derivadas(self, t: float, n_der: int = 2) -> list:
        """Devuelve [q*, q*', ..., q*^(n_der)] en el tiempo relativo t.

        Evalúa por Horner en tau = t/T y reescala cada derivada por T^-m.
        """
        T = self.duration
        n = self.coef.shape[1]
        if T <= 0.0:
            return [self.q_final.copy()] + [np.zeros(n)] * n_der
        tau = min(max(t / T, 0.0), 1.0)
        out = []
        c = self.coef
        for m in range(n_der + 1):
            acc = np.zeros(n)
            for k in range(ORDEN, m - 1, -1):
                acc = acc * tau + c[k] * (factorial(k) / factorial(k - m))
            out.append(acc / T ** m)
        return out

    def evaluar(self, t: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Evalúa (q*, q*', q*'') en el tiempo relativo t in [0, T].

        No modifica el estado; sirve para revisar la trayectoria planeada.
        """
        q, qd, qdd = self.derivadas(t, 2)
        return q, qd, qdd

    def muestrear(self, t_now: float
                  ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Evalúa (q*, q*', q*'') en el tiempo absoluto t_now.

        Fuera de [0, T] devuelve la posición final con velocidad y
        aceleración nulas y marca la trayectoria como terminada.
        """
        t = t_now - self.t0
        if not self.active or t >= self.duration:
            self.active = False
            zero = np.zeros_like(self.q_final)
            return self.q_final, zero, zero
        return self.evaluar(t)

    def fijar(self, q: np.ndarray) -> None:
        """Fija la referencia en q, sin movimiento."""
        self.q_final = np.asarray(q, dtype=float).copy()
        self.active = False

    def estado_en(self, t_now: float) -> list:
        """[q, q', q'', q''', q''''] en el tiempo absoluto t_now."""
        t = t_now - self.t0
        if not self.active or t >= self.duration:
            self.active = False
            z = np.zeros_like(self.q_final)
            return [self.q_final.copy(), z, z, z, z]
        return self.derivadas(t, 4)


# Alias heredado (versiones previas importaban TrayectoriaQuintica).
TrayectoriaQuintica = TrayectoriaNonica


# ----------------------------------------------------------------------
# Diferenciador de seguimiento (TD) de Han: "transitorio arreglado" del ADRC
# ----------------------------------------------------------------------
def fhan(x1: np.ndarray, x2: np.ndarray, r: np.ndarray,
         h0: float) -> np.ndarray:
    """Función de síntesis de tiempo mínimo discreta de Han (2009).

    Para el doble integrador x1' = x2, x2' = u con |u| <= r, devuelve el
    u que lleva (x1, x2) a (0, 0) en tiempo mínimo y sin sobrepaso; h0 es
    el factor de filtrado (h0 = h es tiempo mínimo exacto; h0 > h suaviza
    la llegada).
    """
    d = r * h0
    d0 = h0 * d
    y = x1 + h0 * x2
    a0 = np.sqrt(d * d + 8.0 * r * np.abs(y))
    a = np.where(np.abs(y) > d0, x2 + 0.5 * (a0 - d) * np.sign(y),
                 x2 + y / h0)
    return np.where(np.abs(a) > d, -r * np.sign(a), -r * a / d)


class ObjetivoTD:
    """Objetivo pendiente para el TD (planear() lo arma sin tocar el
    estado del lazo; aplicar_trayectoria() lo entrega con el lock).
    `td_nuevo`: TD ya iniciado en el estado de la referencia si la que
    está en curso no es un TD (cambio polinomio -> TD sin saltos)."""

    def __init__(self, t: float, q_final: np.ndarray, v_cap: np.ndarray,
                 a_cap: np.ndarray, duracion: float,
                 td_nuevo: Optional['TrayectoriaTD'] = None) -> None:
        self.td_nuevo = td_nuevo
        self.t0 = float(t)
        self.q_final = np.asarray(q_final, dtype=float).copy()
        self.v_cap = np.asarray(v_cap, dtype=float).copy()
        self.a_cap = np.asarray(a_cap, dtype=float).copy()
        self.duration = float(duracion)


class TrayectoriaTD:
    """Referencia por diferenciador de seguimiento (TD), ADRC clásico.

    El objetivo puede ser un ESCALÓN o una señal que llega muestra a
    muestra (p. ej. una función suave). El TD integra, por articulación,

        x1' = x2,   x2' = fhan(x1 - q_obj, x2, r, h0),   |x2| <= v_max,

    y entrega q* = x1, q*' = x2 y q*'' (la salida de fhan, con un filtro
    de primer orden para que el feedforward no dé saltos). Ante un escalón
    genera el transitorio de tiempo mínimo con |q*''| <= r y |q*'| <= v_max,
    monótono (sin sobreimpulso); ante una señal suave la sigue con un
    retardo de pocas muestras y da sus derivadas para el feedforward.

    Misma interfaz que TrayectoriaNonica (fijar, estado_en, active,
    q_final, t0, duration).
    """

    def __init__(self, v_max: np.ndarray, a_max: np.ndarray, t_min: float,
                 j_max: Optional[np.ndarray] = None, h0: float = 0.02,
                 h_int: float = 0.001) -> None:
        self.v_max = np.asarray(v_max, dtype=float).copy()
        self.a_max = np.asarray(a_max, dtype=float).copy()
        n = self.v_max.size
        self.j_max = (np.zeros(n) if j_max is None
                      else np.asarray(j_max, dtype=float).copy())
        self.t_min = float(t_min)
        self.h0 = float(h0)
        self.h_int = float(h_int)
        self.v_cap = self.v_max.copy()
        self.r = self.a_max.copy()
        self.x1 = np.zeros(n)
        self.x2 = np.zeros(n)
        self.u = np.zeros(n)
        self.u_f = np.zeros(n)
        self.q_final = np.zeros(n)
        self.t0 = 0.0
        self.duration = 0.0
        self._t = None
        self._llego = True
        # Objetivo en movimiento (flujo de muestras): velocidad estimada
        # con las dos últimas muestras y extrapolación durante un intervalo
        self.v_obj = np.zeros(n)
        self._q_prev: Optional[np.ndarray] = None
        self._t_prev: Optional[float] = None
        self._horizonte = 0.0
        self.intervalo_flujo = 0.25      # [s] muestras más separadas: escalón
        # tope de aceleración que el motor puede dar en la postura actual
        # (lo actualiza el controlador con el modelo); inf = sin tope extra
        self.r_disp = np.full(n, np.inf)

    @property
    def active(self) -> bool:
        return not self._llego

    @active.setter
    def active(self, valor: bool) -> None:
        if not valor:
            self._llego = True

    def fijar(self, q: np.ndarray) -> None:
        q = np.asarray(q, dtype=float)
        self.x1 = q.copy()
        self.x2 = np.zeros_like(q)
        self.u = np.zeros_like(q)
        self.u_f = np.zeros_like(q)
        self.q_final = q.copy()
        self._llego = True
        self._t = None
        self.duration = 0.0
        self.v_obj = np.zeros_like(q)
        self._q_prev = None
        self._t_prev = None
        self._horizonte = 0.0

    def desde(self, t: float, q: np.ndarray, qd: np.ndarray,
              qdd: np.ndarray) -> None:
        """Arranca el TD en el estado de otra referencia (sin saltos)."""
        self.fijar(q)
        self.x2 = np.asarray(qd, dtype=float).copy()
        self.u_f = np.asarray(qdd, dtype=float).copy()
        self._t = t
        self._llego = False

    def _objetivo_en(self, tau: float):
        """Posición y velocidad del objetivo (extrapolado) en tau."""
        if self._t_prev is None or not np.any(self.v_obj):
            return self.q_final, np.zeros_like(self.q_final)
        dt = min(max(tau - self._t_prev, 0.0), self._horizonte)
        en_horizonte = (tau - self._t_prev) < self._horizonte
        return (self.q_final + self.v_obj * dt,
                self.v_obj if en_horizonte else np.zeros_like(self.v_obj))

    def objetivo(self, t: float, q_final: np.ndarray, v_cap: np.ndarray,
                 a_cap: np.ndarray) -> float:
        """Nuevo objetivo (escalón o siguiente muestra de una señal).
        Devuelve la duración estimada (tiempo mínimo con los topes)."""
        q_final = np.asarray(q_final, dtype=float)
        if self._t is None:
            self._t = t
        self.v_cap = np.asarray(v_cap, dtype=float).copy()
        self.r = np.asarray(a_cap, dtype=float).copy()
        # ¿es la siguiente muestra de una señal? -> su velocidad
        if (self._t_prev is not None and self._q_prev is not None
                and 0.0 < t - self._t_prev <= self.intervalo_flujo):
            dtm = t - self._t_prev
            v = (q_final - self._q_prev) / dtm
            vmax = np.where(np.isfinite(self.v_cap), self.v_cap, np.inf)
            self.v_obj = np.clip(np.nan_to_num(v), -vmax, vmax)
            self._horizonte = 1.5 * dtm
        else:
            self.v_obj = np.zeros_like(q_final)
            self._horizonte = 0.0
        self._q_prev, self._t_prev = q_final.copy(), t
        self.q_final = q_final.copy()
        self.t0 = t
        dq = np.abs(q_final - self.x1)
        v = np.where(np.isfinite(self.v_cap), self.v_cap, np.inf)
        a = np.where(np.isfinite(self.r), self.r, np.inf)
        with np.errstate(divide='ignore', invalid='ignore'):
            corto = dq < v * v / a
            t_j = np.where(corto, 2.0 * np.sqrt(dq / a), dq / v + v / a)
        t_j = np.where(np.isfinite(t_j), t_j, 0.0)
        self.duration = float(np.max(t_j, initial=0.0)) + 2.0 * self.h0
        self._llego = bool(np.all(dq < 1e-12)) and not np.any(self.v_obj)
        return self.duration

    def estado_en(self, t: float):
        """Avanza el TD hasta t (si t es posterior) y devuelve
        (q*, q*', q*'', 0, 0)."""
        if self._t is None:
            self._t = t
        dt = t - self._t
        if dt > 0.0 and not self._llego:
            n_sub = max(1, int(math.ceil(dt / self.h_int)))
            h = dt / n_sub
            libre = ~np.isfinite(self.r)          # sin tope: sigue directo
            r = np.where(libre, 1.0, np.minimum(self.r, self.r_disp))
            vmax = np.where(np.isfinite(self.v_cap), self.v_cap, np.inf)
            h0 = max(self.h0, h)
            tau = self._t
            for _ in range(n_sub):
                tau += h
                q_obj, v_obj = self._objetivo_en(tau)
                u = fhan(self.x1 - q_obj, self.x2 - v_obj, r, h0)
                self.x1 = self.x1 + h * self.x2
                self.x2 = np.clip(self.x2 + h * u, -vmax, vmax)
                self.u = u
                # q*'' sin saltos para el feedforward (constante h0)
                self.u_f += (u - self.u_f) * min(1.0, h / h0)
            q_obj, v_obj = self._objetivo_en(t)
            self.x1 = np.where(libre, q_obj, self.x1)
            self.x2 = np.where(libre, v_obj, self.x2)
            self.u_f = np.where(libre, 0.0, self.u_f)
            if not np.any(v_obj) and np.any(self.v_obj):
                # la señal dejó de llegar: el objetivo queda donde se
                # extrapoló y se llega a él como a un escalón
                self.q_final = q_obj.copy()
                self.v_obj = np.zeros_like(self.v_obj)
            if not np.any(self.v_obj) and np.all(
                    (np.abs(self.x1 - self.q_final) < 1e-7)
                    & (np.abs(self.x2) < 1e-6)):
                self.x1 = self.q_final.copy()
                self.x2[:] = 0.0
                self.u_f[:] = 0.0
                self._llego = True
        if dt > 0.0:
            self._t = t
        z = np.zeros_like(self.x1)
        return self.x1.copy(), self.x2.copy(), self.u_f.copy(), z, z
