"""Junta mediciones que llegan por separado (un Float64 por articulación).

Reemplaza de forma nativa al nodo `arm_feedback_translator` del robot real
(/arm_feedback/jointN_deg -> /arm_feedbacks). Diferencias a propósito:

* No hay un temporizador fijo que vuelva a publicar: el paso del lazo se
  ejecuta en cuanto llega una muestra NUEVA de TODAS las articulaciones
  medidas (sin retardo extra ni muestras repetidas). Si alguna se atrasa,
  se espera como máximo `espera` segundos y se usa el último valor de las
  demás, siempre que ninguna esté vieja.
* Una articulación que no llega NUNCA se reporta como 0.0: no se ejecuta
  el paso (el cero se fijaría mal y el control vería un salto). La
  ausencia la maneja el watchdog del control con `t_mas_viejo()`.

Sin ROS: se prueba con pytest.
"""

from typing import List, Optional

import numpy as np


class SincronizadorEstado:
    """Último valor y hora de llegada de cada articulación medida."""

    HUECO = 0.1    # [s] separación entre pasos que ya se considera un corte

    def __init__(self, m: int, espera: float, edad_max: float) -> None:
        """m articulaciones; `espera` y `edad_max` en segundos."""
        self.m = int(m)
        self.espera = float(espera)
        self.edad_max = float(edad_max)
        self.valores = np.full(self.m, np.nan)
        self.t_llegada = np.full(self.m, np.nan)   # reloj monótono [s]
        self.nuevo = np.zeros(self.m, dtype=bool)
        self.t_primer_nuevo: Optional[float] = None
        # periodo medio entre pasos (para avisar si no cuadra con el lazo)
        self.periodo_medio: Optional[float] = None
        self._t_ultimo_paso: Optional[float] = None

    # ------------------------------------------------------------------
    def recibir(self, j: int, valor: float, ahora: float) -> bool:
        """Guarda la muestra de la articulación j. True si ya hay una nueva
        de todas y hay que ejecutar el paso."""
        self.valores[j] = float(valor)
        self.t_llegada[j] = ahora
        if not self.nuevo.any():
            self.t_primer_nuevo = ahora
        self.nuevo[j] = True
        return bool(self.nuevo.all())

    def vencido(self, ahora: float) -> bool:
        """True si hay alguna muestra nueva esperando más de `espera` y las
        demás articulaciones tienen un valor reciente (no viejo)."""
        if not self.nuevo.any() or self.t_primer_nuevo is None:
            return False
        if ahora - self.t_primer_nuevo < self.espera:
            return False
        return not self.faltantes(ahora)

    def tomar(self, ahora: float) -> np.ndarray:
        """Valores para el paso (copia) y marca todo como ya usado."""
        self.nuevo[:] = False
        self.t_primer_nuevo = None
        if self._t_ultimo_paso is not None:
            dt = ahora - self._t_ultimo_paso
            # un hueco (medición cortada) no es el periodo normal
            if dt <= self.HUECO:
                self.periodo_medio = dt if self.periodo_medio is None else (
                    0.95 * self.periodo_medio + 0.05 * dt)
        self._t_ultimo_paso = ahora
        return self.valores.copy()

    # ------------------------------------------------------------------
    def faltantes(self, ahora: float) -> List[int]:
        """Índices sin dato o con dato más viejo que `edad_max`."""
        edad = ahora - self.t_llegada
        malas = np.isnan(self.t_llegada) | (edad > self.edad_max)
        return [int(i) for i in np.flatnonzero(malas)]

    def nunca_llegaron(self) -> List[int]:
        """Índices de los que todavía no llega ninguna muestra."""
        return [int(i) for i in np.flatnonzero(np.isnan(self.t_llegada))]

    def t_mas_viejo(self) -> Optional[float]:
        """Llegada más antigua (para el watchdog). None si alguna articulación
        aún no ha enviado nada."""
        if np.isnan(self.t_llegada).any():
            return None
        return float(np.min(self.t_llegada))
