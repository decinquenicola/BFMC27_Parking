"""
park_geometry.py — Funzioni pure per costruire le sequenze di segmenti
della manovra di parcheggio a 3 archi + stati di pre-sterzata.

Nessuna dipendenza da rclpy: solo dataclass, enum e math. Testabile con
pytest senza ROS2.

Design: vedi `docs/arc_based_parking_redesign.md`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum, auto
from typing import List


class TriggerKind(Enum):
    """Tipo di trigger che fa passare al segmento successivo."""
    X_LOCAL      = auto()  # finché car_x_local non raggiunge il target
    YAW_REL      = auto()  # finché yaw_rel non raggiunge il target (segno conta)
    TIME_ELAPSED = auto()  # tot secondi dall'ingresso in questo segmento


@dataclass
class Segment:
    """Descrittore di un segmento della manovra.

    - `vel`: velocità con segno (m/s). Positiva = avanti, negativa = indietro, 0 = fermo.
    - `radius`: raggio di curvatura con segno (m). Convenzione hardware:
        R > 0 = sterzo sinistra, R < 0 = sterzo destra, |R| grande (>= 9) = dritto.
    - `use_lanekeeping_R`: se True, al runtime il raggio viene preso da
        /lanekeeping/cmd_vel invece che dal campo `radius` (usato in POSITIONING).
    - `trigger_kind`, `trigger_value`: condizione di uscita dal segmento.
    """
    name: str
    vel: float
    radius: float
    trigger_kind: TriggerKind
    trigger_value: float
    use_lanekeeping_R: bool = False


@dataclass
class ParkingParams:
    """Parametri statici della manovra, letti dal YAML.

    I campi enter_* e exit_* sono già selezionati per il lato (destra/sinistra)
    dall'executioner prima di costruire le sequenze.

    Raggi per-arco (positivi, magnitudine): il segno per il lato lo applica
    `_side_sign()` quando si costruisce la sequenza.
    """
    enter_R1: float
    enter_R2: float
    enter_R3: float
    exit_R1: float
    exit_R2: float
    exit_R3: float
    tau_servo: float
    positioning_vel: float
    park_vel: float
    enter_x_start: float
    enter_theta1_deg: float     # yaw massimo a fine ARC_1
    enter_theta2_deg: float     # yaw residuo alla transizione ARC_2 → ARC_3
    exit_theta1_deg: float
    exit_theta2_deg: float
    exit_x_clear: float
    pos_tol: float
    yaw_tol_deg: float
    straight_radius: float = 9.0  # raggio "dritto" (>= ~9 = basso livello va dritto)


def _side_sign(park_right: bool) -> float:
    """Segno da applicare ai raggi per ottenere la manovra speculare.

    Convenzione hardware: R < 0 = sterzo destra. Per parcheggio a destra,
    il primo arco deve sterzare a destra → R < 0. Per parcheggio a sinistra
    flippiamo tutti i segni.
    """
    return +1.0 if park_right else -1.0


def build_enter_sequence(p: ParkingParams, park_right: bool) -> List[Segment]:
    """Sequenza di entrata nel parcheggio (3 archi).

    Ordine:
      1. POSITIONING — avanti fino a x_local = enter_x_start (raggio da lanekeeping).
      2. PRE_STEER_1 — fermo, raggio al valore di ARC_1, per tau_servo secondi.
      3. ARC_1       — retromarcia, R = -side*R_min, fino a yaw_rel = -side*theta1.
      4. PRE_STEER_2 — fermo, raggio al valore di ARC_2, per tau_servo secondi.
      5. ARC_2       — retromarcia, R = +side*R_min, fino a yaw_rel = -side*theta2.
      6. PRE_STEER_3 — fermo, raggio al valore di ARC_3, per tau_servo secondi.
      7. ARC_3       — AVANTI, R = -side*R_min, fino a yaw_rel = 0.
                       (avanti perche' in retromarcia con questo raggio yaw_rel
                        si allontanerebbe da 0; in avanti omega ha segno opposto
                        e yaw_rel converge verso 0).
    """
    side = _side_sign(park_right)
    theta1 = math.radians(p.enter_theta1_deg)
    theta2 = math.radians(p.enter_theta2_deg)

    arc_1_radius = -side * p.enter_R1
    arc_2_radius = +side * p.enter_R2
    arc_3_radius = -side * p.enter_R3   # stessa direzione di ARC_1

    arc_1_yaw_target = -side * theta1
    arc_2_yaw_target = -side * theta2
    arc_3_yaw_target = 0.0            # torna parallelo alla corsia

    return [
        Segment(
            name='POSITIONING',
            vel=p.positioning_vel,
            radius=p.straight_radius,
            trigger_kind=TriggerKind.X_LOCAL,
            trigger_value=p.enter_x_start,
            use_lanekeeping_R=True,
        ),
        Segment(
            name='PRE_STEER_1',
            vel=0.0,
            radius=arc_1_radius,
            trigger_kind=TriggerKind.TIME_ELAPSED,
            trigger_value=p.tau_servo,
        ),
        Segment(
            name='ARC_1',
            vel=-p.park_vel,
            radius=arc_1_radius,
            trigger_kind=TriggerKind.YAW_REL,
            trigger_value=arc_1_yaw_target,
        ),
        Segment(
            name='PRE_STEER_2',
            vel=0.0,
            radius=arc_2_radius,
            trigger_kind=TriggerKind.TIME_ELAPSED,
            trigger_value=p.tau_servo,
        ),
        Segment(
            name='ARC_2',
            vel=-p.park_vel,
            radius=arc_2_radius,
            trigger_kind=TriggerKind.YAW_REL,
            trigger_value=arc_2_yaw_target,
        ),
        Segment(
            name='PRE_STEER_3',
            vel=0.0,
            radius=arc_3_radius,
            trigger_kind=TriggerKind.TIME_ELAPSED,
            trigger_value=p.tau_servo,
        ),
        Segment(
            name='ARC_3',
            vel=+p.park_vel,    # AVANTI (non retromarcia)
            radius=arc_3_radius,
            trigger_kind=TriggerKind.YAW_REL,
            trigger_value=arc_3_yaw_target,
        ),
    ]


def build_exit_sequence(p: ParkingParams, park_right: bool) -> List[Segment]:
    """Sequenza di uscita dal parcheggio (3 archi).

    Ordine:
      1. PRE_STEER_1  — fermo, servo al raggio di ARC_OUT_1, per tau_servo secondi.
      2. ARC_OUT_1    — RETROMARCIA, annulla ARC_3 dell'entrata (che era avanti):
                        R = -side*R_min, yaw_rel → -side*theta2.
      3. PRE_STEER_2  — fermo, servo al raggio di ARC_OUT_2, per tau_servo secondi.
      4. ARC_OUT_2    — AVANTI, sterzo verso la corsia:
                        R = +side*R_min, yaw_rel → -side*theta1.
      5. PRE_STEER_3  — fermo, servo al raggio di ARC_OUT_3, per tau_servo secondi.
      6. ARC_OUT_3    — AVANTI, raddrizza:
                        R = -side*R_min, yaw_rel → 0.
      7. EXIT_CLEAR   — avanti dritto fino a car_x >= exit_x_clear.
    """
    side = _side_sign(park_right)
    theta1 = math.radians(p.exit_theta1_deg)
    theta2 = math.radians(p.exit_theta2_deg)

    # ARC_OUT_1: retromarcia, annulla ARC_3 (che era avanti con sterzo verso slot)
    arc_out_1_radius = -side * p.exit_R1
    # ARC_OUT_2: avanti, sterzo verso la corsia (steer opposto a ARC_1 entry)
    arc_out_2_radius = +side * p.exit_R2
    # ARC_OUT_3: avanti, raddrizza (steer opposto a ARC_2 entry)
    arc_out_3_radius = -side * p.exit_R3

    arc_out_1_yaw_target = -side * theta2
    arc_out_2_yaw_target = -side * theta1
    arc_out_3_yaw_target = 0.0

    return [
        Segment(
            name='PRE_STEER_1',
            vel=0.0,
            radius=arc_out_1_radius,
            trigger_kind=TriggerKind.TIME_ELAPSED,
            trigger_value=p.tau_servo,
        ),
        Segment(
            name='ARC_OUT_1',
            vel=-p.park_vel,         # RETROMARCIA
            radius=arc_out_1_radius,
            trigger_kind=TriggerKind.YAW_REL,
            trigger_value=arc_out_1_yaw_target,
        ),
        Segment(
            name='PRE_STEER_2',
            vel=0.0,
            radius=arc_out_2_radius,
            trigger_kind=TriggerKind.TIME_ELAPSED,
            trigger_value=p.tau_servo,
        ),
        Segment(
            name='ARC_OUT_2',
            vel=+p.park_vel,         # AVANTI
            radius=arc_out_2_radius,
            trigger_kind=TriggerKind.YAW_REL,
            trigger_value=arc_out_2_yaw_target,
        ),
        Segment(
            name='PRE_STEER_3',
            vel=0.0,
            radius=arc_out_3_radius,
            trigger_kind=TriggerKind.TIME_ELAPSED,
            trigger_value=p.tau_servo,
        ),
        Segment(
            name='ARC_OUT_3',
            vel=+p.park_vel,         # AVANTI
            radius=arc_out_3_radius,
            trigger_kind=TriggerKind.YAW_REL,
            trigger_value=arc_out_3_yaw_target,
        ),
        Segment(
            name='EXIT_CLEAR',
            vel=p.positioning_vel,
            radius=p.straight_radius,
            trigger_kind=TriggerKind.X_LOCAL,
            trigger_value=p.exit_x_clear,
        ),
    ]


def compute_slot_to_params(R_min: float, y_target: float, x_target: float) -> dict:
    """Data la geometria dello slot (y offset laterale e x centro longitudinale),
    calcola i parametri che vanno copiati nel YAML (per manovra a 2 archi).

    Formule (vedi redesign doc § 3.6):
        theta1 = arccos(1 - y_target / (2 * R_min))
        x_start = x_target + 2 * R_min * sin(theta1)

    Raises:
        ValueError se y_target > 2*R_min (slot irraggiungibile con R_min dato).
    """
    if y_target > 2 * R_min:
        raise ValueError(
            f'y_target ({y_target:.3f}) > 2*R_min ({2*R_min:.3f}): '
            f'lo slot è troppo lontano lateralmente per R_min. Serve un R più piccolo.'
        )
    theta1 = math.acos(1.0 - y_target / (2.0 * R_min))
    x_start = x_target + 2.0 * R_min * math.sin(theta1)
    return {
        'enter_theta1_deg': math.degrees(theta1),
        'enter_x_start': x_start,
    }
