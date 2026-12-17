"""Unit tests for park_geometry module (3-arc maneuver)."""
import math

import pytest

from parking_maneuver.park_geometry import (
    Segment,
    TriggerKind,
    build_enter_sequence,
    build_exit_sequence,
    ParkingParams,
    compute_slot_to_params,
)


def make_params(**overrides):
    defaults = dict(
        enter_R1=0.65,
        enter_R2=0.65,
        enter_R3=0.65,
        exit_R1=0.65,
        exit_R2=0.65,
        exit_R3=0.65,
        tau_servo=1.0,
        positioning_vel=0.15,
        park_vel=0.12,
        enter_x_start=1.55,
        enter_theta1_deg=49.0,
        enter_theta2_deg=10.0,
        exit_theta1_deg=49.0,
        exit_theta2_deg=10.0,
        exit_x_clear=1.50,
        pos_tol=0.03,
        yaw_tol_deg=1.0,
        straight_radius=9.0,
    )
    defaults.update(overrides)
    return ParkingParams(**defaults)


def test_enter_sequence_has_seven_segments():
    """La sequenza di entrata ha: POSITIONING, PRE_1, ARC_1, PRE_2, ARC_2, PRE_3, ARC_3."""
    segs = build_enter_sequence(make_params(), park_right=True)
    assert len(segs) == 7
    names = [s.name for s in segs]
    assert names == [
        'POSITIONING',
        'PRE_STEER_1',
        'ARC_1',
        'PRE_STEER_2',
        'ARC_2',
        'PRE_STEER_3',
        'ARC_3',
    ]


def test_enter_sequence_right_signs():
    """Per parcheggio a destra: ARC_1 e ARC_3 hanno R negativo (sterzo destra),
    ARC_2 ha R positivo (sterzo sinistra). ARC_1/ARC_2 retromarcia, ARC_3 avanti."""
    segs = build_enter_sequence(make_params(), park_right=True)
    arc_1 = next(s for s in segs if s.name == 'ARC_1')
    arc_2 = next(s for s in segs if s.name == 'ARC_2')
    arc_3 = next(s for s in segs if s.name == 'ARC_3')
    assert arc_1.radius < 0
    assert abs(abs(arc_1.radius) - 0.65) < 1e-9
    assert arc_2.radius > 0
    assert arc_3.radius < 0
    assert arc_3.radius == arc_1.radius
    assert arc_1.vel < 0
    assert arc_2.vel < 0
    assert arc_3.vel > 0   # ARC_3 va AVANTI


def test_enter_sequence_left_signs_mirrored():
    """Per parcheggio a sinistra: gli archi hanno raggi con segni scambiati."""
    segs_r = build_enter_sequence(make_params(), park_right=True)
    segs_l = build_enter_sequence(make_params(), park_right=False)
    arc_1_r = next(s for s in segs_r if s.name == 'ARC_1')
    arc_1_l = next(s for s in segs_l if s.name == 'ARC_1')
    assert arc_1_r.radius == -arc_1_l.radius


def test_arc1_trigger_is_yaw_theta1():
    """ARC_1 triggera su yaw_rel = -side*theta1."""
    segs = build_enter_sequence(make_params(enter_theta1_deg=49.0), park_right=True)
    arc_1 = next(s for s in segs if s.name == 'ARC_1')
    assert arc_1.trigger_kind == TriggerKind.YAW_REL
    expected = -math.radians(49.0)
    assert abs(arc_1.trigger_value - expected) < 1e-9


def test_arc2_trigger_is_yaw_theta2():
    """ARC_2 triggera su yaw_rel = -side*theta2."""
    segs = build_enter_sequence(make_params(enter_theta2_deg=10.0), park_right=True)
    arc_2 = next(s for s in segs if s.name == 'ARC_2')
    assert arc_2.trigger_kind == TriggerKind.YAW_REL
    expected = -math.radians(10.0)
    assert abs(arc_2.trigger_value - expected) < 1e-9


def test_arc3_trigger_is_yaw_zero():
    """ARC_3 triggera su yaw_rel = 0 (macchina allineata)."""
    segs = build_enter_sequence(make_params(), park_right=True)
    arc_3 = next(s for s in segs if s.name == 'ARC_3')
    assert arc_3.trigger_kind == TriggerKind.YAW_REL
    assert abs(arc_3.trigger_value) < 1e-9


def test_presteer_trigger_is_time():
    """Gli stati PRE_STEER_* aspettano tau_servo secondi."""
    segs = build_enter_sequence(make_params(tau_servo=1.0), park_right=True)
    pre = next(s for s in segs if s.name == 'PRE_STEER_1')
    assert pre.trigger_kind == TriggerKind.TIME_ELAPSED
    assert abs(pre.trigger_value - 1.0) < 1e-9
    assert pre.vel == 0.0
    # Il raggio del PRE_STEER_1 deve essere lo stesso di ARC_1
    arc_1 = next(s for s in segs if s.name == 'ARC_1')
    assert pre.radius == arc_1.radius


def test_positioning_uses_lanekeeping_radius():
    """POSITIONING ha use_lanekeeping_R=True."""
    segs = build_enter_sequence(make_params(), park_right=True)
    pos = next(s for s in segs if s.name == 'POSITIONING')
    assert pos.use_lanekeeping_R is True
    assert pos.vel > 0
    assert pos.trigger_kind == TriggerKind.X_LOCAL
    assert abs(pos.trigger_value - 1.55) < 1e-9


def test_exit_sequence_shape():
    """La sequenza di uscita ha 3 archi + EXIT_CLEAR."""
    segs = build_exit_sequence(make_params(), park_right=True)
    names = [s.name for s in segs]
    assert names == [
        'PRE_STEER_1',
        'ARC_OUT_1',
        'PRE_STEER_2',
        'ARC_OUT_2',
        'PRE_STEER_3',
        'ARC_OUT_3',
        'EXIT_CLEAR',
    ]


def test_exit_arc_velocities():
    """ARC_OUT_1 è in retromarcia (annulla ARC_3 avanti), ARC_OUT_2/3 sono avanti."""
    segs = build_exit_sequence(make_params(), park_right=True)
    out_1 = next(s for s in segs if s.name == 'ARC_OUT_1')
    out_2 = next(s for s in segs if s.name == 'ARC_OUT_2')
    out_3 = next(s for s in segs if s.name == 'ARC_OUT_3')
    assert out_1.vel < 0, 'ARC_OUT_1 dovrebbe essere in retromarcia'
    assert out_2.vel > 0, 'ARC_OUT_2 dovrebbe essere in avanti'
    assert out_3.vel > 0, 'ARC_OUT_3 dovrebbe essere in avanti'


def test_exit_radii_match_entry():
    """ARC_OUT_1 ha stesso raggio di ARC_3 (retromarcia annulla avanti),
    ARC_OUT_2 ha raggio opposto a ARC_2, ARC_OUT_3 ha raggio opposto a ARC_1."""
    p = make_params()
    enter = build_enter_sequence(p, park_right=True)
    exit_ = build_exit_sequence(p, park_right=True)
    arc_1 = next(s for s in enter if s.name == 'ARC_1')
    arc_2 = next(s for s in enter if s.name == 'ARC_2')
    arc_3 = next(s for s in enter if s.name == 'ARC_3')
    out_1 = next(s for s in exit_ if s.name == 'ARC_OUT_1')
    out_2 = next(s for s in exit_ if s.name == 'ARC_OUT_2')
    out_3 = next(s for s in exit_ if s.name == 'ARC_OUT_3')
    # ARC_OUT_1 (retromarcia) annulla ARC_3 (avanti) → stesso raggio
    assert out_1.radius == arc_3.radius
    # ARC_OUT_2 (avanti) esce dallo slot → raggio opposto a ARC_1
    assert out_2.radius == -arc_1.radius
    # ARC_OUT_3 (avanti) raddrizza → raggio opposto a ARC_2
    assert out_3.radius == -arc_2.radius


def test_compute_slot_to_params_consistency():
    """I parametri calcolati devono riprodurre y_target e x_target."""
    R_min = 0.65
    y_target = 0.434
    x_target = 0.450
    result = compute_slot_to_params(R_min=R_min, y_target=y_target, x_target=x_target)
    theta1 = math.radians(result['enter_theta1_deg'])
    assert abs(2 * R_min * (1 - math.cos(theta1)) - y_target) < 1e-6
    x_start = result['enter_x_start']
    assert abs(x_start - (x_target + 2 * R_min * math.sin(theta1))) < 1e-6


def test_compute_slot_to_params_reference_value():
    """R_min=0.65, y_target=0.434, theta1 ≈ 49°."""
    result = compute_slot_to_params(R_min=0.65, y_target=0.434, x_target=0.45)
    assert 48.0 <= result['enter_theta1_deg'] <= 50.0
