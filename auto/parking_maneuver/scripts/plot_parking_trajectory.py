#!/usr/bin/env python3
"""
plot_parking_trajectory.py — Visualizzatore offline della manovra di parcheggio.

Legge i parametri da config/parking_params.yaml, simula cinematicamente
la sequenza di segmenti prodotta da park_geometry.build_enter_sequence
(e build_exit_sequence), e plotta:
  - La traiettoria ideale entrata + uscita
  - I cerchi osculatori (circonferenze degli archi ARC_1/ARC_2)
  - Lo slot del parcheggio
  - I marker dei confini di segmento

Opzionalmente sovrappone i key-point misurati dal summary CSV del nodo
(parking_executioner_summary.csv, colonne: label,x_m,y_m).

Uso:
    python3 plot_parking_trajectory.py
    python3 plot_parking_trajectory.py --side left
    python3 plot_parking_trajectory.py --overlay ../parking_executioner_summary.csv
    python3 plot_parking_trajectory.py --no-exit --save trajectory.png

Dipendenze: matplotlib, pyyaml.
"""
import argparse
import csv
import math
import os
import sys
from typing import List, Tuple

import matplotlib.pyplot as plt
import matplotlib.patches as patches
import yaml

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(_HERE, '..')))

from parking_maneuver.park_geometry import (  # noqa: E402
    Segment,
    TriggerKind,
    ParkingParams,
    build_enter_sequence,
    build_exit_sequence,
)

# ── Misure fisiche del parcheggio (solo per visualizzazione) ─────────────
# Se cambi auto/parcheggio, aggiorna questi valori.
SLOT_LENGTH   = 0.70    # [m] lunghezza slot tra Line1 e Line2
SLOT_WIDTH    = 0.35    # [m] larghezza slot (perpendicolare alla corsia)
LANE_Y_OFFSET = 0.35   # [m] distanza laterale centro corsia ↔ centro slot
CAR_LENGTH    = 0.38    # [m]
CAR_WIDTH     = 0.20    # [m]
# ──────────────────────────────────────────────────────────────────────────

DT = 0.01  # [s] step di integrazione cinematica
MAX_STEPS = 200_000  # safety cap per segmento
STRAIGHT_THRESHOLD = 9.0  # |R| >= questo → segmento considerato rettilineo


def load_params(yaml_path: str, side: str = 'right') -> ParkingParams:
    """Carica i parametri per il lato specificato ('right' o 'left')."""
    with open(yaml_path) as f:
        doc = yaml.safe_load(f)
    p = doc['parking_executioner']['ros__parameters']
    return ParkingParams(
        enter_R1         = p[f'enter_{side}_R1'],
        enter_R2         = p[f'enter_{side}_R2'],
        enter_R3         = p[f'enter_{side}_R3'],
        exit_R1          = p[f'exit_{side}_R1'],
        exit_R2          = p[f'exit_{side}_R2'],
        exit_R3          = p[f'exit_{side}_R3'],
        tau_servo        = p['tau_servo'],
        positioning_vel  = p['positioning_vel'],
        park_vel         = p['park_vel'],
        enter_x_start    = p[f'enter_{side}_x_start'],
        enter_theta1_deg = p[f'enter_{side}_theta1_deg'],
        enter_theta2_deg = p[f'enter_{side}_theta2_deg'],
        exit_theta1_deg  = p[f'exit_{side}_theta1_deg'],
        exit_theta2_deg  = p[f'exit_{side}_theta2_deg'],
        exit_x_clear     = p[f'exit_{side}_x_clear'],
        pos_tol          = p['pos_tol'],
        yaw_tol_deg      = p['yaw_tol_deg'],
    )


def _trigger_met(seg: Segment, x: float, yaw: float, t_seg: float) -> bool:
    """Replica la logica di _segment_trigger_reached dell'executioner.

    Nota sul frame: nel nodo reale `yaw_rel = yaw_0 - yaw_hw`, dove yaw_hw
    ha convenzione hardware (positivo = destra). In questa simulazione
    partiamo da yaw = 0 nel frame math (positivo = CCW), quindi per
    confrontare con i target di yaw_rel dei segmenti dobbiamo negare:
    `yaw_rel_sim = -yaw`.
    """
    yaw_rel_sim = -yaw
    kind = seg.trigger_kind
    if kind == TriggerKind.X_LOCAL:
        return x >= seg.trigger_value
    if kind == TriggerKind.YAW_REL:
        yaw_tol = math.radians(0.5)
        return abs(yaw_rel_sim - seg.trigger_value) <= yaw_tol
    if kind == TriggerKind.TIME_ELAPSED:
        return t_seg >= seg.trigger_value
    return False


def simulate_sequence(segments: List[Segment],
                      start_state: Tuple[float, float, float],
                      params: ParkingParams) -> Tuple[list, Tuple[float, float, float]]:
    """Simula cinematicamente la sequenza. Ritorna (lista_segmenti, final_state).

    Ogni elemento della lista ha:
      {'name': str, 'segment': Segment,
       'start': (x, y, yaw), 'final': (x, y, yaw),
       'path': [(x, y), ...]}
    """
    x, y, yaw = start_state
    results = []
    for seg in segments:
        x_start, y_start, yaw_start = x, y, yaw
        path = [(x, y)]
        t_seg = 0.0

        terminated = False
        for _ in range(MAX_STEPS):
            if _trigger_met(seg, x, yaw, t_seg):
                terminated = True
                break

            vel = seg.vel

            if vel == 0.0:
                t_seg += DT
                continue

            # Raggio effettivo: POSITIONING usa lanekeeping (qui trattato dritto)
            R = params.straight_radius if seg.use_lanekeeping_R else seg.radius
            if abs(R) >= STRAIGHT_THRESHOLD:
                dyaw = 0.0
            else:
                dyaw = (vel / R) * DT

            dx = vel * math.cos(yaw) * DT
            dy = vel * math.sin(yaw) * DT
            x += dx
            y += dy
            yaw += dyaw
            t_seg += DT
            path.append((x, y))

        if not terminated:
            print(f'[WARN] segmento {seg.name} non ha raggiunto il trigger '
                  f'dopo {MAX_STEPS} step', file=sys.stderr)

        results.append({
            'name': seg.name,
            'segment': seg,
            'start': (x_start, y_start, yaw_start),
            'final': (x, y, yaw),
            'path': path,
        })
    return results, (x, y, yaw)


def draw_slot(ax, park_right: bool):
    """Disegna slot, Line1/Line2 e asse corsia.

    Convenzione frame: +x lungo corsia, +y = CCW (matematico).
    Per parcheggio DESTRO la simulazione produce y < 0 (car ruota CW),
    quindi lo slot va plottato a y negativo. Per sinistro, y positivo.
    """
    y_slot_center = -LANE_Y_OFFSET if park_right else +LANE_Y_OFFSET
    rect = patches.Rectangle(
        (0.0, y_slot_center - SLOT_WIDTH / 2),
        SLOT_LENGTH,
        SLOT_WIDTH,
        linewidth=1.5, edgecolor='#555',
        facecolor='#eaeaea', label='slot',
    )
    ax.add_patch(rect)
    ax.axvline(0.0,          color='#888', linestyle='--', linewidth=1)
    ax.axvline(SLOT_LENGTH,  color='#888', linestyle='--', linewidth=1)
    ax.axhline(0.0,          color='#ccc', linestyle=':',  linewidth=1)
    ax.text(0.0,         y_slot_center + SLOT_WIDTH/2 + 0.02, 'Line1',
            fontsize=8, color='#555', ha='center')
    ax.text(SLOT_LENGTH, y_slot_center + SLOT_WIDTH/2 + 0.02, 'Line2',
            fontsize=8, color='#555', ha='center')


def draw_sequence(ax, seq_results, color, label_prefix):
    first = True
    for entry in seq_results:
        path = entry['path']
        if len(path) < 2:
            continue
        xs = [p[0] for p in path]
        ys = [p[1] for p in path]
        ax.plot(xs, ys, color=color, linewidth=2.0,
                label=label_prefix if first else None)
        first = False
        xf, yf, _ = entry['final']
        ax.plot(xf, yf, 'o', color=color, markersize=4)
        ax.annotate(
            entry['name'], (xf, yf),
            textcoords='offset points', xytext=(5, 5),
            fontsize=7, color=color, alpha=0.85,
        )


def draw_arc_circles(ax, seq_results, color):
    """Disegna il cerchio osculatore (circonferenza completa) per ogni arco.

    ICR di un Ackermann con raggio R (signed, R > 0 = ICR a sinistra del car):
      cx = x0 - R*sin(yaw0)
      cy = y0 + R*cos(yaw0)
    """
    for entry in seq_results:
        seg: Segment = entry['segment']
        if not seg.name.startswith('ARC'):
            continue
        x0, y0, yaw0 = entry['start']
        R = seg.radius
        if abs(R) >= STRAIGHT_THRESHOLD:
            continue
        cx = x0 - R * math.sin(yaw0)
        cy = y0 + R * math.cos(yaw0)
        circ = patches.Circle(
            (cx, cy), abs(R),
            edgecolor=color, facecolor='none',
            linestyle='--', linewidth=0.9, alpha=0.35,
        )
        ax.add_patch(circ)
        ax.plot(cx, cy, 'x', color=color, markersize=6, alpha=0.5)


def load_overlay_csv(path: str):
    xs, ys, labels = [], [], []
    with open(path) as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                x = float(row.get('x_m', row.get('x', 'nan')))
                y = float(row.get('y_m', row.get('y', 'nan')))
                lbl = row.get('label', '') or ''
                if math.isnan(x) or math.isnan(y):
                    continue
                xs.append(x)
                ys.append(y)
                labels.append(lbl)
            except (ValueError, TypeError):
                continue
    return xs, ys, labels


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument('--config', default=None,
                        help='Path a parking_params.yaml (default: config/ del package)')
    parser.add_argument('--side', choices=['right', 'left'], default='right')
    parser.add_argument('--no-exit', action='store_true',
                        help='Plotta solo la sequenza di entrata')
    parser.add_argument('--overlay', default=None,
                        help='CSV con colonne label,x_m,y_m da sovrapporre')
    parser.add_argument('--save', default=None,
                        help='Salva la figura al path indicato invece di show()')
    args = parser.parse_args()

    config_path = args.config or os.path.normpath(
        os.path.join(_HERE, '..', 'config', 'parking_params.yaml'))
    if not os.path.isfile(config_path):
        print(f'ERRORE: config non trovato: {config_path}', file=sys.stderr)
        sys.exit(1)

    park_right = (args.side == 'right')
    params = load_params(config_path, side=args.side)

    print(f'[SIM] Carico {config_path}')
    print(f'[SIM] Parametri: R1={params.enter_R1:.3f} R2={params.enter_R2:.3f} '
          f'R3={params.enter_R3:.3f}  '
          f'theta1={params.enter_theta1_deg:.2f}°  '
          f'theta2={params.enter_theta2_deg:.2f}°  '
          f'x_start={params.enter_x_start:.3f}')

    enter_segs = build_enter_sequence(params, park_right=park_right)
    enter_results, enter_final = simulate_sequence(
        enter_segs, (0.0, 0.0, 0.0), params)

    print(f'[SIM] Entrata: pos finale x={enter_final[0]:.3f}m '
          f'y={enter_final[1]:.3f}m '
          f'yaw={math.degrees(enter_final[2]):+.2f}°')

    exit_results = []
    if not args.no_exit:
        exit_segs = build_exit_sequence(params, park_right=park_right)
        exit_results, exit_final = simulate_sequence(exit_segs, enter_final, params)
        print(f'[SIM] Uscita: pos finale x={exit_final[0]:.3f}m '
              f'y={exit_final[1]:.3f}m '
              f'yaw={math.degrees(exit_final[2]):+.2f}°')

    # ── Plot ─────────────────────────────────────────────────
    fig, ax = plt.subplots(figsize=(11, 7))
    draw_slot(ax, park_right)
    draw_arc_circles(ax, enter_results, color='#1f77b4')
    draw_sequence(ax, enter_results, color='#1f77b4', label_prefix='Entrata (ideale)')
    if exit_results:
        draw_arc_circles(ax, exit_results, color='#d62728')
        draw_sequence(ax, exit_results, color='#d62728', label_prefix='Uscita (ideale)')

    if args.overlay:
        if os.path.isfile(args.overlay):
            xs, ys, labels = load_overlay_csv(args.overlay)
            if xs:
                ax.plot(xs, ys, 'k^', markersize=8,
                        label=f'Misurato ({os.path.basename(args.overlay)})', zorder=10)
                for x, y, lbl in zip(xs, ys, labels):
                    if lbl:
                        ax.annotate(lbl, (x, y),
                                    textcoords='offset points', xytext=(6, -10),
                                    fontsize=7, color='black')
            else:
                print(f'[WARN] overlay vuoto: {args.overlay}', file=sys.stderr)
        else:
            print(f'[WARN] overlay non trovato: {args.overlay}', file=sys.stderr)

    ax.plot(0.0, 0.0, 's', color='green', markersize=10, label='Start')

    ax.set_xlabel('x locale [m]   (Line1 = 0)')
    ax.set_ylabel('y locale [m]')
    ax.set_title(
        f'Manovra parcheggio {args.side.upper()}   '
        f'R1/R2/R3={params.enter_R1:.2f}/{params.enter_R2:.2f}/{params.enter_R3:.2f}m   '
        f'θ1={params.enter_theta1_deg:.1f}°   '
        f'θ2={params.enter_theta2_deg:.1f}°   '
        f'x_start={params.enter_x_start:.2f}m'
    )
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='upper right', fontsize=8)

    if args.save:
        fig.savefig(args.save, dpi=120, bbox_inches='tight')
        print(f'[SIM] Salvato: {args.save}')
    else:
        plt.show()


if __name__ == '__main__':
    main()
