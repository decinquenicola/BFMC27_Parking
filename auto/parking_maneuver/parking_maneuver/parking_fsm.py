"""
parking_fsm.py — Clean ROS2 parking FSM node (mapping-only phase).

FSM: IDLE → MAPPING → MAPPING_DONE

All detection logic is inline (no external modules).
Stops at the first free slot, writes diagnostics CSV, keeps decision locked.
"""

import csv
import math
import os
from collections import deque
from enum import Enum, auto
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String, Float64, Bool
from sensor_msgs.msg import LaserScan, Image
import numpy as np
import cv2
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import Twist
from custom_msgs.msg import MotionControl, ParkingInput


# ── Debug flag ────────────────────────────────────────────────────────────────
LOG_YAW = False   # True = stampa lo yaw a schermo ogni ciclo odometria (solo quando attivo)
# ──────────────────────────────────────────────────────────────────────────────


class State(Enum):
    IDLE = auto()
    MAPPING = auto()
    MAPPING_DONE = auto()


class ParkingFSM(Node):
    def __init__(self):
        super().__init__('parking_fsm')

        # ── Parameters ────────────────────────────────────────
        self.declare_parameter('grid_lane_half_m', 0.18)
        self.declare_parameter('grid_slot_depth_m', 0.36)
        self.declare_parameter('grid_max_age_s', 1.0)
        self.declare_parameter('grid_boundary_margin_m', 0.02)
        self.declare_parameter('grid_min_free_fraction', 0.60)
        # x0/x1 sono in _fwd_dist (vx integrata * 0.974), la griglia e' nella posa odom non corretta:
        # sulle bag del 16/12 spostamento_odom / _fwd_dist = 1.023-1.029 -> 1/0.974
        self.declare_parameter('grid_fwd_to_odom', 1.0 / 0.974)
        # valutazione a fine zona con lo slot non ancora superato: frazione libera richiesta (prima 1.0)
        self.declare_parameter('grid_end_min_free_fraction', 0.80)
        self._grid = None
        self._grid_start_ns = None
        self._mapping_origin = None
        self._odom_pose = None
        self.create_subscription(OccupancyGrid, '/grid/obstacles', self._cb_grid, 10)
        self.declare_parameter('mapping_vel', 0.15)
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('odom_timeout_sec', 1.0)
        self.declare_parameter('lidar_offset_x', 0.32)
        self.declare_parameter('nose_offset_x', 0.355)
        self.declare_parameter('obstacle_threshold', 0.45)
        self.declare_parameter('no_line_debounce', 10)
        self.declare_parameter('min_line_spacing', 0.50)
        self.declare_parameter('obstacle_start_confirmations', 4)
        self.declare_parameter('obstacle_end_confirmations', 4)
        self.declare_parameter('n_slot_pairs', 3)
        self.declare_parameter('slot_length_m', 0.70)
        self.declare_parameter('extra_mapping_dist_m', 1.0)
        self.declare_parameter('max_mapping_dist_m', 4.0)
        # Fine zona parcheggi da maschera BEV: tratteggio (zona) -> linee continue (carreggiata)
        self.declare_parameter('zone_end_enable', True)
        self.declare_parameter('zone_end_dash_on', 8.0)    # trattini/frame medi per dire "sono nella zona"
        self.declare_parameter('zone_end_dash_off', 3.0)   # sotto questa media: linee continue
        self.declare_parameter('zone_end_window_s', 1.0)   # media mobile
        self.declare_parameter('zone_end_dist_m', 0.30)    # metri percorsi con linee continue prima di uscire

        self.mapping_vel = self.get_parameter('mapping_vel').value
        self.control_rate_hz = self.get_parameter('control_rate_hz').value
        self.odom_timeout_sec = self.get_parameter('odom_timeout_sec').value
        self.lidar_offset_x = self.get_parameter('lidar_offset_x').value
        self.nose_offset_x = self.get_parameter('nose_offset_x').value
        self.obstacle_threshold = self.get_parameter('obstacle_threshold').value
        self.no_line_debounce = self.get_parameter('no_line_debounce').value
        self.min_line_spacing = self.get_parameter('min_line_spacing').value
        self.obs_start_conf = self.get_parameter('obstacle_start_confirmations').value
        self.obs_end_conf = self.get_parameter('obstacle_end_confirmations').value
        self.n_slot_pairs = self.get_parameter('n_slot_pairs').value
        self.slot_length_m = self.get_parameter('slot_length_m').value
        self.extra_mapping_dist_m = self.get_parameter('extra_mapping_dist_m').value
        self.max_mapping_dist_m = self.get_parameter('max_mapping_dist_m').value
        self.zone_end_enable = self.get_parameter('zone_end_enable').value
        self.zone_end_dash_on = self.get_parameter('zone_end_dash_on').value
        self.zone_end_dash_off = self.get_parameter('zone_end_dash_off').value
        self.zone_end_window_s = self.get_parameter('zone_end_window_s').value
        self.zone_end_dist_m = self.get_parameter('zone_end_dist_m').value
        self._dash_hist = deque()          # (t, trattini) nella finestra
        self._zone_armed = False           # visto il tratteggio della zona
        self._solid_since_fwd = None       # fwd_dist a cui le linee sono tornate continue

        # ── FSM state ─────────────────────────────────────────
        self.state = State.IDLE

        # ── Odometry ──────────────────────────────────────────
        self.last_odom_time = None
        self._fwd_dist = 0.0

        # Raggio dal lane keeping (/lanekeeping/cmd_vel) — la velocità in MAPPING resta mapping_vel
        self.lanekeeping_radius = 9.0

        # ── Line detection state ──────────────────────────────
        self._in_line = False
        self._no_line_count = self.no_line_debounce  # ready to detect first line immediately
        self._last_registered_line_x = -float('inf')
        self.lines: List[float] = []

        # ── Obstacle detection state ──────────────────────────
        # Right side
        self._in_obs_r = False
        self._obs_start_r = 0.0
        self._det_r = 0
        self._clr_r = 0
        self._cand_r: Optional[float] = None   # pos at first detection (start)
        self._cand_end_r: Optional[float] = None  # pos at first clear (end)
        self.obstacles_r: List[Tuple[float, float]] = []

        # Left side
        self._in_obs_l = False
        self._obs_start_l = 0.0
        self._det_l = 0
        self._clr_l = 0
        self._cand_l: Optional[float] = None   # pos at first detection (start)
        self._cand_end_l: Optional[float] = None  # pos at first clear (end)
        self.obstacles_l: List[Tuple[float, float]] = []

        # ── Slot evaluation ───────────────────────────────────
        self._pending_slot: Optional[Tuple[float, float]] = None
        self._waiting_past_slot = False
        self._slots_evaluated = 0

        # ── Dynamic mapping distance limit ────────────────────
        # Calcolato al rilevamento della PRIMA linea:
        #   first_line_x + n_slot_pairs * slot_length_m + extra_mapping_dist_m
        # Finché è None → si usa max_mapping_dist_m come fallback statico
        # (caso "camera muta / nessuna linea mai vista").
        self._mapping_dist_limit: Optional[float] = None

        # ── CSV rows ──────────────────────────────────────────
        self._csv_rows: List[Tuple[str, str, str]] = []

        # ── Subscribers ───────────────────────────────────────
        self.create_subscription(
            String, '/current_state', self._cb_state, 10)
        self.create_subscription(
            Odometry, '/odometry/filtered', self._cb_odom, 10)
        self.create_subscription(
            LaserScan, '/scan', self._cb_scan, 10)
        self.create_subscription(
            Float64, '/horizontal_line_dist', self._cb_horizontal, 10)
        self.create_subscription(
            Image, '/mask_frame_topic', self._cb_mask,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.VOLATILE))
        self.create_subscription(
            Twist, '/lanekeeping/cmd_vel', self._cb_lanekeeping,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.VOLATILE))

        # ── Publishers ────────────────────────────────────────
        self.pub_mc = self.create_publisher(
            MotionControl, '/parking_motion_control', 10)
        self.pub_sub_state = self.create_publisher(
            String, '/parking_sub_state', 10)
        self.pub_lock = self.create_publisher(
            String, '/lock_decision', 10)
        self.pub_unlock = self.create_publisher(
            Bool, '/unlock_decision', 10)
        self.pub_parking_input = self.create_publisher(
            ParkingInput, '/parking_input', 10)

        # ── Control loop ──────────────────────────────────────
        period = 1.0 / self.control_rate_hz
        self.create_timer(period, self._control_loop)

        self.get_logger().info('ParkingFSM initialized (mapping-only)')

    # ══════════════════════════════════════════════════════════
    # HELPERS
    # ══════════════════════════════════════════════════════════

    def _transition(self, new: State):
        old = self.state
        self.state = new
        self.get_logger().info(f'[FSM] {old.name} -> {new.name}')
        self.pub_sub_state.publish(String(data=new.name))

    def _publish_cmd(self, vel: float, radius: float):
        msg = MotionControl()
        msg.vel = float(vel)
        msg.radius = float(radius)
        self.pub_mc.publish(msg)

    def _forward_dist(self) -> float:
        """Forward distance traveled since MAPPING start (integrated vx*dt)."""
        return self._fwd_dist

    def _sensor_forward(self, offset: float) -> float:
        """Forward distance of a sensor (nose/lidar) from reference."""
        return self._forward_dist() + offset

    def _abort_mapping(self, reason: str):
        """Termina la mappatura senza slot trovato: handoff a lane_keeping.

        Usato sia quando si esaurisce n_slot_pairs senza trovare nessuno slot
        libero, sia quando si supera il limite di distanza in mapping.

        NON pubblica vel=0: vogliamo un rientro morbido in lane_keeping, non
        un freno. La sequenza è:
          1) unlock della decisione → la state_machine principale, libera dal
             lock "parking", routerà su lane_keeping
          2) il nodo lane_keeping inizia a pubblicare il suo motion_control
          3) parking_fsm passa in IDLE e smette di pubblicare su
             /parking_motion_control (il control_loop fa return immediato)
        Senza vel=0 di mezzo, il MUX commuta senza scossoni.
        """
        self.get_logger().warn(f'[ABORT] {reason} → unlock + handoff a lane_keeping')
        total_fwd = self._forward_dist()
        self._csv_rows.append((
            'TOTAL', f'{total_fwd:.4f}', f'forward_dist_m,abort={reason}'))
        self._write_csv()
        self.pub_unlock.publish(Bool(data=True))
        self._transition(State.IDLE)

    # ══════════════════════════════════════════════════════════
    # ROS CALLBACKS
    # ══════════════════════════════════════════════════════════

    def _cb_state(self, msg: String):
        if msg.data == 'parking' and self.state == State.IDLE:
            self.get_logger().info('Parking activated — starting MAPPING')
            # Lock decision
            self.pub_lock.publish(String(data='parking'))
            # Reset mapping data
            self._reset_mapping()
            self._transition(State.MAPPING)

        elif msg.data != 'parking' and self.state != State.IDLE:
            self.get_logger().info(
                f'State changed to {msg.data}, resetting to IDLE')
            self._publish_cmd(0.0, 9.0)
            self.pub_unlock.publish(Bool(data=True))
            self.state = State.IDLE
            self.pub_sub_state.publish(String(data='IDLE'))

    def _cb_odom(self, msg: Odometry):
        now = self.get_clock().now()
        if self.state == State.MAPPING and self.last_odom_time is not None:
            dt = (now - self.last_odom_time).nanoseconds / 1e9
            vx = msg.twist.twist.linear.x
            self._fwd_dist += vx * dt * 0.974
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self._odom_pose = (p.x, p.y, yaw) if msg.header.frame_id == 'odom' else None
        self.last_odom_time = now

        if LOG_YAW and self.state != State.IDLE:
            q = msg.pose.pose.orientation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw_deg = math.degrees(math.atan2(siny, cosy))
            self.get_logger().info(f'[FSM] yaw={yaw_deg:.2f}°', throttle_duration_sec=0.5)

    def _cb_scan(self, msg: LaserScan):
        if self.state != State.MAPPING:
            return
        self._process_scan(msg.ranges, msg.angle_min, msg.angle_increment)

    def _cb_horizontal(self, msg: Float64):
        if self.state != State.MAPPING:
            return
        self._process_horizontal_line(msg.data)

    @staticmethod
    def _count_dashes(mask) -> int:
        """Trattini nella maschera BEV: segmenti quasi verticali corti (5-40 px). Carreggiata con linee
        continue ~0-3, zona parcheggi tratteggiata ~10-20 (bag 10/12 run07, run08)."""
        b = (mask > 127).astype(np.uint8)
        b = cv2.morphologyEx(b, cv2.MORPH_OPEN, np.ones((5, 1), np.uint8))   # via le linee orizzontali degli stalli
        _, _, st, _ = cv2.connectedComponentsWithStats(b, 8)
        h, a = st[1:, 3], st[1:, 4]
        return int(((h >= 5) & (h < 40) & (a >= 12)).sum())

    def _cb_mask(self, msg: Image):
        if self.state != State.MAPPING or not self.zone_end_enable:
            return
        mask = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
        t = self.get_clock().now().nanoseconds * 1e-9
        self._dash_hist.append((t, self._count_dashes(mask)))
        while self._dash_hist and self._dash_hist[0][0] < t - self.zone_end_window_s:
            self._dash_hist.popleft()
        mean = sum(d for _, d in self._dash_hist) / len(self._dash_hist)
        if mean >= self.zone_end_dash_on:
            if not self._zone_armed:
                self.get_logger().info(f'[ZONA] tratteggio rilevato (media {mean:.1f}): fine zona armata')
            self._zone_armed = True
            self._solid_since_fwd = None
        elif self._zone_armed and mean <= self.zone_end_dash_off:
            if self._solid_since_fwd is None:
                self._solid_since_fwd = self._fwd_dist
                self.get_logger().info(f'[ZONA] linee continue (media {mean:.1f}) a fwd={self._fwd_dist:.2f}m')
        else:
            self._solid_since_fwd = None

    def _cb_lanekeeping(self, msg: Twist):
        """Lane keeping dalla visione: angular.z è già il raggio di curvatura [m].
        La velocità di mapping resta `mapping_vel` da YAML."""
        self.lanekeeping_radius = msg.angular.z

    # ══════════════════════════════════════════════════════════
    # CONTROL LOOP
    # ══════════════════════════════════════════════════════════

    def _control_loop(self):
        if self.state == State.IDLE:
            return

        if self.state == State.MAPPING_DONE:
            return  # executioner ha preso il controllo, non pubblicare nulla

        # MAPPING
        # Odom timeout check
        if self.last_odom_time is not None:
            elapsed = (self.get_clock().now()
                       - self.last_odom_time).nanoseconds / 1e9
            if elapsed > self.odom_timeout_sec:
                self.get_logger().warn(
                    f'Odom timeout ({elapsed:.2f}s), emergency stop')
                self._publish_cmd(0.0, 9.0)
                return

        # Exit-zone check: tetto sulla distanza percorsa durante MAPPING.
        # Due regimi:
        #   - Prima linea NON ancora rilevata → fallback statico
        #     max_mapping_dist_m (tutela "camera muta / zero linee viste").
        #   - Prima linea rilevata → limite dinamico calcolato in
        #     _register_line a partire dalla x effettiva della prima linea.
        if self._mapping_dist_limit is not None:
            limit = self._mapping_dist_limit
            limit_reason = (
                f'limite dinamico {limit:.2f}m '
                f'(prima_linea + {self.n_slot_pairs}*{self.slot_length_m:.2f} '
                f'+ {self.extra_mapping_dist_m:.2f})')
        else:
            limit = self.max_mapping_dist_m
            limit_reason = (
                f'max_mapping_dist_m={limit:.2f}m '
                f'(prima linea non ancora rilevata)')

        if (self._solid_since_fwd is not None
                and self._fwd_dist - self._solid_since_fwd >= self.zone_end_dist_m):
            # Prima di chiudere valuta il candidato gia' rilevato con le misure disponibili.
            # Il limite massimo di distanza mantiene la priorita'.
            if (self._pending_slot is not None and self._fwd_dist <= limit
                    and self._slots_evaluated < self.n_slot_pairs):
                early = self._forward_dist() < self._pending_slot[1]
                self._waiting_past_slot = False
                self.get_logger().info('[SLOT] Valutazione finale del candidato a fine zona')
                self._evaluate_slot(require_full_coverage=early)
                if self.state != State.MAPPING:
                    return
            self._abort_mapping(
                f'linee continue da {self._fwd_dist - self._solid_since_fwd:.2f}m, '
                f'zona parcheggi terminata')
            return

        if self._fwd_dist > limit:
            self._abort_mapping(
                f'fwd={self._fwd_dist:.2f}m > {limit_reason}, '
                f'zona parcheggi terminata')
            return

        # Check if slot evaluation is ready
        if self._waiting_past_slot and self._pending_slot is not None:
            end_x = self._pending_slot[1]
            car_fwd = self._forward_dist()
            if car_fwd >= end_x:
                self._waiting_past_slot = False
                self._evaluate_slot()
                if self.state != State.MAPPING:   # slot libero trovato, executioner notificato
                    return
                if self._slots_evaluated >= self.n_slot_pairs:
                    # Tutte le coppie di linee valutate, nessuno slot libero → abort
                    self._abort_mapping(
                        f'n_slot_pairs={self.n_slot_pairs} valutate, nessuno slot libero')
                    return
                # After evaluation, check if we already have lines for next slot
                if len(self.lines) >= 2:
                    x0 = self.lines[-2]
                    x1 = self.lines[-1]
                    self._pending_slot = (x0, x1)
                    self._waiting_past_slot = True
                    self.get_logger().info(
                        f'[SLOT] Pending (from buffer): [{x0:.3f}, {x1:.3f}] '
                        f'width={x1 - x0:.3f}')

        # Avanza con mapping_vel seguendo la corsia (raggio dal lane keeping)
        self._publish_cmd(self.mapping_vel, self.lanekeeping_radius)

    # ══════════════════════════════════════════════════════════
    # LINE DETECTION (inline)
    # ══════════════════════════════════════════════════════════

    def _process_horizontal_line(self, reading: float):
        if reading > 0:
            current_pos = self._forward_dist() + reading + self.nose_offset_x

            if not self._in_line and self._no_line_count >= self.no_line_debounce:
                if current_pos - self._last_registered_line_x >= self.min_line_spacing:
                    self._in_line = True
                    self._register_line(current_pos)

            self._no_line_count = 0
        else:
            if self._in_line:
                self._no_line_count += 1
                if self._no_line_count >= self.no_line_debounce:
                    self._in_line = False
            else:
                self._no_line_count += 1

    def _register_line(self, pos: float):
        self.lines.append(pos)
        self._last_registered_line_x = pos
        self._csv_rows.append(('LINE', f'{pos:.4f}', f'idx={len(self.lines)-1}'))

        self.get_logger().info(
            f'[LINE] #{len(self.lines)-1} ACCEPTED at fwd={pos:.3f}')

        # Alla PRIMA linea calcolo il limite dinamico della mappatura:
        # n_slot_pairs slot da slot_length_m oltre la prima linea, più un
        # margine per i confirmation frame dell'ostacolo. Così il limite si
        # adatta a dove la macchina è partita rispetto alla zona parcheggi.
        if len(self.lines) == 1:
            self._mapping_dist_limit = (
                pos
                + self.n_slot_pairs * self.slot_length_m
                + self.extra_mapping_dist_m
            )
            self._csv_rows.append((
                'DIST_LIMIT',
                f'{self._mapping_dist_limit:.4f}',
                f'first_line={pos:.3f},n_pairs={self.n_slot_pairs},'
                f'slot_len={self.slot_length_m},extra={self.extra_mapping_dist_m}'))
            self.get_logger().info(
                f'[MAPPING] Limite distanza dinamico = {self._mapping_dist_limit:.3f} m '
                f'(first_line={pos:.3f} + {self.n_slot_pairs}*{self.slot_length_m:.2f} '
                f'+ {self.extra_mapping_dist_m:.2f})')

        # Every consecutive pair of lines defines a slot.
        # Only create a new pending if the previous one was already evaluated,
        # otherwise the new line is saved and will form a slot with the next one.
        if len(self.lines) >= 2 and not self._waiting_past_slot:
            x0 = self.lines[-2]
            x1 = self.lines[-1]
            self._pending_slot = (x0, x1)
            self._waiting_past_slot = True
            self.get_logger().info(
                f'[SLOT] Pending: [{x0:.3f}, {x1:.3f}] '
                f'width={x1 - x0:.3f}')

    # ══════════════════════════════════════════════════════════
    # OBSTACLE DETECTION (inline)
    # ══════════════════════════════════════════════════════════

    @staticmethod
    def _beam_dist(ranges, idx: int) -> float:
        if 0 <= idx < len(ranges):
            d = ranges[idx]
            if not math.isnan(d) and d > 0.01:
                return d
        return float('inf')

    def _process_scan(self, ranges, angle_min: float, angle_increment: float):
        n = len(ranges)
        if n == 0:
            return
        try:
            # Compute index, wrapping negative angles into [0, 2π) range
            angle_r = math.radians(-90)
            angle_l = math.radians(90)
            # Wrap target angles into the LiDAR's range
            idx_r = int(round(((angle_r - angle_min) % (2 * math.pi)) / angle_increment))
            idx_l = int(round(((angle_l - angle_min) % (2 * math.pi)) / angle_increment))
            idx_r = min(idx_r, n - 1)
            idx_l = min(idx_l, n - 1)
        except (ValueError, ZeroDivisionError):
            return

        dist_r = self._beam_dist(ranges, idx_r)
        dist_l = self._beam_dist(ranges, idx_l)
        current_pos = self._sensor_forward(self.lidar_offset_x)

        # Debug: log every ~1s (control_rate_hz ticks)
        self._scan_debug_tick = getattr(self, '_scan_debug_tick', 0) + 1
        if self._scan_debug_tick % int(self.control_rate_hz) == 0:
            r_str = f'{dist_r:.3f}' if not math.isinf(dist_r) else 'inf'
            l_str = f'{dist_l:.3f}' if not math.isinf(dist_l) else 'inf'
            thr = self.obstacle_threshold
            self.get_logger().info(
                f'[LIDAR] n_ranges={len(ranges)} angle_min={math.degrees(angle_min):.1f} '
                f'inc={math.degrees(angle_increment):.3f} idx_r={idx_r} idx_l={idx_l} '
                f'dist_R={r_str} dist_L={l_str} thr={thr} fwd={current_pos:.3f}')

        self._track_obstacle(dist_r, current_pos, 'R')
        self._track_obstacle(dist_l, current_pos, 'L')

    def _track_obstacle(self, dist: float, pos: float, side: str):
        if side == 'R':
            det, clr, cand, cand_end = self._det_r, self._clr_r, self._cand_r, self._cand_end_r
            in_obs, obs_start = self._in_obs_r, self._obs_start_r
            segments = self.obstacles_r
            start_conf = self.obs_start_conf
            end_conf = self.obs_end_conf
        else:
            det, clr, cand, cand_end = self._det_l, self._clr_l, self._cand_l, self._cand_end_l
            in_obs, obs_start = self._in_obs_l, self._obs_start_l
            segments = self.obstacles_l
            start_conf = self.obs_start_conf
            end_conf = self.obs_end_conf

        if dist < self.obstacle_threshold:
            if det == 0:
                cand = pos       # posizione alla prima lettura sotto soglia (start)
            det += 1
            clr = 0              # hard reset
            cand_end = None      # reset del candidato fine
        else:
            if clr == 0:
                cand_end = pos   # posizione alla prima lettura libera (end)
            clr += 1
            det = 0              # hard reset
            cand = None

        # Obstacle start
        if det >= start_conf and not in_obs:
            in_obs = True
            obs_start = cand if cand is not None else pos
            self.get_logger().info(
                f'[OBS] {side} START at fwd={obs_start:.3f}')

        # Obstacle end — usa cand_end (prima lettura libera), non pos corrente
        if clr >= end_conf and in_obs:
            obs_end = cand_end if cand_end is not None else pos
            segments.append((obs_start, obs_end))
            self._csv_rows.append(
                ('OBSTACLE', f'{obs_start:.4f}:{obs_end:.4f}', f'side={side}'))
            self.get_logger().info(
                f'[OBS] {side} END [{obs_start:.3f}, {obs_end:.3f}]')
            in_obs = False
            cand_end = None

        # Write back
        if side == 'R':
            self._det_r, self._clr_r, self._cand_r, self._cand_end_r = det, clr, cand, cand_end
            self._in_obs_r, self._obs_start_r = in_obs, obs_start
        else:
            self._det_l, self._clr_l, self._cand_l, self._cand_end_l = det, clr, cand, cand_end
            self._in_obs_l, self._obs_start_l = in_obs, obs_start

    # ══════════════════════════════════════════════════════════
    # SLOT EVALUATION
    # ══════════════════════════════════════════════════════════

    def _cb_grid(self, msg):
        if self.state == State.MAPPING:
            self._grid = msg

    def _slot_grid_status(self, x0, x1, side, require_full_coverage=False):
        grid = self._grid
        origin = self._mapping_origin
        if grid is None or origin is None or grid.header.frame_id != 'odom':
            return 'UNKNOWN'
        stamp = grid.header.stamp.sec * 10**9 + grid.header.stamp.nanosec
        max_age = self.get_parameter('grid_max_age_s').value
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if stamp <= self._grid_start_ns or not 0 <= age <= max_age:
            return 'UNKNOWN'
        info = grid.info
        w, h, res = info.width, info.height, info.resolution
        gx, gy = info.origin.position.x, info.origin.position.y
        q = info.origin.orientation
        if (w < 1 or h < 1 or not 0 < res <= 0.1 or len(grid.data) != w*h
                or any(abs(v) > 1e-6 for v in (q.x, q.y, q.z))
                or abs(abs(q.w) - 1) > 1e-6):
            return 'UNKNOWN'
        ox, oy, yaw = origin
        k = self.get_parameter('grid_fwd_to_odom').value
        x0, x1 = x0 * k, x1 * k
        c, s = math.cos(yaw), math.sin(yaw)
        lane = self.get_parameter('grid_lane_half_m').value
        depth = self.get_parameter('grid_slot_depth_m').value
        if not (x0 < x1 and lane > 0 and depth > 0):
            return 'UNKNOWN'
        # Includi tutta la cella e una fascia sui bordi dello stallo.
        # Una cella sulla separazione longitudinale conta per entrambi gli stalli.
        margin = self.get_parameter('grid_boundary_margin_m').value
        if not math.isfinite(margin) or margin < 0:
            return 'UNKNOWN'
        cell_extent = 0.5 * res * (abs(c) + abs(s))
        padding = margin + cell_extent
        corners = [(ox + c*x - s*side*y, oy + s*x + c*side*y)
                   for x in (x0 - padding, x1 + padding)
                   for y in (lane - padding, lane + depth + padding)]
        cols = [(x-gx)/res for x, _ in corners]
        rows = [(y-gy)/res for _, y in corners]
        if min(cols) < 0 or max(cols) >= w or min(rows) < 0 or max(rows) >= h:
            return 'UNKNOWN'
        free = total = 0
        for row in range(math.floor(min(rows)), math.floor(max(rows)) + 1):
            dy = gy + (row + 0.5)*res - oy
            for col in range(math.floor(min(cols)), math.floor(max(cols)) + 1):
                dx = gx + (col + 0.5)*res - ox
                along = c*dx + s*dy
                across = side*(-s*dx + c*dy)
                value = grid.data[row*w + col]
                if (value >= 65 and x0 - padding <= along <= x1 + padding
                        and lane - padding <= across <= lane + depth + padding):
                    return 'OCCUPIED'
                if x0 <= along <= x1 and lane <= across <= lane + depth:
                    total += 1
                    free += value == 0
        threshold = self.get_parameter(
            'grid_end_min_free_fraction' if require_full_coverage else 'grid_min_free_fraction').value
        return 'FREE' if total and free / total >= threshold else 'UNKNOWN'

    def _evaluate_slot(self, require_full_coverage=False):
        if self._pending_slot is None:
            return

        x0, x1 = self._pending_slot

        # Build complete obstacle lists (include in-progress ones)
        segs_r = list(self.obstacles_r)
        if self._in_obs_r:
            segs_r.append(
                (self._obs_start_r, self._sensor_forward(self.lidar_offset_x)))

        segs_l = list(self.obstacles_l)
        if self._in_obs_l:
            segs_l.append(
                (self._obs_start_l, self._sensor_forward(self.lidar_offset_x)))

        free_r = not self._has_overlap(x0, x1, segs_r)
        free_l = not self._has_overlap(x0, x1, segs_l)

        grid_r = self._slot_grid_status(x0, x1, -1, require_full_coverage) if free_r else 'OCCUPIED'
        grid_l = self._slot_grid_status(x0, x1, +1, require_full_coverage) if free_l else 'OCCUPIED'
        self.get_logger().info(f'[GRID] right={grid_r} left={grid_l}')
        free_r = free_r and grid_r == 'FREE'
        free_l = free_l and grid_l == 'FREE'

        self._slots_evaluated += 1

        self._csv_rows.append((
            'SLOT',
            f'{x0:.4f}:{x1:.4f}',
            f'free_r={free_r},free_l={free_l}',
        ))

        side_str = ('right' if free_r else 'left') if (free_r or free_l) else 'none'
        self.get_logger().info(
            f'[SLOT] #{self._slots_evaluated} Eval [{x0:.3f}, {x1:.3f}]: '
            f'free_R={free_r} free_L={free_l} side={side_str}')

        self._pending_slot = None

        if free_r or free_l:
            park_right = free_r   # destra ha priorità
            cmd = ParkingInput()
            cmd.line1_m   = float(x0)
            cmd.line2_m   = float(x1)
            cmd.car_x_m   = float(self._fwd_dist)
            cmd.park_right = park_right
            self.pub_parking_input.publish(cmd)
            self.get_logger().info(
                f'[SLOT] Slot libero → /parking_input: '
                f'line1={x0:.3f}m line2={x1:.3f}m '
                f'car={self._fwd_dist:.3f}m park_right={park_right}')
            # NON pubblicare vel=0 qui: l'executioner prenderà il controllo
            # e pubblicherà subito la velocità di positioning.
            self._write_csv()
            self._transition(State.MAPPING_DONE)
        else:
            # Slot occupato: la Line2 di questo slot diventa la Line1 del
            # prossimo. Manteniamo x1 e tutte le linee già rilevate dopo
            # di essa (possono essere arrivate mentre aspettavamo la
            # valutazione di questo slot).
            self.lines = [l for l in self.lines if l >= x1]
            self._last_registered_line_x = self.lines[-1]
            self.get_logger().info(
                f'[SLOT] Occupato, continuo. Line2={x1:.3f} diventa Line1 del prossimo slot')

    @staticmethod
    def _has_overlap(x0: float, x1: float,
                     segments: List[Tuple[float, float]]) -> bool:
        for o0, o1 in segments:
            if not (x1 <= o0 or x0 >= o1):
                return True
        return False

    # ══════════════════════════════════════════════════════════
    # CSV OUTPUT
    # ══════════════════════════════════════════════════════════

    def _write_csv(self):
        # Flush degli ostacoli ancora aperti: se la mappatura termina
        # mentre il LiDAR vede ancora un ostacolo (es. parcheggio occupato
        # fino alla fine della zona), il segmento non viene mai chiuso e
        # non finirebbe nel CSV. Lo scriviamo come OBSTACLE_OPEN con
        # end = posizione attuale del LiDAR.
        if self._in_obs_r:
            end_x = self._sensor_forward(self.lidar_offset_x)
            self._csv_rows.append((
                'OBSTACLE_OPEN',
                f'{self._obs_start_r:.4f}:{end_x:.4f}',
                'side=R'))
        if self._in_obs_l:
            end_x = self._sensor_forward(self.lidar_offset_x)
            self._csv_rows.append((
                'OBSTACLE_OPEN',
                f'{self._obs_start_l:.4f}:{end_x:.4f}',
                'side=L'))

        try:
            from ament_index_python.packages import get_package_share_directory
            share_dir = get_package_share_directory('parking_maneuver')
            ws_root = os.path.dirname(os.path.dirname(
                os.path.dirname(os.path.dirname(share_dir))))
            csv_path = os.path.join(
                ws_root, 'src', 'parking_maneuver', 'parking_diagnostics.csv')
        except Exception:
            csv_path = '/tmp/parking_diagnostics.csv'

        try:
            with open(csv_path, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['type', 'position', 'detail'])
                for row in self._csv_rows:
                    writer.writerow(row)
            self.get_logger().info(f'CSV written: {csv_path} ({len(self._csv_rows)} rows)')
        except Exception as e:
            self.get_logger().warn(f'CSV write failed: {e}')

    # ══════════════════════════════════════════════════════════
    # RESET
    # ══════════════════════════════════════════════════════════

    def _reset_mapping(self):
        self._grid_start_ns = self.get_clock().now().nanoseconds
        self._mapping_origin = self._odom_pose
        self._grid = None
        self._fwd_dist = 0.0
        self.lines.clear()
        self.obstacles_r.clear()
        self.obstacles_l.clear()
        self._csv_rows.clear()
        self._in_line = False
        self._no_line_count = self.no_line_debounce  # ready to detect first line immediately
        self._last_registered_line_x = -float('inf')
        self._in_obs_r = False
        self._obs_start_r = 0.0
        self._det_r = 0
        self._clr_r = 0
        self._cand_r = None
        self._cand_end_r = None
        self._in_obs_l = False
        self._obs_start_l = 0.0
        self._det_l = 0
        self._clr_l = 0
        self._cand_l = None
        self._cand_end_l = None
        self._pending_slot = None
        self._waiting_past_slot = False
        self._slots_evaluated = 0
        self._mapping_dist_limit = None
        self._dash_hist.clear()
        self._zone_armed = False
        self._solid_since_fwd = None


def main(args=None):
    rclpy.init(args=args)
    node = ParkingFSM()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            stop_msg = MotionControl()
            stop_msg.vel = 0.0
            stop_msg.radius = 0.0
            node.pub_mc.publish(stop_msg)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()