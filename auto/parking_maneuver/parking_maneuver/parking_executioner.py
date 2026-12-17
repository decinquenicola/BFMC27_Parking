"""
parking_executioner.py — Esecutore della manovra di parcheggio a 3 archi.

Legge i parametri geometrici da `parking_params.yaml`, costruisce la
sequenza di segmenti tramite `parking_maneuver.park_geometry` e la esegue
uno stato alla volta mantenendo una posa locale (Line1 = 0, +x avanti,
+y sinistra — frame matematico CCW-positivo).

Topic:
  IN:
    /parking_input            (custom_msgs/ParkingInput)
        trigger manovra; porta line1_m, line2_m, car_x_m assoluti e park_right.
    /custom_vehicle_telemetry (custom_msgs/VehicleTelemetry)
        vx dall'encoder STM32 (con segno).
    /odometry/filtered        (nav_msgs/Odometry)
        yaw stimato dall'EKF (convenzione ROS/math CCW-positivo).
    /lanekeeping/cmd_vel      (geometry_msgs/Twist)
        lane keeping dalla visione; angular.z = raggio [m] usato
        durante il POSITIONING.
    /current_state            (std_msgs/String)
        stato del nodo principale; se esce da 'parking' -> abort.

  OUT:
    /parking_motion_control   (custom_msgs/MotionControl)  vel + radius.
    /parking_sub_state        (std_msgs/String)             sotto-stato corrente.
    /unlock_decision          (std_msgs/Bool)               sblocco a fine uscita.

FSM alto livello:
    IDLE -> ENTERING -> PARKED -> EXITING -> EXIT_DONE -> IDLE
    ENTERING / EXITING avanzano segmento-per-segmento. Ogni segmento ha
    un trigger (X_LOCAL, X_LOCAL_TOL, YAW_REL, TIME_ELAPSED) definito in
    park_geometry.py.

Convenzioni segni (vedi park_geometry.py):
    vel   > 0 = avanti, vel   < 0 = indietro, vel = 0 = fermo.
    radius > 0 = sterzo sinistra, radius < 0 = sterzo destra,
    |radius| >= ~9 = dritto (basso livello).

Il fattore ODOM_SCALE corregge l'integrazione della velocità encoder
sia nei segmenti rettilinei sia negli archi (non era specifico della
Bezier legacy: misura una sottostima nominale della v encoder).
"""

import csv
import math
import os
from enum import Enum, auto
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool

from custom_msgs.msg import MotionControl, ParkingInput, VehicleTelemetry

from parking_maneuver.park_geometry import (
    Segment,
    TriggerKind,
    ParkingParams,
    build_enter_sequence,
    build_exit_sequence,
)

# Fattore di scala odometria (distanza reale = v_encoder * dt * ODOM_SCALE)
ODOM_SCALE = 0.974

# ── Configurazione uscita dal parcheggio ──────────────────────────────────────
EXIT_ENABLED      = True    # True = dopo la sosta la macchina esce dal parcheggio
EXIT_WAIT_SECONDS = 4.0     # Secondi di attesa a macchina ferma prima di uscire
# ──────────────────────────────────────────────────────────────────────────────

# Soglia velocità encoder per considerare la macchina ferma (m/s).
# Usata per (a) avviare il timer dei PRE_STEER_* solo a macchina davvero ferma
# e (b) proteggere le inversioni di marcia da transienti di decelerazione.
STOP_VEL_THRESHOLD = 0.10

# ── Debug ─────────────────────────────────────────────────────────────────────
LOG_YAW = False
# ──────────────────────────────────────────────────────────────────────────────


class Phase(Enum):
    IDLE      = auto()
    ENTERING  = auto()   # sto eseguendo build_enter_sequence
    PARKED    = auto()   # fermo nello slot, attesa EXIT_WAIT_SECONDS
    EXITING   = auto()   # sto eseguendo build_exit_sequence
    EXIT_DONE = auto()   # uscita completata, wait reset via /current_state


class ParkingExecutioner(Node):
    def __init__(self):
        super().__init__('parking_executioner')

        # ── Parametri ROS ─────────────────────────────────────
        # Comuni
        self.declare_parameter('control_rate_hz',   50.0)
        self.declare_parameter('tau_servo',          0.10)
        self.declare_parameter('positioning_vel',    0.15)
        self.declare_parameter('park_vel',           0.12)
        self.declare_parameter('pos_tol',            0.03)
        self.declare_parameter('yaw_tol_deg',        1.0)
        # Tolleranza yaw separata per la fase di uscita: gli archi di uscita
        # spesso non chiudono perfettamente a yaw_rel=0 per drift EKF/asimmetrie.
        # Allargandola la sequenza termina prima.
        self.declare_parameter('exit_yaw_tol_deg',   3.0)
        # Se False, i segmenti PRE_STEER_* vengono saltati: l'arco successivo
        # parte subito col nuovo radius (il servo si sposta in marcia).
        self.declare_parameter('enable_pre_steer',   True)

        # Per-side: entrata (raggi per-arco, magnitudini positive)
        self.declare_parameter('enter_right_x_start',      1.25)
        self.declare_parameter('enter_right_theta1_deg',   32.0)
        self.declare_parameter('enter_right_theta2_deg',   10.0)
        self.declare_parameter('enter_right_R1',           0.65)
        self.declare_parameter('enter_right_R2',           0.65)
        self.declare_parameter('enter_right_R3',           0.65)
        self.declare_parameter('enter_left_x_start',       1.25)
        self.declare_parameter('enter_left_theta1_deg',    35.0)
        self.declare_parameter('enter_left_theta2_deg',    10.0)
        self.declare_parameter('enter_left_R1',            0.65)
        self.declare_parameter('enter_left_R2',            0.65)
        self.declare_parameter('enter_left_R3',            0.65)

        # Per-side: uscita (raggi per-arco, magnitudini positive)
        self.declare_parameter('exit_right_theta1_deg',    30.0)
        self.declare_parameter('exit_right_theta2_deg',    10.0)
        self.declare_parameter('exit_right_x_clear',       1.20)
        self.declare_parameter('exit_right_R1',            0.65)
        self.declare_parameter('exit_right_R2',            0.65)
        self.declare_parameter('exit_right_R3',            0.65)
        self.declare_parameter('exit_left_theta1_deg',     30.0)
        self.declare_parameter('exit_left_theta2_deg',     10.0)
        self.declare_parameter('exit_left_x_clear',        1.20)
        self.declare_parameter('exit_left_R1',             0.65)
        self.declare_parameter('exit_left_R2',             0.65)
        self.declare_parameter('exit_left_R3',             0.65)

        self._rate_hz = self.get_parameter('control_rate_hz').value
        self._yaw_tol_rad = math.radians(self.get_parameter('yaw_tol_deg').value)
        self._exit_yaw_tol_rad = math.radians(
            self.get_parameter('exit_yaw_tol_deg').value)
        self._enable_pre_steer = bool(
            self.get_parameter('enable_pre_steer').value)

        # _params viene costruito al momento del comando (dipende dal lato)
        self._params: Optional[ParkingParams] = None

        # ── Stato FSM / sequenza segmenti ────────────────────
        self._phase: Phase = Phase.IDLE
        self._segments: List[Segment] = []
        self._seg_idx: int = -1
        # None = timer non ancora avviato (in attesa di stop fisico se vel=0).
        self._seg_start_time: Optional[float] = None
        self._parked_time: Optional[float] = None
        self._tick: int = 0

        # ── Posa nel frame locale (+x avanti, +y sinistra) ────
        self._car_x: float = 0.0
        self._car_y: float = 0.0
        self._yaw0:  Optional[float] = None  # yaw EKF snapshottato all'inizio di una fase
        self._last_yaw: float = 0.0
        self._last_odom_time = None
        # Se True, il prossimo _cb_odom rinfresca _yaw0 (usato a inizio EXITING)
        self._need_yaw_resnapshot: bool = False

        # ── Telemetria basso livello ─────────────────────────
        self._current_vx: float = 0.0

        # ── Raggio dal lane keeping (segmento POSITIONING) ──
        self._lanekeeping_radius: float = 9.0

        # ── Pausa per ostacolo (LD19 frontale / VLX posteriore) ──
        # front: parking_obstacle_monitor (solo in 'parking'); rear: nessun sensore, resta False.
        # La pausa freezza il segmento in esecuzione: vel=0 + radius corrente.
        self._obs_front: bool = False
        self._obs_rear:  bool = False
        self._is_paused: bool = False

        # ── Lato di parcheggio ───────────────────────────────
        self._park_right: bool = False

        # ── Summary dei key-point per CSV ────────────────────
        self._summary: List[Tuple[str, float, float]] = []

        # ── Subscribers / Publishers ─────────────────────────
        self.create_subscription(
            ParkingInput, '/parking_input', self._cb_parking_input, 10)
        self.create_subscription(
            VehicleTelemetry, '/custom_vehicle_telemetry', self._cb_telemetry, 1)
        self.create_subscription(
            Odometry, '/odometry/filtered', self._cb_odom, 10)
        self.create_subscription(
            Twist, '/lanekeeping/cmd_vel', self._cb_lanekeeping,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.VOLATILE))
        self.create_subscription(
            String, '/current_state', self._cb_current_state, 10)
        self.create_subscription(
            Bool, '/parking_obstacle_front', self._cb_obs_front, 10)
        self.create_subscription(
            Bool, '/parking_obstacle_rear', self._cb_obs_rear, 10)

        self._pub_mc = self.create_publisher(
            MotionControl, '/parking_motion_control', 10)
        self._pub_sub_state = self.create_publisher(
            String, '/parking_sub_state', 10)
        self._pub_unlock = self.create_publisher(
            Bool, '/unlock_decision', 10)
        self._pub_lane_reset = self.create_publisher(
            Bool, '/lane_detection_state_reset', 1)
        # Pausa segnalata su /parking_paused (utile per debug / luci future).
        self._pub_paused = self.create_publisher(
            Bool, '/parking_paused', 10)
        self._pub_paused.publish(Bool(data=False))

        # ── Timer di controllo ───────────────────────────────
        self.create_timer(1.0 / self._rate_hz, self._control_loop)

        self.get_logger().info(
            'ParkingExecutioner (arc-based) pronto — '
            'parametri per-side e per-arco (R1/R2/R3) attivi')

    # ═════════════════════════════════════════════════════════════
    # HELPER
    # ═════════════════════════════════════════════════════════════

    def _build_params_for_side(self, park_right: bool) -> ParkingParams:
        """Costruisce ParkingParams selezionando i valori per il lato richiesto."""
        side = 'right' if park_right else 'left'
        return ParkingParams(
            enter_R1         = self.get_parameter(f'enter_{side}_R1').value,
            enter_R2         = self.get_parameter(f'enter_{side}_R2').value,
            enter_R3         = self.get_parameter(f'enter_{side}_R3').value,
            exit_R1          = self.get_parameter(f'exit_{side}_R1').value,
            exit_R2          = self.get_parameter(f'exit_{side}_R2').value,
            exit_R3          = self.get_parameter(f'exit_{side}_R3').value,
            tau_servo        = self.get_parameter('tau_servo').value,
            positioning_vel  = self.get_parameter('positioning_vel').value,
            park_vel         = self.get_parameter('park_vel').value,
            enter_x_start    = self.get_parameter(f'enter_{side}_x_start').value,
            enter_theta1_deg = self.get_parameter(f'enter_{side}_theta1_deg').value,
            enter_theta2_deg = self.get_parameter(f'enter_{side}_theta2_deg').value,
            exit_theta1_deg  = self.get_parameter(f'exit_{side}_theta1_deg').value,
            exit_theta2_deg  = self.get_parameter(f'exit_{side}_theta2_deg').value,
            exit_x_clear     = self.get_parameter(f'exit_{side}_x_clear').value,
            pos_tol          = self.get_parameter('pos_tol').value,
            yaw_tol_deg      = self.get_parameter('yaw_tol_deg').value,
        )

    def _filter_pre_steer(self, segments: List[Segment]) -> List[Segment]:
        """Rimuove i segmenti PRE_STEER_* se enable_pre_steer=False."""
        if self._enable_pre_steer:
            return segments
        return [s for s in segments if not s.name.startswith('PRE_STEER')]

    @staticmethod
    def _yaw_from_quat(q) -> float:
        """Estrae yaw da geometry_msgs/Quaternion (convenzione math CCW+)."""
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    def _send_cmd(self, vel: float, radius: float) -> None:
        msg = MotionControl()
        msg.vel    = float(vel)
        msg.radius = float(radius)
        self._pub_mc.publish(msg)

    def _publish_sub_state(self, name: str) -> None:
        self._pub_sub_state.publish(String(data=name))

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _current_segment(self) -> Optional[Segment]:
        if 0 <= self._seg_idx < len(self._segments):
            return self._segments[self._seg_idx]
        return None

    def _yaw_rel(self) -> float:
        """yaw relativo secondo la convenzione di park_geometry: (yaw_0 - yaw_now).

        Nota: i target YAW_REL in park_geometry usano questa convenzione
        legacy. Per l'integrazione della posa si usa invece
        theta_local = yaw_now - yaw_0 (math frame CCW+).
        """
        if self._yaw0 is None:
            return 0.0
        return self._yaw0 - self._last_yaw

    def _write_summary_csv(self) -> None:
        """Scrive i key-point della manovra per il plot di debug offline."""
        try:
            from ament_index_python.packages import get_package_share_directory
            share = get_package_share_directory('parking_maneuver')
            ws = os.path.dirname(os.path.dirname(
                os.path.dirname(os.path.dirname(share))))
            path = os.path.join(
                ws, 'src', 'parking_maneuver', 'parking_executioner_summary.csv')
        except Exception:
            path = '/tmp/parking_executioner_summary.csv'

        try:
            with open(path, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['label', 'x_m', 'y_m'])
                for label, x, y in self._summary:
                    writer.writerow([label, f'{x:.4f}', f'{y:.4f}'])
            self.get_logger().info(
                f'[CSV] Summary scritto: {path} ({len(self._summary)} righe)')
        except Exception as e:
            self.get_logger().error(f'[CSV] Errore scrittura summary: {e}')

    def _reset_runtime_state(self) -> None:
        """Azzera lo stato di runtime (segmenti, posa, timer). NON tocca i parametri."""
        self._segments        = []
        self._seg_idx         = -1
        self._seg_start_time  = None
        self._yaw0            = None
        self._need_yaw_resnapshot = False
        self._last_odom_time  = None
        self._parked_time     = None

    def _abort(self, reason: str) -> None:
        self.get_logger().warn(f'[ABORT] {reason}')
        self._send_cmd(0.0, 9.0)
        self._reset_runtime_state()
        self._set_paused(False)
        self._phase = Phase.IDLE
        self._publish_sub_state('IDLE')

    def _reset_to_idle(self) -> None:
        self._send_cmd(0.0, 9.0)
        self._reset_runtime_state()
        self._set_paused(False)
        self._phase = Phase.IDLE
        self._publish_sub_state('IDLE')
        self.get_logger().info('[FSM] Reset a IDLE — pronto per nuovo parcheggio')

    # ═════════════════════════════════════════════════════════════
    # CALLBACK
    # ═════════════════════════════════════════════════════════════

    def _cb_parking_input(self, msg: ParkingInput) -> None:
        if self._phase != Phase.IDLE:
            self.get_logger().warn('[CMD] Manovra già in corso, ignoro comando')
            return

        self._park_right = msg.park_right
        self._params = self._build_params_for_side(self._park_right)
        self._car_x = msg.car_x_m - msg.line1_m   # ref frame: Line1 = 0
        self._car_y = 0.0
        self._yaw0  = None
        self._last_odom_time = None
        self._parked_time    = None
        self._summary = [('initial', self._car_x, self._car_y)]

        self._segments = self._filter_pre_steer(build_enter_sequence(
            self._params, park_right=self._park_right))
        self._seg_idx = 0
        self._seg_start_time = None
        self._phase = Phase.ENTERING

        side_str = 'DESTRA' if msg.park_right else 'SINISTRA'
        self.get_logger().info(
            f'[CMD] Parcheggio {side_str} | line1={msg.line1_m:.3f}m '
            f'car_abs={msg.car_x_m:.3f}m → car_local_x={self._car_x:.3f}m')
        self.get_logger().info(
            f'[FSM] IDLE → ENTERING ({len(self._segments)} segmenti)')

        first = self._segments[0]
        self._publish_sub_state('ENTER_' + first.name)
        # Primo comando subito per evitare un gap a vel=0 in attesa del tick
        self._publish_segment_cmd()

    def _cb_telemetry(self, msg: VehicleTelemetry) -> None:
        self._current_vx = msg.linear_speed_m_s

    def _cb_odom(self, msg: Odometry) -> None:
        now = self.get_clock().now()
        yaw = self._yaw_from_quat(msg.pose.pose.orientation)
        self._last_yaw = yaw

        # Snapshot yaw0 al primo odom dopo l'ingresso in una fase attiva,
        # o quando richiesto esplicitamente (inizio EXITING).
        need_snap = (self._yaw0 is None) or self._need_yaw_resnapshot
        if need_snap and self._phase not in (Phase.IDLE, Phase.EXIT_DONE):
            self._yaw0 = yaw
            self._need_yaw_resnapshot = False
            self.get_logger().info(
                f'[ODOM] Snapshot yaw0 = {math.degrees(yaw):.2f}°')

        if LOG_YAW and self._phase not in (Phase.IDLE, Phase.PARKED, Phase.EXIT_DONE):
            self.get_logger().info(
                f'[EXE] yaw={math.degrees(yaw):.2f}° '
                f'yaw_rel={math.degrees(self._yaw_rel()):+.2f}°',
                throttle_duration_sec=0.5)

        if self._last_odom_time is None or self._phase in (
                Phase.IDLE, Phase.PARKED, Phase.EXIT_DONE):
            self._last_odom_time = now
            return

        dt = (now - self._last_odom_time).nanoseconds / 1e9
        self._last_odom_time = now
        if dt <= 0.0 or dt > 0.5:
            return

        # Integrazione posa nel frame locale (+x avanti, +y sinistra).
        # theta_local = yaw_now - yaw_0 (math CCW+, coerente con +y sinistra).
        theta_local = yaw - (self._yaw0 or 0.0)
        v_scaled = self._current_vx * ODOM_SCALE
        self._car_x += v_scaled * math.cos(theta_local) * dt
        self._car_y += v_scaled * math.sin(theta_local) * dt

    def _cb_lanekeeping(self, msg: Twist) -> None:
        """Lane keeping dalla visione: angular.z è già il raggio di curvatura [m]
        (stessa convenzione di state_machine_node)."""
        self._lanekeeping_radius = msg.angular.z

    def _cb_obs_front(self, msg: Bool) -> None:
        self._obs_front = bool(msg.data)

    def _cb_obs_rear(self, msg: Bool) -> None:
        self._obs_rear = bool(msg.data)

    def _should_pause(self, seg: Segment) -> bool:
        """True se il segmento corrente sta marciando contro un ostacolo.

        - vel > 0 → controlla ostacolo frontale.
        - vel < 0 → controlla ostacolo posteriore.
        - vel == 0 (PRE_STEER) → mai in pausa: il servo deve poter completare
          il pre-posizionamento anche a contatto con l'ostacolo.
        """
        if seg.vel > 0.0 and self._obs_front:
            return True
        if seg.vel < 0.0 and self._obs_rear:
            return True
        return False

    def _set_paused(self, paused: bool) -> None:
        if paused == self._is_paused:
            return
        self._is_paused = paused
        self._pub_paused.publish(Bool(data=paused))
        if paused:
            self.get_logger().warn(
                '[PAUSE] Ostacolo nella direzione di marcia → freeze segmento')
        else:
            self.get_logger().info('[PAUSE] Ostacolo rimosso → riprendo segmento')

    def _cb_current_state(self, msg: String) -> None:
        if msg.data == 'parking':
            return
        if self._phase == Phase.EXIT_DONE:
            # Completamento confermato: torna a IDLE per prossimo ciclo
            self._reset_to_idle()
        elif self._phase not in (Phase.IDLE, Phase.PARKED):
            self._abort(f'Stato macchina cambiato a "{msg.data}"')

    # ═════════════════════════════════════════════════════════════
    # ESECUZIONE SEGMENTI
    # ═════════════════════════════════════════════════════════════

    def _segment_effective_radius(self, seg: Segment) -> float:
        """Raggio effettivo. POSITIONING usa il raggio del lane keeping."""
        if seg.use_lanekeeping_R:
            return self._lanekeeping_radius
        return seg.radius

    def _publish_segment_cmd(self) -> None:
        seg = self._current_segment()
        if seg is None:
            self._send_cmd(0.0, 9.0)
            return
        vel = seg.vel
        radius = self._segment_effective_radius(seg)
        self._send_cmd(vel, radius)

    def _segment_trigger_reached(self, seg: Segment, t_seg: float) -> bool:
        kind = seg.trigger_kind
        if kind == TriggerKind.X_LOCAL:
            return self._car_x >= seg.trigger_value
        if kind == TriggerKind.YAW_REL:
            # Tolerance-based: direction-agnostic, funziona sia quando
            # yaw_rel si avvicina al target dall'alto che dal basso.
            # In uscita usiamo una tolleranza separata (più larga) per
            # evitare che ARC_OUT_3 non chiuda mai a causa del drift EKF.
            tol = self._exit_yaw_tol_rad if self._phase == Phase.EXITING else self._yaw_tol_rad
            return abs(self._yaw_rel() - seg.trigger_value) <= tol
        if kind == TriggerKind.TIME_ELAPSED:
            return t_seg >= seg.trigger_value
        return False

    def _finish_current_phase(self) -> None:
        """Chiamato quando la sequenza corrente è esaurita."""
        self._send_cmd(0.0, 9.0)
        self._seg_start_time = None

        if self._phase == Phase.ENTERING:
            self._phase = Phase.PARKED
            self._summary.append(('parked', self._car_x, self._car_y))
            self._write_summary_csv()
            self._publish_sub_state('PARKED')
            self.get_logger().info('[FSM] ENTERING → PARKED')
        elif self._phase == Phase.EXITING:
            self._phase = Phase.EXIT_DONE
            self._summary.append(('exit_done', self._car_x, self._car_y))
            self._write_summary_csv()
            self._publish_sub_state('EXIT_DONE')
            self._pub_unlock.publish(Bool(data=True))
            self._pub_lane_reset.publish(Bool(data=True))
            self.get_logger().info('[FSM] EXITING → EXIT_DONE (unlock + lane reset pubblicati)')

    def _advance_segment(self) -> None:
        """Chiude il segmento corrente, passa al successivo o alla fase dopo."""
        seg = self._current_segment()
        if seg is not None:
            self._summary.append(
                (f'{seg.name}_end', self._car_x, self._car_y))
            self.get_logger().info(
                f'[SEG] {seg.name} completato — '
                f'pos=({self._car_x:.3f}, {self._car_y:.3f})m  '
                f'yaw_rel={math.degrees(self._yaw_rel()):+.2f}°')

        self._seg_idx += 1
        if self._seg_idx >= len(self._segments):
            self._finish_current_phase()
            return

        next_seg = self._segments[self._seg_idx]
        # Timer sarà inizializzato nel control loop (dopo stop se vel=0).
        self._seg_start_time = None
        prefix = 'ENTER_' if self._phase == Phase.ENTERING else 'EXIT_'
        self._publish_sub_state(prefix + next_seg.name)
        self.get_logger().info(
            f'[SEG] → {next_seg.name} '
            f'(vel={next_seg.vel:+.2f}m/s  R={next_seg.radius:+.2f}m  '
            f'trig={next_seg.trigger_kind.name}={next_seg.trigger_value:+.3f})')
        # Pubblica subito il comando (il servo inizia a pre-posizionarsi).
        self._publish_segment_cmd()

    # ═════════════════════════════════════════════════════════════
    # LOOP DI CONTROLLO
    # ═════════════════════════════════════════════════════════════

    def _control_loop(self) -> None:
        self._tick += 1
        log_now = (self._tick % max(int(self._rate_hz), 1) == 0)

        if self._phase == Phase.IDLE:
            return

        if self._phase == Phase.EXIT_DONE:
            self._send_cmd(0.0, 9.0)
            return

        if self._phase == Phase.PARKED:
            self._send_cmd(0.0, 9.0)
            if not EXIT_ENABLED:
                return
            if self._parked_time is None:
                self._parked_time = self._now_sec()
                self.get_logger().info(
                    f'[PARK] Attesa {EXIT_WAIT_SECONDS:.1f}s prima di uscire…')
                return
            elapsed = self._now_sec() - self._parked_time
            if elapsed < EXIT_WAIT_SECONDS:
                if log_now:
                    self.get_logger().info(
                        f'[PARK] Attesa uscita: {elapsed:.1f}/{EXIT_WAIT_SECONDS:.1f}s')
                return
            # Tempo scaduto → avvio uscita
            self.get_logger().info('[PARK] Attesa completata, avvio uscita')
            self._summary.append(('exit_start', self._car_x, self._car_y))
            self._segments = self._filter_pre_steer(build_exit_sequence(
                self._params, park_right=self._park_right))
            self._seg_idx = 0
            self._seg_start_time = None
            # yaw0 resta quello dell'entrata: nessun re-snapshot per evitare
            # inconsistenze (la macchina parcheggiata potrebbe non essere
            # perfettamente allineata, e lo yaw_rel dell'uscita deve essere
            # coerente con quello dell'entrata).
            self._phase = Phase.EXITING
            first = self._segments[0]
            self._publish_sub_state('EXIT_' + first.name)
            self.get_logger().info(
                f'[FSM] PARKED → EXITING ({len(self._segments)} segmenti)')
            self._publish_segment_cmd()
            return

        # Qui: ENTERING o EXITING, sto eseguendo un segmento.
        seg = self._current_segment()
        if seg is None:
            # Safety: non dovrebbe mai succedere (advance_segment gestisce il fine)
            self._send_cmd(0.0, 9.0)
            return

        # Pausa per ostacolo: vel=0 mantenendo il radius del segmento corrente.
        # Non avanziamo il segmento, non aggiorniamo il timer, non testiamo il
        # trigger. Quando l'ostacolo viene rimosso, il loop riprende esattamente
        # dallo stesso punto (X_LOCAL/YAW_REL dipendono solo dalla posa, che è
        # ferma con vel=0).
        if self._should_pause(seg):
            self._set_paused(True)
            radius = self._segment_effective_radius(seg)
            self._send_cmd(0.0, radius)
            if log_now:
                self.get_logger().info(
                    f'[{seg.name}] PAUSED  x={self._car_x:+.3f} y={self._car_y:+.3f} '
                    f'obs_front={self._obs_front} obs_rear={self._obs_rear}')
            return
        self._set_paused(False)

        # Gate anti-inversione: i segmenti con vel=0 (PRE_STEER_*) non contano
        # il loro tempo finché la macchina non è davvero ferma. Questo garantisce
        # che il tau_servo sia speso sul servo e non sulla decelerazione.
        if seg.vel == 0.0 and self._seg_start_time is None:
            if abs(self._current_vx) >= STOP_VEL_THRESHOLD:
                # Ancora in decelerazione: mantieni vel=0 col servo al target.
                self._publish_segment_cmd()
                return
            self._seg_start_time = self._now_sec()

        if self._seg_start_time is None:
            # Segmenti con vel != 0: timer parte subito.
            self._seg_start_time = self._now_sec()

        t_seg = self._now_sec() - self._seg_start_time

        if self._segment_trigger_reached(seg, t_seg):
            self._advance_segment()
            return

        if log_now:
            self.get_logger().info(
                f'[{seg.name}] x={self._car_x:+.3f}m y={self._car_y:+.3f}m '
                f'yaw_rel={math.degrees(self._yaw_rel()):+.2f}° '
                f't={t_seg:.2f}s vx={self._current_vx:+.2f}m/s')
        self._publish_segment_cmd()


def main(args=None):
    rclpy.init(args=args)
    node = ParkingExecutioner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._send_cmd(0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
