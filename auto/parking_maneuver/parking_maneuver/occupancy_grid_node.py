#!/usr/bin/env python3
"""occupancy_grid_node: occupancy grid a runtime (LiDAR + maschera BEV) con memoria, e stalli liberi/occupati.

Avvio (ROS2 Humble, senza pacchetto):
    source /opt/ros/humble/setup.bash   (+ il setup del workspace per custom_msgs, se serve)
    python3 occupancy_grid_node.py
Su una bag:
    ros2 bag play <bag> --clock        e        python3 occupancy_grid_node.py --ros-args -p use_sim_time:=true

Ingressi : /scan, /odometry/filtered, /mask_frame_topic, /perspective_ROI_frame_topic (solo per il campo visivo),
           /parking_sub_state (MAPPING azzera la griglia; stalli provvisori ogni secondo, definitivi a fine MAPPING)
Uscite   : /grid/image (sensor_msgs/Image, 1 Hz, riepilogo visivo), /grid/obstacles, /grid/lines (nav_msgs/OccupancyGrid, frame odom), /grid/stalli (MarkerArray),
           /grid/stalli_info (std_msgs/String, una riga per stallo)
Reset    : a ogni ENABLE ON (/sw_enabled True) e a ogni MAPPING; a ENABLE OFF salva <data_ora>_fine_run.png
Immagini : ~/grid_testing/out/live.png (aggiornata ogni secondo, si apre in VS Code e si aggiorna da sola),
           <data_ora>_fine_mapping.png (a fine MAPPING, anche se chiusa da IDLE) e _finale.png (alla chiusura con Ctrl+C); parametri save_dir, live_png_hz

La logica e' la stessa di griglia_offline.py e stalli.py (10/12). La classe GridCore non dipende da ROS,
cosi' si puo' provare anche offline (vedi test_core.py).
"""
import array, bisect, math
import numpy as np, cv2


# ----------------------------------------------------------------------------------------------- logica pura
class GridCore:
    def __init__(self, res=0.02, size=8.0, laser_x=0.28, rmax=4.0, k=240.0, x0=0.405,   # [17/12] k: media 245 (nodo) / 234,7 (lane detection)
                 body=(-0.15, 0.45, 0.14), min_hits=3):
        self.res, self.size, self.laser_x, self.rmax, self.k, self.x0 = res, size, laser_x, rmax, k, x0
        self.body, self.min_hits = body, min_hits
        self.N = int(round(size / res))
        self.odo_t, self.odo = [], []          # buffer odometria (t, x, y, yaw unwrapped)
        self.track = []
        self.fov = None
        self.c0 = None
        self.reset_pending = True

    # --- odometria
    def add_odom(self, t, x, y, yaw):
        if self.odo:
            yaw = self.odo[-1][2] + math.remainder(yaw - self.odo[-1][2], 2 * math.pi)
        self.odo_t.append(t); self.odo.append((x, y, yaw))
        if len(self.odo_t) > 4000:                       # ~200 s a 20 Hz
            del self.odo_t[:1000]; del self.odo[:1000]
        if self.reset_pending: self.reset(t)

    def pose(self, t):
        """Posa interpolata; None se t e' fuori dal buffer (piu' di 0.2 s oltre l'ultimo dato)."""
        if not self.odo_t or t < self.odo_t[0] or t > self.odo_t[-1] + 0.2: return None
        i = bisect.bisect_left(self.odo_t, t)
        if i >= len(self.odo_t): return self.odo[-1]
        if i == 0: return self.odo[0]
        t0, t1 = self.odo_t[i - 1], self.odo_t[i]; w = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        a, b = self.odo[i - 1], self.odo[i]
        return tuple(a[j] + w * (b[j] - a[j]) for j in range(3))

    # --- griglia
    def reset(self, t=None):
        p = self.pose(t) if t is not None else None
        if p is None and self.odo: p = self.odo[-1]
        if p is None: self.reset_pending = True; return
        self.c0 = np.array(p[:2]) - self.size / 2      # griglia fissa nel frame odom, centrata sulla posa
        self.lid = np.zeros((self.N, self.N), np.float32)
        self.hits = np.zeros((self.N, self.N), np.uint16)
        self.lin = np.zeros((self.N, self.N), np.float32)
        self.reset_pending = False

    def w2g(self, xy): return np.floor((xy - self.c0) / self.res).astype(np.int32)

    def add_scan(self, t, angle_min, angle_inc, ranges):
        if self.reset_pending: return False
        p = self.pose(t)
        if p is None: return False
        x, y, th = p; N = self.N
        rg = np.asarray(ranges, float); ang = angle_min + angle_inc * np.arange(len(rg))
        hit = np.isfinite(rg) & (rg > 0.12) & (rg < self.rmax); r = np.where(hit, rg, self.rmax)
        lx = self.laser_x + r * np.cos(ang); ly = r * np.sin(ang)
        bx0, bx1, by = self.body
        hit &= ~((lx > bx0) & (lx < bx1) & (np.abs(ly) < by))       # colpi sulla carrozzeria
        c, s = math.cos(th), math.sin(th)
        P = np.c_[x + lx * c - ly * s, y + lx * s + ly * c]
        o = self.w2g(np.array([[x + self.laser_x * c, y + self.laser_x * s]]))[0]; g = self.w2g(P)
        free = np.zeros((N, N), np.uint8)
        cv2.fillPoly(free, [np.vstack([o[None], g]).reshape(-1, 1, 2)], 1)
        gh = g[hit]; ok = (gh >= 0).all(1) & (gh < N).all(1); gh = gh[ok]
        occ = np.zeros((N, N), np.uint8); occ[gh[:, 1], gh[:, 0]] = 1
        occ = cv2.dilate(occ, np.ones((2, 2), np.uint8))
        free[occ > 0] = 0
        self.hits += occ
        self.lid += -0.4 * free + 0.85 * occ; np.clip(self.lid, -4, 4, out=self.lid)
        return True

    def set_fov(self, bgr):
        self.fov = bgr.max(2) > 0

    def add_mask(self, t, mask):
        if self.reset_pending: return False
        p = self.pose(t)
        if p is None: return False
        x, y, th = p; N = self.N; H, W = mask.shape
        if not hasattr(self, '_bev') or self._bev[0].shape != (H, W):
            vv, uu = np.mgrid[0:H, 0:W]
            self._bev = (self.x0 + (H - 1 - vv) / self.k, (W / 2 - uu) / self.k)
        bx, by = self._bev
        fov = self.fov if self.fov is not None and self.fov.shape == (H, W) else np.ones((H, W), bool)
        c, s = math.cos(th), math.sin(th)
        X = x + bx * c - by * s; Y = y + bx * s + by * c
        g = self.w2g(np.c_[X[fov], Y[fov]]); val = mask[fov] > 127
        ok = (g >= 0).all(1) & (g < N).all(1); g = g[ok]; val = val[ok]
        idx = g[:, 1] * N + g[:, 0]                       # media dei pixel BEV che cadono nella stessa cella
        upd = np.bincount(idx, weights=np.where(val, 0.9, -0.3), minlength=N * N).reshape(N, N)
        cnt = np.bincount(idx, minlength=N * N).reshape(N, N)
        self.lin += (upd / np.maximum(cnt, 1)).astype(np.float32); np.clip(self.lin, -4, 4, out=self.lin)
        return True

    def obstacles(self): return (self.hits >= self.min_hits) | (self.lid > 1.0)

    def grids_int8(self):
        """Valori nav_msgs/OccupancyGrid: 100 occupato/linea, 0 libero/visto, -1 ignoto."""
        o = np.full((self.N, self.N), -1, np.int8); o[self.lid < -0.5] = 0; o[self.obstacles()] = 100
        l = np.full((self.N, self.N), -1, np.int8); l[self.lin < -0.5] = 0; l[self.lin > 1.0] = 100
        return o, l

    # --- stalli
    def stalli(self, t_start, t_end, L=0.77, D=0.36, lane_half=0.18, margin=0.04, occ_min=0.015, obj_min=0.010):
        i0 = bisect.bisect_left(self.odo_t, t_start); i1 = bisect.bisect_right(self.odo_t, t_end)
        seg = np.array(self.odo[i0:max(i1, i0 + 2)])
        if len(seg) < 2: return [], None
        xr, yr = seg[0, 0], seg[0, 1]; d = seg[-1, :2] - seg[0, :2]
        psi = math.atan2(d[1], d[0]) if np.hypot(*d) > 0.3 else float(np.median(seg[:, 2]))
        N = self.N; gy, gx = np.mgrid[0:N, 0:N]
        CX = self.c0[0] + (gx + 0.5) * self.res - xr; CY = self.c0[1] + (gy + 0.5) * self.res - yr
        Sg = CX * math.cos(psi) + CY * math.sin(psi); Dg = -CX * math.sin(psi) + CY * math.cos(psi)
        smin, smax = -0.5, float(np.hypot(*d)) + 1.5
        lin = (self.lin > 1.0) & (Sg > smin) & (Sg < smax)
        obs = self.obstacles(); seen = (np.abs(self.lid) > 0.5) | obs
        out = []
        for side, sg in (('sx', 1), ('dx', -1)):
            h, e = np.histogram(sg * Dg[lin], bins=np.arange(0.08, 0.32, 0.01))
            edge = (e[np.argmax(h)] + 0.005) if h.max() > 10 else lane_half
            band = lin & (sg * Dg > edge + 0.08) & (sg * Dg < edge + D - 0.05)
            h, ed = np.histogram(Sg[band], bins=np.arange(smin, smax, 0.02)); h = np.convolve(h, [1, 2, 1], 'same')
            peaks = sorted([(ed[i] + 0.01, h[i]) for i in range(1, len(h) - 1)
                            if h[i] >= max(h[i - 1], h[i + 1]) and h[i] >= 6], key=lambda p: -p[1])
            sel = []
            for p, _ in peaks:
                if all(abs(p - q) > 0.3 for q in sel): sel.append(p)
            sel.sort(); used = -1e9
            for i, p in enumerate(sel):                  # coppie a ~L, anche non consecutive
                if p < used - 0.05: continue
                cand = [q for q in sel[i + 1:] if abs((q - p) - L) < 0.2]
                if not cand: continue
                q = min(cand, key=lambda q: abs((q - p) - L)); used = q
                inside = (Sg > p + margin) & (Sg < q - margin) & (sg * Dg > edge + margin) & (sg * Dg < edge + D - margin)
                n = max(int(inside.sum()), 1); cov = (seen & inside).sum() / n
                occ_area = (obs & inside).sum() * self.res ** 2
                k, lab, st, _ = cv2.connectedComponentsWithStats((obs & inside).astype(np.uint8), 8)
                big = st[1:, 4].max() * self.res ** 2 if k > 1 else 0.0
                # [17/12] soglie: erano 40/20 cm2 (falso positivo run05, 60 cm2); auto parcheggiate 392-624 cm2
                stato = 'OCCUPATO' if (occ_area >= occ_min and big >= obj_min) else ('LIBERO' if cov >= 0.6 else 'SCONOSCIUTO')
                corners = []
                for (ss, dd) in ((p, sg * edge), (q, sg * edge), (q, sg * (edge + D)), (p, sg * (edge + D))):
                    corners.append((xr + ss * math.cos(psi) - dd * math.sin(psi), yr + ss * math.sin(psi) + dd * math.cos(psi)))
                out.append(dict(lato=side, s0=p, s1=q, copertura=cov, area_occ_cm2=occ_area * 1e4, stato=stato, corners=corners))
        return out, (xr, yr, psi)


    def render(self, stalli=None, Z=3):
        """Immagine di riepilogo: bianco libero, grigio ignoto, rosso ostacoli, blu linee, verde traiettoria,
        rettangoli degli stalli (verde LIBERO, rosso OCCUPATO, arancio SCONOSCIUTO). Nord = +y odom."""
        N = self.N; img = np.full((N, N, 3), 205, np.uint8)
        img[self.lid < -0.5] = 255; img[self.lin > 1.0] = (255, 150, 40); img[self.obstacles()] = (0, 0, 220)
        if len(self.track) > 1:
            tr = self.w2g(np.array(self.track)); cv2.polylines(img, [tr.reshape(-1, 1, 2)], False, (0, 170, 0), 1)
        big = cv2.resize(cv2.flip(img, 0), None, fx=Z, fy=Z, interpolation=cv2.INTER_NEAREST)
        col = {'LIBERO': (0, 190, 0), 'OCCUPATO': (0, 0, 255), 'SCONOSCIUTO': (0, 200, 255)}
        for st in stalli or []:
            g = (np.array(st['corners']) - self.c0) / self.res; g[:, 1] = N - g[:, 1]; g = (g * Z).astype(np.int32)
            cv2.polylines(big, [g.reshape(-1, 1, 2)], True, col[st['stato']], 3)
            c = g.mean(0).astype(int)
            cv2.putText(big, '%s %s' % (st['lato'], st['stato']), (c[0] - 50, c[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col[st['stato']], 2, cv2.LINE_AA)
        cv2.putText(big, 'rosso=ostacolo LiDAR  blu=linee  verde=traiettoria  cella %d cm  lato %.0f m' % (self.res * 100, self.size),
                    (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        return big


# ----------------------------------------------------------------------------------------------- nodo ROS2
def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, Image
    from nav_msgs.msg import Odometry, OccupancyGrid
    from std_msgs.msg import String, Bool
    from visualization_msgs.msg import Marker, MarkerArray
    from geometry_msgs.msg import Point

    class OccupancyGridNode(Node):
        def __init__(self):
            super().__init__('occupancy_grid_node')
            P = lambda n, v: self.declare_parameter(n, v).value
            self.active = False
            self.t_end = None          # [16/12] fine finestra: primo stato dopo MAPPING
            self.end_state = ''        # [16/12b] stato che ha chiuso MAPPING
            self.core = GridCore(res=P('res', 0.02), size=P('size', 8.0), laser_x=P('laser_x', 0.28),
                                 rmax=P('rmax', 4.0), k=P('bev_px_per_m', 240.0), x0=P('bev_x0', 0.405),
                                 min_hits=P('min_hits', 3))
            self.scan_dt = P('scan_dt', -0.10)        # stamp /scan = fine scansione
            self.cam_latency = P('cam_latency', 0.62) # BEV: stamp=0 -> ricezione - latenza (misurata 0.60-0.64 s su run05,06,09,10)
            self.L, self.D = P('stallo_L', 0.77), P('stallo_D', 0.36)
            self.occ_min = P('occ_min_cm2', 150.0) * 1e-4   # [17/12] area occupata minima nello stallo
            self.obj_min = P('obj_min_cm2', 100.0) * 1e-4   # [17/12] oggetto (componente connessa) minimo
            self.odom_frame = P('odom_frame', 'odom')
            # [16/12] dopo la fine di MAPPING si accettano ancora per tail_s i dati con stamp <= fine MAPPING
            # (maschere in arrivo con 0.62 s di ritardo, scan con 0.1 s), poi si congela e si calcolano gli stalli
            self.tail_s = P('tail_s', self.cam_latency + 0.2)
            self.create_timer(0.05, self.check_end)
            # [16/12b] stalli anche DURANTE MAPPING, ricalcolati ogni stalli_live_s (0 = solo a fine MAPPING)
            sl = P('stalli_live_s', 1.0)
            if sl > 0: self.create_timer(sl, self.stalli_live)
            import os, time as _tm
            self.save_dir = os.path.expanduser(P('save_dir', '~/grid_testing/out')); os.makedirs(self.save_dir, exist_ok=True)
            self.run_tag = _tm.strftime('%Y%m%d_%H%M%S'); self.last_stalli = []
            self.t_mapping = None
            self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)   # [16/12c] coda corta: odometria sempre fresca anche sotto carico
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.create_subscription(Image, '/mask_frame_topic', self.on_mask, qos_profile_sensor_data)
            self.create_subscription(Image, '/perspective_ROI_frame_topic', self.on_roi, qos_profile_sensor_data)
            self.create_subscription(String, '/parking_sub_state', self.on_state, 10)
            self.create_subscription(Bool, '/sw_enabled', self.on_enable, 10)   # ON = nuovo run, OFF = salva immagine
            self.enabled = None
            self.pub_obs = self.create_publisher(OccupancyGrid, '/grid/obstacles', 1)
            self.pub_lin = self.create_publisher(OccupancyGrid, '/grid/lines', 1)
            self.pub_st = self.create_publisher(MarkerArray, '/grid/stalli', 1)
            self.pub_sti = self.create_publisher(String, '/grid/stalli_info', 10)
            self.pub_img = self.create_publisher(Image, '/grid/image', 1)   # stessa immagine di live.png
            self.Image = Image
            self.create_timer(1.0 / P('publish_hz', 5.0), self.publish)
            live_hz = P('live_png_hz', 1.0)        # immagine live sovrascritta: <save_dir>/live.png (0 = disattiva)
            if live_hz > 0: self.create_timer(1.0 / live_hz, self.save_live)
            self.Marker, self.MarkerArray, self.Point, self.OccupancyGrid, self.String = Marker, MarkerArray, Point, OccupancyGrid, String
            self.tmax = 0.0; self.n_scan = self.n_mask = 0; self.drop_scan = self.drop_mask = 0
            self.create_timer(5.0, self.diag)   # [16/12c] diagnostica ogni 5 s durante MAPPING
            self.get_logger().info('occupancy_grid_node avviato (cam_latency=%.2f s)' % self.cam_latency)

        def now(self): return self.get_clock().now().nanoseconds * 1e-9

        @staticmethod
        def stamp(h): return h.stamp.sec + h.stamp.nanosec * 1e-9

        def on_odom(self, m):
            pos = m.pose.pose.position
            if self.in_window(self.stamp(m.header)):
                self.core.track.append((pos.x, pos.y))
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            pending = self.core.reset_pending
            self.core.add_odom(self.stamp(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw)

            if pending and not self.core.reset_pending:
                self.publish()
                self.save_live()

        def on_scan(self, m):
            if not self.in_window(self.stamp(m.header) + self.scan_dt):
                return
            t0 = time_ns()
            if self.core.add_scan(self.stamp(m.header) + self.scan_dt, m.angle_min, m.angle_increment, m.ranges):
                self.n_scan += 1; self.tmax = max(self.tmax, (time_ns() - t0) * 1e-6)
            else: self.drop_scan += 1

        def on_roi(self, m):
            if self.core.fov is None and m.encoding == 'bgr8':
                self.core.set_fov(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3))

        def on_mask(self, m):
            t = self.stamp(m.header)
            if t == 0.0: t = self.now() - self.cam_latency           # stamp vuoto dalla lane detection
            if not self.in_window(t):
                return
            mk = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width]
            if self.core.add_mask(t, mk): self.n_mask += 1
            else: self.drop_mask += 1

        def diag(self):
            """[16/12c] scan/maschere integrati e scartati (posa non disponibile) e ritardo dell'odometria."""
            if not self.active: return
            lag = self.now() - self.core.odo_t[-1] if self.core.odo_t else float('nan')
            self.get_logger().info('diag: scan ok %d scartati %d | maschere ok %d scartate %d | ritardo odom %.2f s'
                                   % (self.n_scan, self.drop_scan, self.n_mask, self.drop_mask, lag))

        def in_window(self, t):
            return self.active and t >= self.t_mapping and (self.t_end is None or t <= self.t_end)

        def check_end(self):
            """[16/12] chiude la finestra tail_s secondi dopo la fine di MAPPING e calcola gli stalli definitivi,
            qualunque sia lo stato che chiude MAPPING (MAPPING_DONE se c'e' uno slot libero, IDLE se la FSM
            abortisce perche' sono tutti occupati o la zona e' finita)."""
            if not self.active or self.t_end is None or self.now() < self.t_end + self.tail_s:
                return
            self.active = False
            self.get_logger().info('fine accumulo (scan %d, maschere %d)' % (self.n_scan, self.n_mask))
            if self.t_mapping is not None:
                start, self.t_mapping = self.t_mapping, None
                if not self.core.reset_pending:
                    st, _ = self.core.stalli(start, self.t_end, L=self.L, D=self.D, occ_min=self.occ_min, obj_min=self.obj_min)
                    self.get_logger().info('fine MAPPING (%s): stalli definitivi' % self.end_state)
                    self.publish_stalli(st, final=True)
            self.publish()
            self.save_live()

        def stalli_live(self):
            """[16/12b] classificazione provvisoria durante MAPPING (su quanto visto finora)."""
            if not self.active or self.t_end is not None or self.t_mapping is None or self.core.reset_pending:
                return
            st, _ = self.core.stalli(self.t_mapping, self.now(), L=self.L, D=self.D, occ_min=self.occ_min, obj_min=self.obj_min)
            self.publish_stalli(st, final=False)

        def clear_grid(self, t):
            self.active = False
            self.t_end = None
            self.t_mapping = None
            self.last_stalli = []
            self.core.track.clear()
            self.n_scan = self.n_mask = 0; self.drop_scan = self.drop_mask = 0
            self.tmax = 0.0
            self.core.reset(t)
            ma = self.MarkerArray()
            marker = self.Marker()
            marker.action = self.Marker.DELETEALL
            ma.markers.append(marker)
            self.pub_st.publish(ma)
            self.pub_sti.publish(self.String(data=""))
            self.publish()
            self.save_live()

        def on_enable(self, m):
            if m.data == self.enabled:
                return
            prev, self.enabled = self.enabled, m.data
            self.active = False
            if self.enabled:
                from datetime import datetime
                self.run_tag = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                self.clear_grid(self.now())
                self.core.odo.clear()
                self.core.odo_t.clear()
                self.get_logger().info("ENABLE ON: nuova run, attesa MAPPING")
            elif prev:
                self.save_png("fine_run")

        def on_state(self, m):
            if self.enabled is False:      # [16/12] None = /sw_enabled mai ricevuto (nodo avviato dopo, bag a meta'): si procede
                return
            state = m.data.strip()
            t = self.now()
            if state == "MAPPING":
                if self.active:
                    return
                self.clear_grid(t)
                self.t_mapping = t
                self.active = True
                self.get_logger().info("MAPPING: accumulo attivo")
            elif self.active and self.t_end is None:
                self.t_end = t             # [16/12] la finestra resta aperta altri tail_s per i dati in ritardo
                self.end_state = state     # [16/12b] MAPPING_DONE o IDLE (abort: tutti occupati / zona finita)

        def save_png(self, nome):
            if self.core.reset_pending: return
            import os
            p = os.path.join(self.save_dir, '%s_%s.png' % (self.run_tag, nome))
            cv2.imwrite(p, self.core.render(self.last_stalli)); self.get_logger().info('immagine salvata: ' + p)

        def save_live(self):
            if self.core.reset_pending: return
            import os
            p = os.path.join(self.save_dir, 'live.png'); tmp = os.path.join(self.save_dir, '.live_tmp.png')
            img = self.core.render(self.last_stalli, Z=2)
            cv2.imwrite(tmp, img); os.replace(tmp, p)   # scrittura atomica
            m = self.Image(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = self.odom_frame
            m.height, m.width = img.shape[:2]; m.encoding = 'bgr8'; m.step = img.shape[1] * 3; m.data = img.tobytes()
            self.pub_img.publish(m)

        def grid_msg(self, arr):
            g = self.OccupancyGrid(); g.header.frame_id = self.odom_frame; g.header.stamp = self.get_clock().now().to_msg()
            g.info.resolution = float(self.core.res); g.info.width = g.info.height = self.core.N
            g.info.origin.position.x, g.info.origin.position.y = float(self.core.c0[0]), float(self.core.c0[1])
            g.info.origin.orientation.w = 1.0; g.data = array.array('b', arr.ravel().tobytes()); return g   # [16/12c] .tolist() costava ~100 ms a messaggio (controllo elemento per elemento)

        def publish(self):
            if self.core.reset_pending: return
            o, l = self.core.grids_int8()
            self.pub_obs.publish(self.grid_msg(o)); self.pub_lin.publish(self.grid_msg(l))

        def publish_stalli(self, st, final=True):
            ma = self.MarkerArray(); col = {'LIBERO': (0., .8, 0.), 'OCCUPATO': (1., 0., 0.), 'SCONOSCIUTO': (1., .7, 0.)}
            d = self.Marker(); d.action = self.Marker.DELETEALL; ma.markers.append(d)
            for i, s in enumerate(st):
                mk = self.Marker(); mk.header.frame_id = self.odom_frame; mk.ns = 'stalli'; mk.id = i
                mk.type = self.Marker.LINE_STRIP; mk.scale.x = 0.02; mk.color.a = 1.0
                mk.color.r, mk.color.g, mk.color.b = col[s['stato']]
                mk.points = [self.Point(x=float(x), y=float(y), z=0.0) for x, y in s['corners'] + s['corners'][:1]]
                ma.markers.append(mk)
                txt = '%s s=[%.2f,%.2f] copertura %.0f%% area_occ %.0f cm2 -> %s' % (s['lato'], s['s0'], s['s1'], s['copertura'] * 100, s['area_occ_cm2'], s['stato'])
                if final:
                    self.pub_sti.publish(self.String(data=txt)); self.get_logger().info('stallo ' + txt)
            self.last_stalli = st; self.pub_st.publish(ma)
            if not final: return
            if not st: self.get_logger().warn('fine MAPPING: nessuno stallo trovato')
            self.save_png('fine_mapping')
            self.get_logger().info('scan integrati %d, maschere %d, tempo max per scan %.1f ms' % (self.n_scan, self.n_mask, self.tmax))

    from time import perf_counter_ns as _t
    global time_ns; time_ns = _t
    rclpy.init(); n = OccupancyGridNode()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    try: n.save_png('finale')
    except Exception as e: print('salvataggio finale non riuscito:', e)
    n.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
