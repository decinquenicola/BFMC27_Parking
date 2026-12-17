# Parking — Pausa per ostacolo (LD19 + VLX) con hazard lights

## Obiettivo

Durante la manovra di parcheggio (`ENTERING`/`EXITING`), se un ostacolo
appare nella direzione di marcia, la macchina:

1. ferma il segmento in esecuzione (vel=0, servo invariato);
2. accende le quattro frecce;
3. ripende esattamente dallo stesso punto quando l'ostacolo è rimosso.

La FSM resta sempre in `parking`: nessun cambio di `/current_state`,
nessun abort, nessuna modifica al lock decisionale. Tutta l'integrazione
avviene tramite topic paralleli.

## Architettura

```
LD19  /scan           ─┐                              ┌→ /parking_obstacle_front (Bool)
                       ├→ prediction_making (gated)  ─┤
VLX   /lidar/back     ─┘  by /current_state=='parking' └→ /parking_obstacle_rear  (Bool)
                                                              │
                                                              ▼
                                      parking_executioner
                                          ├── freeze segmento (vel=0, radius corrente)
                                          └→ /parking_paused (Bool)
                                                      │
                                                      ▼
                                          lights_controller
                                                      │
                                                      └→ /lights/signal = 3 (HAZARD)
                                                              │
                                                              ▼
                                                      Zephyr (invariato)
                                                      → quattro frecce
```

Zephyr **non viene toccato**: gestisce già il valore HAZARD via
`/lights/signal` (UInt8 = 3). La FSM principale e il `prediction_handler`
non vedono questi topic.

## Nuovi topic

| Topic                       | Tipo               | Pub                     | Sub                  | Note |
| --------------------------- | ------------------ | ----------------------- | -------------------- | ---- |
| `/parking_obstacle_front`   | `std_msgs/Bool`    | `prediction_making`     | `parking_executioner`| True = ostacolo nel cono frontale |
| `/parking_obstacle_rear`    | `std_msgs/Bool`    | `prediction_making`     | `parking_executioner`| True = ostacolo dietro |
| `/parking_paused`           | `std_msgs/Bool`    | `parking_executioner`   | `lights_controller`  | True = manovra in pausa |

## Geometria di detection

### Frontale (LD19 `/scan`)
- LD19 a `lidar_offset_x` da `base_footprint` (0,32 m).
- Paraurti frontale a **+0.04 m** dal centro LD19 (dato hardware misurato).
- Paraurti rettangolare, semilarghezza **0.10 m**.
- Cono ±20° intorno a 0° (avanti).
- Per ogni beam nel cono: `x = r·cos(θ)`, `y = r·sin(θ)`.
- Filtro laterale: scartati i beam con `|y| > W_half` (default 0.12 m).
- Trigger: `min(x) ≤ 0.06 m` → corrisponde a ~2 cm prima del paraurti.
- Release (isteresi): `min(x) ≥ 0.10 m`.
- Conferma temporale: 2 cicli sotto soglia per triggerare, 3 sopra per rilasciare.

### Posteriore (VLX `/lidar/back`, `sensor_msgs/Range`)
- VLX al pelo del retro scocca → `range` = distanza diretta dal paraurti.
- Trigger: `range ≤ 0.06 m`.
- Release: `range ≥ 0.10 m`.
- Stessa conferma temporale.
- Valori fuori `[min_range, max_range]` o NaN/Inf trattati come "libero".

I lidar laterali (`/lidar/left`, `/lidar/right`) sono ignorati: guardano
fianchi e non interessano per il collision avoidance del parking.

## Parametri ROS (in `prediction_making`)

| Parametro                          | Default | Significato |
| ---------------------------------- | ------- | ----------- |
| `parking_front_cone_deg`           | 20.0    | Semi-apertura cono frontale (°) |
| `parking_w_half_m`                 | 0.12    | Semilarghezza corridoio (m) — paraurti + margine |
| `parking_front_trigger_m`          | 0.06    | Soglia trigger frontale (m, in `x` lidar) |
| `parking_front_release_m`          | 0.10    | Soglia release frontale (m) |
| `parking_rear_trigger_m`           | 0.06    | Soglia trigger posteriore (m, range diretto) |
| `parking_rear_release_m`           | 0.10    | Soglia release posteriore (m) |
| `parking_obs_trigger_count`        | 2       | Cicli consecutivi per attivare |
| `parking_obs_release_count`        | 3       | Cicli consecutivi per disattivare |

## Comportamento in pausa

Nel `_control_loop` del `parking_executioner`, prima del gate
anti-inversione, viene chiamato `_should_pause(seg)`:

- `seg.vel > 0` (avanti) → pausa se `obs_front` è True.
- `seg.vel < 0` (indietro) → pausa se `obs_rear` è True.
- `seg.vel == 0` (PRE_STEER) → mai in pausa (il servo deve potersi
  pre-posizionare anche a contatto).

In pausa:
- Si pubblica `MotionControl(vel=0, radius=segment_effective_radius)`.
  Il servo mantiene la posizione del segmento → ripresa pulita.
- Non si avanza l'indice del segmento.
- Non si chiama `_segment_trigger_reached`.
- I trigger `X_LOCAL`/`YAW_REL` sono pose-based: con `vel=0` la posa è
  ferma, quindi non si attiveranno spurianamente.
- `_seg_start_time` resta valido: i trigger `TIME_ELAPSED` esistono solo
  per `PRE_STEER` (vel=0), quindi non interferiscono.

`/parking_paused` viene pubblicato su transizione (edge-triggered),
e forzato a `False` in `_abort` e `_reset_to_idle`.

## File modificati

### 1. `src/decision_making/decision_making/prediction_making.py`
- Aggiunti import: `LaserScan`, `Range` da `sensor_msgs.msg`.
- Aggiunti parametri ROS, stato di detection, sub `/scan` + `/lidar/back`
  + `/current_state`, pub `/parking_obstacle_front` +
  `/parking_obstacle_rear`.
- Aggiunti callback `_pk_state_cb`, `_pk_scan_cb`, `_pk_rear_cb`, e
  helper `_pk_update_flag` (isteresi + conferma temporale).
- La logica è gated: nessun overhead quando `/current_state != 'parking'`.

### 2. `src/parking_maneuver/parking_maneuver/parking_executioner.py`
- Aggiunti flag di runtime `_obs_front`, `_obs_rear`, `_is_paused`.
- Sub `/parking_obstacle_front` e `/parking_obstacle_rear`.
- Pub `/parking_paused` (pubblicato `False` all'avvio).
- Aggiunti `_cb_obs_front`, `_cb_obs_rear`, `_should_pause`, `_set_paused`.
- Inserito blocco di pausa nel `_control_loop` prima del gate
  anti-inversione.
- `_abort` e `_reset_to_idle` ora resettano `_is_paused` (e quindi
  spengono le hazard) alla terminazione.

### 3. `src/vehicle_lights/vehicle_lights/lights_controller.py`
- Aggiunto import `Bool`.
- Aggiunto flag `self.parking_paused`.
- Sub `/parking_paused` con callback `_parking_paused_cb` che chiama
  `_recompute()`.
- Modificata condizione hazard: `joypad_control OR parking_paused`.
- Aggiornato docstring iniziale.

### Zephyr
**Nessuna modifica.** Il firmware gestisce già `/lights/signal = 3` come
HAZARD.

## Build e test

```bash
colcon build --symlink-install --packages-select \
    decision_making parking_maneuver vehicle_lights
source install/setup.bash
```

Test funzionale (banco):
1. Lanciare la pila completa (`ros2 launch bringup bringup.launch.py`).
2. Attivare il parking come al solito.
3. Mettere un oggetto davanti durante un arco in avanti → la macchina
   deve fermarsi, le frecce devono accendersi, e `ros2 topic echo
   /parking_paused` deve mostrare `data: true`.
4. Rimuovere l'oggetto → riprende l'arco dallo stesso punto, frecce
   spente.
5. Stesso test in retromarcia per il VLX.

Tuning empirico delle soglie:
- Mettere la macchina contro un ostacolo, leggere `min(x)` (front) o
  `range` (rear) dai log di `prediction_making` (`[PARK_OBS]`).
- Settare `parking_front_trigger_m` = valore_letto + ~0.01 m di margine.
- `release` ≈ `trigger + 0.04 m` per evitare singhiozzi.

## Portabilità su altro workspace

Le tre modifiche sono indipendenti tra loro: se il workspace di
destinazione ha gli stessi nodi (`prediction_making`, `parking_executioner`,
`lights_controller`) basta replicare i blocchi marcati con
`PARKING OBSTACLE DETECTION` / `Pausa per ostacolo` / `parking_paused`
nei rispettivi file.

Prerequisiti runtime nel workspace target:
- `/scan` di tipo `sensor_msgs/LaserScan` (LD19 driver standard).
- `/lidar/back` di tipo `sensor_msgs/Range` (firmware Zephyr VL53L1X
  posteriore — vedi `zephyr-tof-lights-rp2040/src/microros/microros_thread.c`).
- `parking_executioner` con sequenza di `Segment` (vel con segno).
- `lights_controller` che pubblica su `/lights/signal` con codici
  `0/1/2/3` (none/left/right/hazard).

Se uno di questi manca, andrà adattata la sorgente dati o lo
sink delle frecce, ma la struttura dei tre topic paralleli rimane
identica.

## Note di sicurezza

- Le soglie sono volutamente *strette* (~quasi contatto). Lo scopo è
  fermare prima dell'impatto, non un emergency stop conservativo.
- Per un comportamento più cauto basta aumentare
  `parking_front_trigger_m` / `parking_rear_trigger_m` via parametri
  ROS, senza ricompilare.
- La detection è disattivata per costruzione fuori da `parking`: non
  interferisce con `lane_keeping` o `drive`.
