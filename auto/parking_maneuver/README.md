# parking_maneuver

Pacchetto ROS 2 (Python) del parcheggio in parallelo: cerca uno stallo libero avanzando lungo la corsia, poi esegue la manovra a tre archi e, dopo una sosta, esce.

## Nodi

| Nodo | Cosa fa |
|---|---|
| `parking_fsm` | Mappatura: avanza a `mapping_vel`, registra le linee trasversali (`/horizontal_line_dist`) e gli ostacoli ai lati (raggi LiDAR a ±90°). Per ogni coppia di linee valuta lo stallo a destra e a sinistra; il primo libero va su `/parking_input`. Uno stallo è libero se è libero sia per il LiDAR sia per la griglia (`/grid/obstacles`). |
| `parking_executioner` | Esegue la sequenza di segmenti calcolata da `park_geometry.py` con i parametri del YAML e pubblica `{vel, radius}` su `/parking_motion_control`. Prima della prima retromarcia simula gli archi con l'ingombro dell'auto e annulla la manovra (con unlock) se l'auto supererebbe il fondo dello stallo o se l'area attraversata contiene ostacoli della griglia (parametri `entry_check_*`, `footprint_*`). |
| `occupancy_grid_node` | Griglia di occupazione durante MAPPING (LiDAR log-odds + linee dalla maschera BEV) e stato degli stalli: LIBERO, OCCUPATO o SCONOSCIUTO. |
| `parking_obstacle_monitor` | Solo nello stato `parking`: ostacolo davanti al paraurti entro 0,10 m. L'executioner mette in pausa il segmento corrente. |

Il nodo parte quando `/current_state` vale `parking`. Se lo stato cambia durante la mappatura o la manovra, la macchina si ferma e torna in IDLE.

## Stati

`parking_fsm`: IDLE → MAPPING → MAPPING_DONE. Torna in IDLE senza parcheggiare se:
- ha valutato `n_slot_pairs` coppie di linee senza trovare uno stallo libero;
- ha superato la distanza massima (`first_line + n_slot_pairs * slot_length_m + extra_mapping_dist_m`, oppure `max_mapping_dist_m` prima della prima linea);
- la zona parcheggi è finita: il tratteggio della corsia diventa linea continua (`zone_end_*`).

`parking_executioner` (pubblicati su `/parking_sub_state` con prefisso `ENTER_` o `EXIT_`):

```
entrata: POSITIONING, PRE_STEER_1, ARC_1 (retro), PRE_STEER_2, ARC_2 (retro), PRE_STEER_3, ARC_3 (avanti), PARKED
uscita:  PRE_STEER_1, ARC_OUT_1 (retro), PRE_STEER_2, ARC_OUT_2, PRE_STEER_3, ARC_OUT_3, EXIT_CLEAR, EXIT_DONE
```

- Gli archi finiscono quando lo yaw relativo raggiunge `theta1`, `theta2` o 0.
- POSITIONING ed EXIT_CLEAR finiscono a una distanza (`x_start`, `x_clear`) e usano il raggio del lane keeping.
- Nei PRE_STEER l'auto è ferma e il servo si porta al raggio dell'arco successivo.
- Alla fine dell'uscita il nodo pubblica `/unlock_decision` e la macchina torna in `lane_keeping`.

Il motivo della scelta di archi a raggio costante al posto di una Bézier è in `docs/manovra_ad_archi.md`.

Frame locale della manovra: origine sulla prima linea dello stallo, x nel verso di marcia, y a sinistra. La distanza è integrata dalla velocità degli encoder moltiplicata per `ODOM_SCALE = 0.974`; lo yaw viene dall'EKF.

## Topic

| Topic | Tipo | Ruolo |
|---|---|---|
| `/current_state` | String | ingresso: `parking` attiva i nodi |
| `/horizontal_line_dist` | Float64 | ingresso: distanza della linea trasversale dal muso |
| `/scan` | LaserScan | ingresso: LiDAR LD19 |
| `/mask_frame_topic` | Image | ingresso: maschera BEV delle linee (griglia, fine zona) |
| `/odometry/filtered` | Odometry | ingresso: posa e yaw dall'EKF |
| `/custom_vehicle_telemetry` | VehicleTelemetry | ingresso: velocità dagli encoder |
| `/lanekeeping/cmd_vel` | Twist | ingresso: raggio del lane keeping (`angular.z`) |
| `/parking_input` | ParkingInput | da `parking_fsm` a `parking_executioner`: `line1_m`, `line2_m`, `car_x_m`, `park_right` |
| `/parking_motion_control` | MotionControl | uscita: `vel` [m/s], `radius` [m] (> 0 sinistra, < 0 destra, ≥ 9 dritto) |
| `/parking_sub_state` | String | uscita: stato corrente |
| `/lock_decision`, `/unlock_decision` | String, Bool | blocco e sblocco della decisione `parking` nel `behavior_node` |
| `/parking_obstacle_front` | Bool | da `parking_obstacle_monitor` a `parking_executioner` |
| `/grid/obstacles`, `/grid/lines`, `/grid/stalli`, `/grid/stalli_info`, `/grid/image` | | uscite di `occupancy_grid_node` |

## Parametri

Tutti in `config/parking_params.yaml`, commentati. Quelli che si toccano più spesso:
- `parking_fsm`: `mapping_vel`, `obstacle_threshold` (0,45 m), `obstacle_start_confirmations`, `n_slot_pairs`, `slot_length_m`, `grid_*` (uso della griglia nella decisione);
- `parking_executioner`: `park_vel`, `enter_{right,left}_{x_start,theta1_deg,theta2_deg,R1,R2,R3}`, `exit_{right,left}_*`, `pos_tol`, `yaw_tol_deg`, `tau_servo`;
- `occupancy_grid_node`: `occ_min_cm2`, `obj_min_cm2` (area minima per dire OCCUPATO), `stallo_L`, `stallo_D`.

Per l'entrata: se l'auto entra corta (vicina alla linea posteriore) aumentare `x_start`, se entra lunga ridurlo; `theta1` decide quanto entra in obliquo.

## Avvio

```bash
colcon build --symlink-install --packages-select parking_maneuver
ros2 launch parking_maneuver parking.launch.py
```

Di solito il pacchetto parte dal bringup del veicolo. Argomenti del launch: `mapping_vel`, `positioning_vel`, `park_vel`, `enable_pre_steer`, `occupancy_grid` (false per non avviare la griglia). Richiede `custom_msgs` dello stack del veicolo.

## Verifica

```bash
ros2 topic echo /parking_sub_state
ros2 topic echo /parking_motion_control
ros2 topic echo /grid/stalli_info
```

`scripts/plot_parking_trajectory.py` disegna la traiettoria ideale a partire dal YAML (`--side left`, `--no-exit`, `--save file.png`). `test/test_park_geometry.py` controlla le sequenze di segmenti.
