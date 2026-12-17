# auto/parking_maneuver – pacchetto ROS 2 del parcheggio

Il pacchetto che gira sull'auto, nello stato del 17/12/2026. Rispetto alla versione di partenza contiene:
- **Fine zona parcheggi da tratteggio** (`parking_fsm.py`): durante MAPPING conta i trattini nella maschera BEV. Con una media mobile di 1 s ≥ 8 la regola si arma; con ≤ 3 per 0,30 m la mappatura si chiude. Parametri `zone_end_*`.
- **`occupancy_grid_node`**:
  - griglia LiDAR + linee accumulata solo durante MAPPING;
  - stalli provvisori ogni secondo e definitivi a fine MAPPING (anche se la mappatura si chiude con IDLE);
  - soglie di occupazione `occ_min_cm2` = 150 e `obj_min_cm2` = 100;
  - scala BEV `bev_px_per_m` = 240;
  - avvio da `parking.launch.py` (argomento `occupancy_grid:=false` per escluderlo).

## Compilazione
```bash
colcon build --symlink-install --packages-select parking_maneuver
```
Richiede `custom_msgs` (ParkingInput, MotionControl) dello stack del veicolo.
