# auto

`parking_maneuver/` è il pacchetto ROS 2 del parcheggio così come gira sull'auto (descrizione in `parking_maneuver/README.md`). Rispetto alla versione di partenza del team:
- `parking_fsm` chiude la mappatura quando il tratteggio della corsia diventa linea continua (parametri `zone_end_*`);
- `parking_fsm` sceglie uno stallo solo se è libero anche per la griglia di occupazione (parametri `grid_*`), oltre che per i raggi LiDAR laterali;
- `occupancy_grid_node` accumula la griglia solo durante MAPPING, pubblica gli stalli provvisori ogni secondo e quelli definitivi a fine mappatura; uno stallo è OCCUPATO da 4 cm² di celle occupate (`occ_min_cm2`, `obj_min_cm2`).

Compilazione sull'auto:
```bash
colcon build --symlink-install --packages-select parking_maneuver
```
