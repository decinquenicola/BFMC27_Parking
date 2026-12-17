# Bag del 10/12/2026 (auto 2) – cosa c'è e cosa fa la macchina

## Script
- `fasi_manovra.py <bag>...`: per ogni fase della FSM di parcheggio riporta durata, distanza con segno, sterzo e variazione di yaw. Risultati in `fasi_manovra.txt`.
- `curvatura_reale.py <bag>...`: curvatura reale in funzione dello sterzo (yaw IMU / distanza da encoder). Risultati in `curvatura_reale.txt`.
- `perception/griglia/` (spostato il 17/12): `stalli.py`, `griglia_offline.py`: lavoro del team. Griglia LiDAR (log-odds) più linee BEV, poi stalli LIBERO/OCCUPATO/SCONOSCIUTO. Output in `perception/griglia/out*/`.

## Come lavora la macchina (ricostruito dalle bag, senza il codice)
1. **Stati:** `lane_keeping` → `parking`, poi gli stati di `/parking_sub_state`:
   - MAPPING: circa 1,5 m in avanti a 0,20 m/s;
   - MAPPING_DONE;
   - ENTER_POSITIONING: circa 0,35 m in avanti;
   - ENTER_ARC_1/2/3, poi PARKED;
   - EXIT_ARC_OUT_1/2/3, poi `lane_keeping`.
2. **Uscita della percezione:** `/parking_input` (custom_msgs/ParkingInput) con `line1_m`, `line2_m` (linee trasversali dello stallo scelto, lungo strada), `car_x_m` e `park_right`. Nella run10 sceglie lo stallo 2 (line1 = 1,525) perché l'1 è occupato.
3. **Comando:** `/parking_motion_control` → `/motion_control`, tipo custom_msgs/MotionControl {vel, radius}, a circa 32 Hz.
   - ARC_1: retro, R = 0,65;
   - ARC_2: retro, R = 0,65 di segno opposto;
   - ARC_3: avanti, R = 0,65 (la correzione).
   Quindi la baseline è **retro a S + un tratto in avanti**: 0,58–0,63 m, poi 0,34–0,42 m, poi 0,13–0,16 m.
4. **Sterzo:** il servo satura a circa ±20°. Il raggio comandato di 0,65 m non viene raggiunto: la curvatura reale vale circa 1,13–1,16 1/m a sinistra (R circa 0,87 m) e circa 1,43 1/m a destra (R circa 0,70 m).
   Le finestre misurate sono poche (23), quindi è una stima da confermare con più dati.

## Interfaccia per un nostro planner
Il comando della macchina è {vel, radius}. Un piano con κ(s) si traduce in `radius = 1/κ` e `vel = ±0,15`, eseguito a distanza percorsa.
