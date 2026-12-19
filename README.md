# BFMC27 Parking

Progetto del corso *Dynamics and Control of Intelligent Robots and Vehicles* (UNIVPM), basato sulla piattaforma della Bosch Future Mobility Challenge. L'auto è in scala 1:10 con sterzo Ackermann: Jetson Orin Nano, ROS 2 Humble, STM32, LiDAR LD19, IMU BNO055 e camera con vista dall'alto (BEV).

L'obiettivo è il parcheggio in parallelo in retromarcia, "a S", in stalli liberi o occupati, con ostacoli, tolleranze ridotte e il minor numero di correzioni.

## Struttura

| Cartella | Contenuto |
|---|---|
| `perception/griglia/` | Griglia di occupazione (LiDAR log-odds + linee dalla maschera BEV) e classificazione degli stalli LIBERO / OCCUPATO / SCONOSCIUTO; `verifica_nodo.py` esegue offline sulle bag la logica del nodo ROS 2 |
| `perception/allineamento_bev/` | Allineamento di frame BEV consecutivi (pre-allineamento da odometria + phaseCorrelate) e costruzione di mappe e maschere della segnaletica |
| `planning/planner_s/` | Estrazione degli stalli da una maschera, scena da misure a nastro, planner a S in retromarcia (Bézier cubica e quintica) con verifica di curvatura, velocità di sterzo e ingombro |
| `auto/parking_maneuver/` | Pacchetto ROS 2 del parcheggio che gira sull'auto: `parking_fsm` (mappatura degli stalli, fine zona da tratteggio), `parking_executioner` (manovra ad archi), `occupancy_grid_node` (griglia e stalli in tempo reale) |
| `analisi/` | Script di analisi delle registrazioni: estrazione dei frame, BEV, mosaici, LiDAR, fasi della manovra, curvatura reale, fine zona; risultati per giornata (`RISULTATI.md`) |
| `calibrazione/` | Acquisizione delle immagini di calibrazione |
| `strumenti/foxglove/` | Layout Foxglove: parcheggio (decisioni, stati, camera, LiDAR) e griglia di occupazione (`/grid/*`) |

Ogni cartella ha il proprio `README.md`.

## Dati
Le registrazioni (rosbag MCAP / sqlite3) e i risultati intermedi non sono nel repository. Gli script prendono il percorso di una bag come argomento e la leggono senza ROS, con `mcap` e `mcap_ros2`.

Dipendenze Python: `numpy`, `opencv-python`, `matplotlib`, `pyyaml`, `mcap`, `mcap-ros2-support`.

## Convenzioni
- **Riferimento della mappa:** origine nel pixel in basso a sinistra, X a destra, Y nel verso di marcia, in metri.
- **Stalli:** S = sinistra, D = destra; 1 = primo stallo incontrato nel verso di marcia.
- **Spazio percorribile:** corsia e stalli; fuori dalla segnaletica l'auto non può andare.

## Team

Modulo di parcheggio sviluppato all'interno del team BFMC27 (Bosch Future Mobility Challenge, UNIVPM):
- Nicola De Cinque
- Lucrezia Bartoletti
- Nikolas Abbiati

Il resto dello stack dell'auto (lane keeping, controllo, comunicazione con l'STM32) è sviluppato dal team in un repository separato.
