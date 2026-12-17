# parking_maneuver

Package ROS2 (Python) per la manovra di parcheggio autonomo laterale.
Il sistema rileva slot liberi tramite LiDAR e linee orizzontali, poi esegue
una traiettoria a **2 archi a raggio costante** con pre-sterzata del servo
e rettilineo finale di centraggio. Opzionalmente, dopo una sosta
configurabile, la macchina esce dal parcheggio tramite una sequenza
speculare di 2 archi + rettilineo di clearance.

> **Nota storica**: la versione precedente usava una traiettoria Bézier
> cubica con LUT pre-calcolate in CSV. Quel codice è archiviato in
> `OLD/bezier_v1/` insieme alle istruzioni di rollback. Vedi
> `docs/arc_based_parking_redesign.md` per il razionale del redesign.

---

## Indice

1. [Panoramica Architetturale](#1-panoramica-architetturale)
2. [Nodi ROS2](#2-nodi-ros2)
   - 2.1 [parking_fsm](#21-parking_fsm)
   - 2.2 [parking_executioner](#22-parking_executioner)
3. [Topic — Interfacce di Comunicazione](#3-topic--interfacce-di-comunicazione)
   - 3.1 [Diagramma dei Topic](#31-diagramma-dei-topic)
   - 3.2 [Tabella Topic Sottoscritti](#32-tabella-topic-sottoscritti)
   - 3.3 [Tabella Topic Pubblicati](#33-tabella-topic-pubblicati)
4. [Messaggi Custom](#4-messaggi-custom)
5. [Macchina a Stati (FSM)](#5-macchina-a-stati-fsm)
   - 5.1 [FSM di parking_fsm](#51-fsm-di-parking_fsm)
   - 5.2 [FSM di parking_executioner](#52-fsm-di-parking_executioner)
6. [Geometria della Manovra a 2 Archi](#6-geometria-della-manovra-a-2-archi)
   - 6.1 [Convenzioni di riferimento](#61-convenzioni-di-riferimento)
   - 6.2 [Sequenza di Entrata](#62-sequenza-di-entrata)
   - 6.3 [Sequenza di Uscita](#63-sequenza-di-uscita)
   - 6.4 [Formule inverse per il tuning](#64-formule-inverse-per-il-tuning)
7. [File di Configurazione](#7-file-di-configurazione)
   - 7.1 [Sezione parking_fsm](#71-sezione-parking_fsm)
   - 7.2 [Sezione parking_executioner](#72-sezione-parking_executioner)
8. [Output: Summary CSV](#8-output-summary-csv)
9. [Script Offline: Visualizer](#9-script-offline-visualizer)
10. [Launch e Build](#10-launch-e-build)
11. [Struttura Directory](#11-struttura-directory)
12. [Variabili di Configurazione In-Code](#12-variabili-di-configurazione-in-code)
13. [Tuning della Manovra](#13-tuning-della-manovra)
    - 13.1 [Workflow consigliato](#131-workflow-consigliato)
    - 13.2 [Tuning dell'entrata](#132-tuning-dellentrata)
    - 13.3 [Tuning dell'uscita](#133-tuning-delluscita)
    - 13.4 [Tuning delle tolleranze](#134-tuning-delle-tolleranze)
    - 13.5 [Tuning della pre-sterzata](#135-tuning-della-pre-sterzata)
14. [Debug e Troubleshooting](#14-debug-e-troubleshooting)
    - 14.1 [Monitoraggio runtime](#141-monitoraggio-runtime)
    - 14.2 [Log e sotto-stato](#142-log-e-sotto-stato)
    - 14.3 [Overlay simulazione vs realtà](#143-overlay-simulazione-vs-realtà)
    - 14.4 [Test manuali senza FSM](#144-test-manuali-senza-fsm)
    - 14.5 [Problemi comuni](#145-problemi-comuni)
15. [Flusso Operativo Completo](#15-flusso-operativo-completo)

---

## 1. Panoramica Architetturale

Il parcheggio è gestito da **tre nodi cooperanti**:

| Nodo | Responsabilità |
|---|---|
| **`parking_fsm`** | Mapping degli slot: avanza dritto rilevando linee orizzontali e ostacoli LiDAR, valuta gli slot e, quando ne trova uno libero, invia il comando di parcheggio. |
| **`parking_executioner`** | Esecuzione della manovra: riceve le coordinate dello slot e guida la macchina lungo la sequenza di segmenti (POSITIONING → 2 archi → FINAL_ADJUST) e, opzionalmente, la sequenza di uscita. |
| **`parking_obstacle_monitor`** | Solo in stato `parking`: ostacolo frontale a corto raggio dal LiDAR (rettangolo davanti al paraurti, soglia 0.10 m) → `/parking_obstacle_front`; l'executioner mette in pausa il segmento corrente. |

La comunicazione tra i due nodi avviene tramite:
- **`/parking_input`** (ParkingInput): coordinate dello slot dal FSM all'executioner
- **`/parking_motion_control`** (MotionControl): comandi velocità + raggio pubblicati da entrambi i nodi (ma mai contemporaneamente)
- **`/parking_sub_state`** (String): stato corrente della sotto-FSM per monitoraggio esterno

### Interazione con il sistema

Il sistema di parcheggio si integra con l'architettura generale tramite:
- **`/current_state`**: lo `state_machine` principale segnala quando si entra/esce dallo stato `"parking"`
- **`/lock_decision`** e **`/unlock_decision`**: lock del `behavior_node` (decision_making) sulla decisione `"parking"` durante la manovra. Il `behavior_node` entra in `parking` da solo quando conferma il cartello PARKING; dopo l'unlock torna in `lane_keeping` e ignora i cartelli PARKING per `parking_ignore_s`
- **`/custom_vehicle_telemetry`**: telemetria dal basso livello (encoder STM32) per la **velocità** (`linear_speed_m_s`)
- **`/odometry/filtered`**: odometria filtrata dall'EKF per lo **yaw** (orientamento)
- **`/lanekeeping/cmd_vel`**: raggio di lane keeping dalla visione (`angular.z`), usato durante la ricerca dello slot (MAPPING) e nella fase di POSITIONING

---

## 2. Nodi ROS2

### 2.1 `parking_fsm`

**File**: `parking_maneuver/parking_fsm.py`
**Entry point**: `parking_fsm = parking_maneuver.parking_fsm:main`

#### Funzione

Gestisce la fase di **mapping**: la macchina avanza dritto lungo la corsia per identificare gli slot di parcheggio tramite:
1. **Linee orizzontali** (`/horizontal_line_dist`): delimitano i bordi degli slot
2. **Ostacoli LiDAR** (`/scan`): identificano slot occupati su entrambi i lati (destra e sinistra)

Quando trova uno slot libero, pubblica un messaggio `ParkingInput` su `/parking_input` e passa il controllo all'executioner.

#### FSM Interna

```
IDLE → MAPPING → MAPPING_DONE
```

| Stato | Comportamento |
|---|---|
| `IDLE` | In attesa. Si attiva quando `/current_state == "parking"`. All'attivazione pubblica il lock della decisione. |
| `MAPPING` | Avanza dritto con `mapping_vel`, rileva linee e ostacoli. Ad ogni coppia di linee valuta lo slot. Se libero → pubblica `/parking_input` → `MAPPING_DONE`. |
| `MAPPING_DONE` | L'executioner ha preso il controllo. Non pubblica comandi di moto. |

#### Rilevamento Linee

Le linee orizzontali arrivano come distanza dal naso della macchina su `/horizontal_line_dist` (Float64):
- Un valore `> 0` indica linea rilevata
- Ha un **debounce** configurabile (`no_line_debounce`) per evitare falsi positivi
- Le linee troppo vicine vengono filtrate (`min_line_spacing`)
- Ogni coppia consecutiva di linee definisce un potenziale slot

#### Rilevamento Ostacoli

Usa i raggi LiDAR a ±90° rispetto alla direzione di marcia:
- **Destra**: angolo -90° → distanza laterale destra
- **Sinistra**: angolo +90° → distanza laterale sinistra
- Con un meccanismo di **conferma** (`obstacle_start_confirmations`, `obstacle_end_confirmations`) per start/end dell'ostacolo
- Gli ostacoli sono memorizzati come segmenti `(x_start, x_end)` separati per lato

#### Valutazione Slot

Uno slot `[line_i, line_i+1]` è libero su un lato se nessun segmento ostacolo di quel lato si sovrappone all'intervallo. Priorità al lato destro.

#### Safety

Se `/current_state` cambia da `"parking"` a qualsiasi altro stato, il nodo fa emergency stop, pubblica unlock e torna a `IDLE`.

---

### 2.2 `parking_executioner`

**File**: `parking_maneuver/parking_executioner.py`
**Entry point**: `parking_executioner = parking_maneuver.parking_executioner:main`
**Dipendenza pura-python**: `parking_maneuver/park_geometry.py`

#### Funzione

Esegue la manovra di parcheggio dispatchando una lista di **segmenti** prodotta dalle funzioni `build_enter_sequence` / `build_exit_sequence` di `park_geometry.py`. Ogni segmento descrive velocità, raggio e condizione di uscita. Il nodo non conosce nessun CSV di traiettoria: tutta la geometria è calcolata online dai parametri del YAML.

#### Frame di Riferimento Locale

- **Origine**: posizione di Line 1 (prima linea dello slot)
- **+X**: direzione di marcia
- **+Y**: sinistra (convenzione math, CCW-positive)
- All'avvio della manovra `car_x_local = car_x_abs - line1_m` e `car_y_local = 0`
- Yaw di riferimento (`yaw_0`) snapshottato al primo messaggio odometria dopo l'ingresso in `ENTERING`, poi **rinfrescato** all'ingresso in `EXITING` per riazzerare `yaw_rel`

#### Fattore ODOM_SCALE

La velocità encoder viene scalata di `ODOM_SCALE = 0.974` prima dell'integrazione della posa. Compensa un errore sistematico di lettura dell'odometria misurato su pista; serve **sia** sui rettilinei sia sugli archi (non era specifico della vecchia Bezier).

#### Struttura di un Segmento

Ogni segmento è una `dataclass` con i campi:

| Campo | Tipo | Significato |
|---|---|---|
| `name` | str | Identificativo usato per log e `_end` labels nel summary CSV |
| `vel` | float | Velocità comandata [m/s], con segno (≤0 per retromarcia, 0 = fermo) |
| `radius` | float | Raggio di curvatura [m], con segno (`>0` sinistra, `<0` destra, `≥9` dritto) |
| `trigger_kind` | enum | `X_LOCAL`, `X_LOCAL_TOL`, `YAW_REL`, `TIME_ELAPSED` |
| `trigger_value` | float | Target del trigger (metri, radianti o secondi a seconda del tipo) |
| `trigger_tol` | float | Tolleranza per `X_LOCAL_TOL` |
| `use_lanekeeping_R` | bool | Se `True`, il raggio viene preso a runtime da `/lanekeeping/cmd_vel` |
| `dynamic_vel_sign` | bool | Se `True`, il segno della velocità è calcolato a runtime come `sign(trigger_value - car_x)` |

#### Tipi di Trigger

| TriggerKind | Condizione di uscita |
|---|---|
| `X_LOCAL` | `car_x >= trigger_value` (rettilinei in avanti verso un target) |
| `X_LOCAL_TOL` | `|car_x - trigger_value| <= max(trigger_tol, 1e-4)` (centraggio fine) |
| `YAW_REL` | `yaw_rel` raggiunge `trigger_value` con tolleranza `yaw_tol_deg` (target<0: `<=`, target>0: `>=`) |
| `TIME_ELAPSED` | `(now - seg_start_time) >= trigger_value` (attesa servo) |

`yaw_rel = yaw_0 - yaw_now` (convenzione legacy: positivo quando la macchina ha ruotato CW rispetto all'inizio).

#### Control Loop

Ad ogni tick (`control_rate_hz` Hz):
1. Se in `PARKED`, gestisce l'attesa di `EXIT_WAIT_SECONDS` poi prepara la sequenza di uscita.
2. Altrimenti legge il segmento corrente e, se ha `vel=0` e il car non è ancora fermo (`|vx| >= STOP_VEL_THRESHOLD`), attende lo stop fisico prima di avviare il timer del segmento. Questo garantisce che `tau_servo` venga speso davvero sul servo e non sulla decelerazione residua.
3. Calcola `vel_eff` e `radius_eff` (applicando `dynamic_vel_sign` e `use_lanekeeping_R`).
4. Pubblica `MotionControl(vel_eff, radius_eff)` su `/parking_motion_control`.
5. Verifica se il trigger del segmento corrente è raggiunto; se sì, avanza al segmento successivo (o cambia Phase se la sequenza è finita).

#### Integrazione Posa

`_cb_odom` integra la posa ad ogni messaggio `/odometry/filtered`:
```
theta_local = yaw_now - yaw_0               # math CCW+
v_scaled    = current_vx * ODOM_SCALE       # compensazione encoder
car_x      += v_scaled * cos(theta_local) * dt
car_y      += v_scaled * sin(theta_local) * dt
```
I target dei segmenti `YAW_REL` usano invece la convenzione legacy `(yaw_0 - yaw_now)`, coerente con quanto generato da `park_geometry`.

---

## 3. Topic — Interfacce di Comunicazione

### 3.1 Diagramma dei Topic

```
                    /current_state (String)
                          │
                    ┌─────┴──────┐
                    │            │
              parking_fsm   parking_executioner
                    │            │
     ┌──────────────┤            ├──────────────────┐
     │              │            │                  │
/horizontal_line_dist  /parking_input        /parking_motion_control
     │ (Float64)    │ (ParkingInput)        │    (MotionControl)
     │              │            │          │
/scan (LaserScan)   │      /parking_sub_state    /unlock_decision
     │              │       (String)              (Bool)
/odometry/filtered  │
  (Odometry)        │
     │         /lock_decision
/lanekeeping/cmd_vel  (String)
  (Twist)       │
                /unlock_decision
                  (Bool)
```

### 3.2 Tabella Topic Sottoscritti

| Topic | Tipo | Sottoscritto da | Descrizione |
|---|---|---|---|
| `/current_state` | `std_msgs/String` | Entrambi | Stato principale della state machine. `"parking"` attiva il sistema. |
| `/custom_vehicle_telemetry` | `custom_msgs/VehicleTelemetry` | `parking_executioner` | **Velocità** (`linear_speed_m_s`) dal basso livello (encoder STM32). QoS=1. |
| `/odometry/filtered` | `nav_msgs/Odometry` | Entrambi | Odometria EKF per **yaw** (orientamento). La velocità non è usata da questo topic. |
| `/lanekeeping/cmd_vel` | `geometry_msgs/Twist` | Entrambi | Raggio di lane keeping dalla visione (MAPPING e `POSITIONING`). `angular.z = radius_m`. QoS best effort. |
| `/parking_obstacle_front` | `std_msgs/Bool` | `parking_executioner` | Ostacolo frontale a corto raggio (da `parking_obstacle_monitor`) → pausa segmento. |
| `/scan` | `sensor_msgs/LaserScan` | `parking_fsm` | Scan LiDAR completo per rilevamento ostacoli laterali. |
| `/horizontal_line_dist` | `std_msgs/Float64` | `parking_fsm` | Distanza della linea orizzontale dal naso della vettura. `> 0` = linea rilevata. |
| `/parking_input` | `custom_msgs/ParkingInput` | `parking_executioner` | Coordinate dello slot da mappatura, trigger per la manovra. |

### 3.3 Tabella Topic Pubblicati

| Topic | Tipo | Pubblicato da | Descrizione |
|---|---|---|---|
| `/parking_motion_control` | `custom_msgs/MotionControl` | Entrambi | Comando velocità + raggio di curvatura da inviare ai motori. |
| `/parking_sub_state` | `std_msgs/String` | Entrambi | Stato corrente della sotto-FSM. L'executioner pubblica `ENTER_<seg_name>` / `EXIT_<seg_name>` / `PARKED` / `EXIT_DONE` / `IDLE`. |
| `/lock_decision` | `std_msgs/String` | `parking_fsm` | Blocca il `behavior_node` sulla decisione `"parking"`. |
| `/unlock_decision` | `std_msgs/Bool` | Entrambi | Sblocca il `behavior_node` (ritorno in `lane_keeping`). Pubblicato dal FSM in caso di abort e dall'executioner al completamento dell'uscita. |
| `/parking_obstacle_front` | `std_msgs/Bool` | `parking_obstacle_monitor` | `True` se c'è un ostacolo a meno di 0.10 m davanti al paraurti (solo in `parking`). |
| `/parking_input` | `custom_msgs/ParkingInput` | `parking_fsm` | Comando per l'executioner con dati slot. |

---

## 4. Messaggi Custom

### ParkingInput (`custom_msgs/msg/ParkingInput.msg`)

```
float32 line1_m     # Posizione X di Line 1 (inizio slot) nel frame assoluto [m]
float32 line2_m     # Posizione X di Line 2 (fine slot)    nel frame assoluto [m]
float32 car_x_m     # Posizione X attuale della macchina   nel frame assoluto [m]
bool    park_right  # true = parcheggio a destra, false = sinistra
```

L'executioner usa `line1_m` come origine del suo frame locale: `car_x_local = car_x_m - line1_m`.

### MotionControl (`custom_msgs/msg/MotionControl.msg`)

```
float32 vel      # Velocità lineare [m/s] (positivo = avanti, negativo = indietro)
float32 radius   # Raggio di curvatura [m] (positivo = sinistra, negativo = destra, 9.0 = dritto)
```

---

## 5. Macchina a Stati (FSM)

### 5.1 FSM di `parking_fsm`

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> MAPPING : /current_state == "parking"
    MAPPING --> MAPPING_DONE : Slot libero trovato (pubblica /parking_input)
    MAPPING --> IDLE : n_slot_pairs valutate senza slot libero (abort + unlock)
    MAPPING --> IDLE : _fwd_dist > max_mapping_dist_m (abort + unlock)
    MAPPING --> IDLE : /current_state != "parking" (abort + unlock)
    MAPPING_DONE --> IDLE : /current_state != "parking" (abort + unlock)
```

**Trigger di attivazione**: il FSM si attiva quando riceve `"parking"` sul topic `/current_state`. All'attivazione:
1. Pubblica lock su `/lock_decision` con valore `"parking"`
2. Resetta tutti i dati di mapping
3. Transita a `MAPPING`

### 5.2 FSM di `parking_executioner`

La FSM è a **due livelli**. Il livello alto è una `Phase`:

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> ENTERING : /parking_input ricevuto
    ENTERING --> PARKED : Sequenza di entrata completata
    PARKED --> EXITING : EXIT_ENABLED e EXIT_WAIT_SECONDS scaduti
    PARKED --> IDLE : !EXIT_ENABLED e /current_state cambia
    EXITING --> EXIT_DONE : Sequenza di uscita completata (unlock)
    EXIT_DONE --> IDLE : /current_state cambia (reset)
```

All'interno di `ENTERING` e `EXITING` viene eseguita una **lista di segmenti** uno dopo l'altro. La transizione fra segmenti avviene automaticamente quando il trigger del segmento corrente è raggiunto.

**Sequenza di ENTERING** (7 segmenti, vedi [§6.2](#62-sequenza-di-entrata)):
```
POSITIONING → PRE_STEER_R → ARC_1 → PRE_STEER_L → ARC_2 → PRE_STEER_STR → FINAL_ADJUST
```

**Sequenza di EXITING** (5 segmenti, vedi [§6.3](#63-sequenza-di-uscita)):
```
PRE_STEER_L → ARC_OUT_1 → PRE_STEER_R → ARC_OUT_2 → EXIT_CLEAR
```

**Trigger di attivazione**: il messaggio `/parking_input` avvia la manovra.
**Safety**: se `/current_state` cambia da `"parking"` durante `ENTERING` o `EXITING`, il nodo fa abort e torna a `IDLE`.
**Nota**: gli stati `PARKED` e `EXIT_DONE` sono esenti dall'abort — la macchina è già ferma.

---

## 6. Geometria della Manovra a 2 Archi

### 6.1 Convenzioni di riferimento

| Grandezza | Convenzione |
|---|---|
| Frame locale | Origine in Line 1, `+x` avanti, `+y` sinistra (math CCW+) |
| `radius` nel MotionControl | `>0` sterzo sinistra, `<0` sterzo destra, `\|R\|≥9` dritto |
| `vel` nel MotionControl | `>0` avanti, `<0` indietro, `0` fermo |
| `yaw_rel` per i trigger | `yaw_0 - yaw_now` (legacy, coerente con `park_geometry`) |
| Lato di parcheggio | `park_right=True` → slot a `y<0`, speculare per `park_right=False` |

Il raggio minimo di curvatura fisicamente realizzabile dalla macchina è `R_min` (parametro YAML); tutti gli archi usano esattamente `|R|=R_min`.

### 6.2 Sequenza di Entrata

Per parcheggio destro (`side = +1`):

| # | Segmento | vel | radius | Trigger | Uscita |
|---|---|---|---|---|---|
| 1 | `POSITIONING` | `+positioning_vel` | da `/lanekeeping/cmd_vel` | `X_LOCAL` | `car_x >= enter_x_start` |
| 2 | `PRE_STEER_R` | `0` | `-R_min` (sterzo destra) | `TIME_ELAPSED` | `tau_servo` secondi dal fermo |
| 3 | `ARC_1` | `-park_vel` (retromarcia) | `-R_min` | `YAW_REL` | `yaw_rel <= -theta1` |
| 4 | `PRE_STEER_L` | `0` | `+R_min` (sterzo sinistra) | `TIME_ELAPSED` | `tau_servo` secondi dal fermo |
| 5 | `ARC_2` | `-park_vel` (retromarcia) | `+R_min` | `YAW_REL` | `\|yaw_rel\| <= yaw_tol` (ritorno a 0) |
| 6 | `PRE_STEER_STR` | `0` | `9.0` (dritto) | `TIME_ELAPSED` | `tau_servo` secondi dal fermo |
| 7 | `FINAL_ADJUST` | `±final_vel` dinamico | `9.0` | `X_LOCAL_TOL` | `\|car_x - enter_x_final\| <= x_tol` |

Per parcheggio sinistro (`side = -1`), i segni di `radius` e `yaw_rel` target sono invertiti (manovra speculare, gestita da `park_geometry._side_sign`).

I tre `PRE_STEER_*` servono a pre-posizionare il servo al raggio del segmento successivo **prima** di iniziare il moto. Il gate anti-inversione del control loop garantisce che la macchina sia effettivamente ferma prima di avviare il timer di `tau_servo`.

### 6.3 Sequenza di Uscita

Per parcheggio destro:

| # | Segmento | vel | radius | Trigger | Uscita |
|---|---|---|---|---|---|
| 1 | `PRE_STEER_L` | `0` | `+R_min` | `TIME_ELAPSED` | `tau_servo` |
| 2 | `ARC_OUT_1` | `+park_vel` (avanti) | `+R_min` | `YAW_REL` | `yaw_rel <= -theta1_exit` |
| 3 | `PRE_STEER_R` | `0` | `-R_min` | `TIME_ELAPSED` | `tau_servo` |
| 4 | `ARC_OUT_2` | `+park_vel` | `-R_min` | `YAW_REL` | `\|yaw_rel\| <= yaw_tol` |
| 5 | `EXIT_CLEAR` | `+positioning_vel` | `9.0` (dritto) | `X_LOCAL` | `car_x >= exit_x_clear` |

La rotazione fisica di `ARC_OUT_1` è nello stesso verso mondo di `ARC_1` in entrata (per parcheggio destro: CCW), motivo per cui il target `yaw_rel` ha lo stesso segno (`-theta1_exit`). La combinazione `vel` / `radius` è però invertita rispetto all'entrata: avanti + sinistra invece di indietro + destra.

`EXIT_CLEAR` serve a garantire che, quando il controllo torna al lanekeeping, la macchina abbia **effettivamente** superato lo slot di parcheggio.

All'inizio di `EXITING` l'executioner rinfresca `yaw_0` al valore corrente, così `yaw_rel` riparte da 0 indipendentemente da eventuali drift durante il `PARKED`.

### 6.4 Formule inverse per il tuning

Date le misure dello slot nel frame locale (centro slot a distanza `y_target` dalla corsia e a coordinate `x_target` lungo la corsia), i parametri di entrata si calcolano così:

```
theta1  = arccos(1 - y_target / (2 * R_min))
x_start = x_target + 2 * R_min * sin(theta1)
x_final = x_target
```

Vincolo di fattibilità: `y_target <= 2 * R_min`. Se lo slot è più laterale di `2*R_min`, serve un `R_min` più piccolo (sterzata più stretta) oppure la manovra non è eseguibile con 2 archi a raggio costante.

La funzione `park_geometry.compute_slot_to_params(R_min, y_target, x_target)` implementa queste formule e restituisce un dict con `enter_theta1_deg`, `enter_x_start`, `enter_x_final` pronti da copiare nel YAML.

Per lo slot reale del banco di prova (`y_target = 0.434 m`, `x_target = 0.45 m`, `R_min = 0.65 m`) si ottiene:
```
theta1  ≈ 49°
x_start ≈ 1.55 m
x_final = 0.45 m
```

---

## 7. File di Configurazione

### 7.1 Sezione `parking_fsm`

`config/parking_params.yaml`, namespace `parking_fsm.ros__parameters`:

| Parametro | Default | Unità | Descrizione |
|---|---|---|---|
| `mapping_vel` | 0.20 | m/s | Velocità avanti durante lo scan degli slot |
| `control_rate_hz` | 50.0 | Hz | Frequenza del loop di controllo |
| `odom_timeout_sec` | 1.0 | s | Emergency stop se nessuna odometria per questo tempo |
| `lidar_offset_x` | 0.275 | m | Offset LiDAR dall'asse posteriore (calibrato) |
| `nose_offset_x` | 0.33 | m | Offset del naso dall'asse posteriore (calibrato) |
| `obstacle_threshold` | 0.45 | m | Soglia distanza LiDAR per rilevamento ostacoli |
| `obstacle_start_confirmations` | 4 | - | Frame consecutivi sotto soglia per confermare inizio ostacolo |
| `obstacle_end_confirmations` | 4 | - | Frame consecutivi sopra soglia per confermare fine ostacolo |
| `n_slot_pairs` | 2 | - | Numero di **coppie di linee** (= slot per lato) da valutare prima di abortire |
| `slot_length_m` | 0.70 | m | Lunghezza nominale di uno slot (distanza fra Line[i] e Line[i+1]) |
| `extra_mapping_dist_m` | 1.0 | m | Margine oltre l'ultima linea attesa, usato nel limite dinamico |
| `max_mapping_dist_m` | 4.0 | m | Fallback statico: tetto pre-prima-linea (se camera muta) |
| `no_line_debounce` | 10 | frame | Frame senza linea prima di resettare lo stato `in_line` |
| `min_line_spacing` | 0.50 | m | Distanza minima tra linee consecutive |

Il limite di distanza in MAPPING è **dinamico**: al rilevamento della prima
linea viene fissato a `first_line_x + n_slot_pairs * slot_length_m +
extra_mapping_dist_m`. Finché la prima linea non è stata vista si applica
il fallback `max_mapping_dist_m`. Al superamento del limite il FSM esegue
abort + unlock (handoff a lane_keeping, **senza** freno).

### 7.2 Sezione `parking_executioner`

`config/parking_params.yaml`, namespace `parking_executioner.ros__parameters`:

| Parametro | Default | Unità | Descrizione |
|---|---|---|---|
| **Geometria** | | | |
| `R_min` | 0.65 | m | Raggio minimo di curvatura fisico della macchina |
| `tau_servo` | 0.25 | s | Attesa pre-sterzo prima di ogni arco (servo settling) |
| **Velocità (sempre magnitudini positive)** | | | |
| `positioning_vel` | 0.15 | m/s | Avanti durante `POSITIONING` e `EXIT_CLEAR` |
| `park_vel` | 0.12 | m/s | Magnitudine archi (retromarcia in entrata, avanti in uscita) |
| `final_vel` | 0.10 | m/s | Magnitudine `FINAL_ADJUST` (segno dinamico) |
| **Entrata** | | | |
| `enter_x_start` | 1.55 | m | Target `X_LOCAL` del `POSITIONING` |
| `enter_theta1_deg` | 49.0 | deg | Yaw massimo raggiunto alla fine di `ARC_1` |
| `enter_x_final` | 0.45 | m | Target `X_LOCAL_TOL` del `FINAL_ADJUST` (centro slot) |
| **Uscita** | | | |
| `exit_theta1_deg` | 49.0 | deg | Yaw massimo raggiunto alla fine di `ARC_OUT_1` |
| `exit_x_clear` | 1.50 | m | Target `X_LOCAL` di `EXIT_CLEAR` |
| **Tolleranze** | | | |
| `pos_tol` | 0.03 | m | Tolleranza generica su trigger `X_LOCAL` |
| `yaw_tol_deg` | 1.0 | deg | Tolleranza su trigger `YAW_REL` degli archi |
| `x_tol` | 0.02 | m | Tolleranza su `X_LOCAL_TOL` di `FINAL_ADJUST` |
| **Loop** | | | |
| `control_rate_hz` | 50.0 | Hz | Frequenza del loop di controllo |

---

## 8. Output: Summary CSV

**Generato da**: `parking_executioner._write_summary_csv()` alla fine di `ENTERING` e di `EXITING`.
**Path**: `src/parking_maneuver/parking_executioner_summary.csv` (fallback `/tmp/`).

CSV riassuntivo con le posizioni chiave nel frame locale. Utile per l'overlay sul plot offline (vedi [§9](#9-script-offline-visualizer)).

| Colonna | Descrizione |
|---|---|
| `label` | Etichetta della posizione |
| `x_m` | Coordinata X nel frame locale [m] |
| `y_m` | Coordinata Y nel frame locale [m] |

**Label pubblicate** (nell'ordine temporale):

| Fase | Label |
|---|---|
| Inizio | `initial` |
| Fine POSITIONING | `POSITIONING_end` |
| Fine PRE_STEER_R | `PRE_STEER_R_end` |
| Fine ARC_1 | `ARC_1_end` |
| Fine PRE_STEER_L | `PRE_STEER_L_end` |
| Fine ARC_2 | `ARC_2_end` |
| Fine PRE_STEER_STR | `PRE_STEER_STR_end` |
| Fine FINAL_ADJUST | `FINAL_ADJUST_end` |
| Parcheggiato | `parked` |
| Inizio uscita | `exit_start` |
| Fine PRE_STEER_L (uscita) | `PRE_STEER_L_end` |
| Fine ARC_OUT_1 | `ARC_OUT_1_end` |
| Fine PRE_STEER_R (uscita) | `PRE_STEER_R_end` |
| Fine ARC_OUT_2 | `ARC_OUT_2_end` |
| Fine EXIT_CLEAR | `EXIT_CLEAR_end` |
| Uscita completata | `exit_done` |

---

## 9. Script Offline: Visualizer

### `scripts/plot_parking_trajectory.py`

**Scopo**: visualizzatore offline della manovra. Legge il YAML, simula cinematicamente la sequenza di segmenti e plotta:
- Lo slot del parcheggio (rettangolo grigio) + Line1/Line2
- I cerchi osculatori degli archi (circonferenze tratteggiate con raggio `R_min`)
- La traiettoria ideale di entrata (blu) + uscita (rosso)
- I marker di fine-segmento con etichetta
- (Opzionale) overlay di punti reali letti da `parking_executioner_summary.csv`

**Dipendenze**: `matplotlib`, `pyyaml`.

**Esecuzione**:
```bash
# Plot di default (parcheggio destro, entrata + uscita, usa config/parking_params.yaml)
python3 src/parking_maneuver/scripts/plot_parking_trajectory.py

# Parcheggio sinistro
python3 src/parking_maneuver/scripts/plot_parking_trajectory.py --side left

# Solo entrata (salta la sequenza di uscita)
python3 src/parking_maneuver/scripts/plot_parking_trajectory.py --no-exit

# Salva su PNG invece di show()
python3 src/parking_maneuver/scripts/plot_parking_trajectory.py --save trajectory.png

# Overlay dei punti reali misurati durante una manovra
python3 src/parking_maneuver/scripts/plot_parking_trajectory.py \
    --overlay src/parking_maneuver/parking_executioner_summary.csv

# Config alternativo (es. per A/B testing di parametri)
python3 src/parking_maneuver/scripts/plot_parking_trajectory.py \
    --config /tmp/test_params.yaml
```

**Come funziona la simulazione**:
1. Carica `parking_params.yaml` e costruisce un `ParkingParams`.
2. Chiama `build_enter_sequence` / `build_exit_sequence` per ottenere le liste di segmenti.
3. Per ogni segmento integra il modello cinematico di Ackermann a passi `DT=0.01 s`:
   ```
   dyaw = (vel / R) * dt
   dx   = vel * cos(yaw) * dt
   dy   = vel * sin(yaw) * dt
   ```
4. Applica la stessa logica di trigger dell'executioner (inclusi `dynamic_vel_sign` e `use_lanekeeping_R` → raggio dritto in simulazione).
5. Plotta slot, archi e traiettoria; sovrappone eventualmente i key-point reali letti dal summary CSV.

Per il flusso di debug completo vedi [§14.3](#143-overlay-simulazione-vs-realtà).

---

## 10. Launch e Build

### Launch

```bash
ros2 launch parking_maneuver parking.launch.py
```

Lancia entrambi i nodi (`parking_fsm` + `parking_executioner`) con i parametri da `parking_params.yaml`.

### Build

```bash
colcon build --symlink-install --packages-select parking_maneuver
source install/setup.bash
```

> **Importante**: usare sempre `--symlink-install`. Con il simlink, le modifiche a file `.py` sono immediatamente visibili senza ricompilare, utile durante il tuning iterativo.

### Entry Points (da `setup.py`)

| Eseguibile | Modulo |
|---|---|
| `parking_fsm` | `parking_maneuver.parking_fsm:main` |
| `parking_executioner` | `parking_maneuver.parking_executioner:main` |

---

## 11. Struttura Directory

```
parking_maneuver/
├── config/
│   └── parking_params.yaml          # Parametri ROS2 per entrambi i nodi
├── docs/
│   ├── arc_based_parking_redesign.md  # Razionale del redesign a 2 archi
│   └── ...
├── launch/
│   └── parking.launch.py            # Launch file (fsm + executioner)
├── parking_maneuver/                # Package Python
│   ├── __init__.py
│   ├── park_geometry.py             # Modulo puro: segmenti + formule inverse
│   ├── parking_fsm.py               # Nodo FSM per mapping slot
│   └── parking_executioner.py       # Nodo esecutore manovra
├── scripts/
│   └── plot_parking_trajectory.py   # Visualizer offline (matplotlib)
├── test/
│   └── test_park_geometry.py        # Unit test pytest per park_geometry
├── OLD/
│   └── bezier_v1/                   # Codice legacy Bezier (rollback only)
│       ├── calculate_bezier.py
│       ├── parking_planner.py
│       ├── csv_right_park/
│       ├── csv_left_park/
│       ├── parking_executioner_bezier.py
│       └── README.md                # Istruzioni di rollback
├── package.xml
├── setup.py
├── setup.cfg
└── parking_executioner_summary.csv  # Output runtime: posizioni chiave manovra
```

---

## 12. Variabili di Configurazione In-Code

Queste variabili sono definite come costanti in cima ai file sorgente e **non** sono parametri ROS2 (per semplicità e velocità di modifica).

### `parking_executioner.py`

| Variabile | Default | Descrizione |
|---|---|---|
| `ODOM_SCALE` | `0.974` | Fattore di scala per l'odometria (compensazione errori sistematici, applicato a `vx` prima dell'integrazione) |
| `EXIT_ENABLED` | `True` | Abilita/disabilita la sequenza di uscita automatica |
| `EXIT_WAIT_SECONDS` | `4.0` | Secondi di attesa in `PARKED` prima di avviare l'uscita |
| `STOP_VEL_THRESHOLD` | `0.05` | `\|vx\|` sotto cui la macchina è considerata ferma (gate dei PRE_STEER) |
| `LOG_YAW` | `False` | Debug: stampa lo yaw a schermo ogni ciclo odometria (throttled a 0.5s) |

### `parking_fsm.py`

| Variabile | Default | Descrizione |
|---|---|---|
| `LOG_YAW` | `False` | Debug: stampa lo yaw a schermo (throttled a 0.5s) |

### `scripts/plot_parking_trajectory.py`

| Variabile | Default | Descrizione |
|---|---|---|
| `SLOT_LENGTH` | `0.70` m | Lunghezza slot tra Line1 e Line2 (solo per disegno) |
| `SLOT_WIDTH` | `0.50` m | Larghezza slot perpendicolare alla corsia |
| `LANE_Y_OFFSET` | `0.434` m | Distanza laterale centro corsia ↔ centro slot |
| `CAR_LENGTH` / `CAR_WIDTH` | 0.38 / 0.20 m | Dimensioni macchina per disegno |
| `DT` | `0.01` s | Passo di integrazione della simulazione cinematica |

---

## 13. Tuning della Manovra

Questa sezione descrive **come** regolare i parametri del `parking_executioner` per adattare la manovra a uno slot reale o a una macchina con caratteristiche diverse.

### 13.1 Workflow consigliato

Il workflow iterativo è:

1. **Misura** sul campo (o da specifica): larghezza laterale dello slot (`y_target`), posizione longitudinale del centro slot nel frame `Line1=0` (`x_target`), raggio minimo fisico della macchina (`R_min`).
2. **Calcola** i parametri di entrata con `compute_slot_to_params` (vedi [§6.4](#64-formule-inverse-per-il-tuning)):
   ```bash
   python3 -c "
   from parking_maneuver.park_geometry import compute_slot_to_params
   print(compute_slot_to_params(R_min=0.65, y_target=0.434, x_target=0.45))"
   ```
3. **Aggiorna** `config/parking_params.yaml` con i valori calcolati.
4. **Simula** offline con il visualizer:
   ```bash
   python3 src/parking_maneuver/scripts/plot_parking_trajectory.py
   ```
   Verifica che la traiettoria blu atterri al centro dello slot e che i cerchi osculatori non sconfinino dalla corsia.
5. **Rebuild** il package:
   ```bash
   colcon build --symlink-install --packages-select parking_maneuver
   source install/setup.bash
   ```
6. **Test sul campo** con `LOG_YAW=True` (se necessario) e monitoraggio di `/parking_sub_state`.
7. **Overlay** i punti reali dal `parking_executioner_summary.csv` sul plot e confronta con la simulazione per identificare deviazioni (vedi [§14.3](#143-overlay-simulazione-vs-realtà)).
8. **Aggiusta** iterativamente i parametri (sezioni 13.2–13.5) e rifai 4–7.

### 13.2 Tuning dell'entrata

I tre parametri di entrata sono **accoppiati dalla geometria**: non puoi cambiarne uno senza propagare l'effetto sugli altri due.

| Parametro | Effetto principale |
|---|---|
| `R_min` | Raggio fisico degli archi. Più piccolo → slot più stretti gestibili, ma richiede sterzo più aggressivo. È un vincolo hardware, raramente si tocca dopo la calibrazione iniziale. |
| `enter_theta1_deg` | Angolo di attacco nello slot alla fine di `ARC_1`. Più grande → la macchina scende più rapidamente verso lo slot (maggiore `y_target` raggiungibile), ma richiede `enter_x_start` maggiore. |
| `enter_x_start` | Quanto lontano dallo slot la macchina inizia la retromarcia. Deve essere **consistente** con `theta1` per chiudere a `enter_x_final`. Valore errato → la macchina termina `ARC_2` a una x sbagliata, e il `FINAL_ADJUST` deve compensare con una corsa lunga. |
| `enter_x_final` | Target finale del centraggio. Di solito = centro slot = `(line1 + line2)/2 - line1 = (line2 - line1)/2`. |

**Regola pratica**: usa **sempre** `compute_slot_to_params` per rigenerare i 3 parametri insieme quando cambia uno qualunque di `R_min`, `y_target`, `x_target`. Tuning manuale indipendente porta a geometrie incoerenti.

**Limite di fattibilità**: se `y_target > 2*R_min`, lo slot è irraggiungibile con 2 archi a raggio costante. Soluzioni:
- Ridurre `R_min` (servo con corsa maggiore).
- Posizionarsi più vicino alla corsia prima di iniziare la manovra (il mapping produce `y_target` in base alla posizione attuale).

### 13.3 Tuning dell'uscita

| Parametro | Effetto |
|---|---|
| `exit_theta1_deg` | Angolo massimo raggiunto durante `ARC_OUT_1`. Può essere diverso da `enter_theta1_deg`: un valore più grande fa uscire la macchina più "aperta" verso la corsia, utile se ci sono ostacoli davanti allo slot. |
| `exit_x_clear` | Distanza longitudinale finale dopo `EXIT_CLEAR`. Deve essere abbastanza avanti da essere **fuori dallo slot** (oltre Line2) e lasciare margine al lanekeeping per riprendere il controllo. |

**Regola pratica**: partire con `exit_theta1_deg = enter_theta1_deg` e `exit_x_clear ≈ enter_x_start - 0.05 m`. Aumentare `exit_x_clear` se il lanekeeping fatica a riagganciare la corsia subito dopo l'uscita.

### 13.4 Tuning delle tolleranze

| Parametro | Troppo stretto | Troppo largo |
|---|---|---|
| `yaw_tol_deg` (default 1.0°) | Gli archi non triggerano mai (overshoot continuo) → si blocca il `control_loop` su `ARC_1`/`ARC_2`. | Gli archi triggerano troppo presto → yaw residuo a fine manovra, macchina non parallela. |
| `x_tol` (default 0.02 m) | `FINAL_ADJUST` oscilla avanti-indietro senza chiudere (overshoot). | `FINAL_ADJUST` chiude subito anche se il centraggio è impreciso. |
| `pos_tol` (default 0.03 m) | `POSITIONING` può sovrashottare (se il lanekeeping decelera tardi). | `POSITIONING` finisce prima del punto ideale, con errore sistematico nell'attacco di `ARC_1`. |

**Regola pratica**: aumenta `yaw_tol_deg` a 1.5°–2° se vedi che gli archi non chiudono (tipico con rumore IMU elevato). Mantieni `x_tol` stretto (0.02 m) perché il `FINAL_ADJUST` ha velocità bassa e può correggere finemente.

### 13.5 Tuning della pre-sterzata

Il parametro `tau_servo` (default 0.25 s) è il tempo di attesa **a macchina ferma** dopo aver comandato il nuovo raggio, prima che parta il movimento dell'arco successivo.

- **Troppo basso** → la macchina inizia a muoversi mentre il servo sta ancora ruotando, il primo tratto dell'arco ha raggio sbagliato.
- **Troppo alto** → manovra lenta senza beneficio reale.

**Come calibrare**: cronometrare quanto ci mette il servo a passare da `-R_min` a `+R_min` a macchina ferma, aggiungere ~50 ms di margine. Per servo RC tipici (SG90, MG90S) 0.2–0.3 s è corretto; per servo high-torque potrebbe servire di più.

Il gate di `STOP_VEL_THRESHOLD` in `parking_executioner.py` garantisce che `tau_servo` venga contato **solo dopo** che la macchina si è effettivamente fermata: se la manovra precedente lascia un residuo di velocità, il timer parte in ritardo (comportamento corretto).

---

## 14. Debug e Troubleshooting

### 14.1 Monitoraggio runtime

```bash
# Sotto-stato corrente dell'executioner (ENTER_POSITIONING, ARC_1, PARKED, ecc.)
ros2 topic echo /parking_sub_state

# Comandi pubblicati al basso livello
ros2 topic echo /parking_motion_control

# Telemetria dall'encoder (velocità letta)
ros2 topic echo /custom_vehicle_telemetry

# Yaw dall'EKF
ros2 topic echo /odometry/filtered --field pose.pose.orientation

# Stato del sistema principale (deve essere "parking")
ros2 topic echo /current_state
```

### 14.2 Log e sotto-stato

L'executioner pubblica log strutturati con prefisso di segmento:
```
[ODOM] Snapshot yaw0 = 12.34°
[FSM] IDLE → ENTERING (7 segmenti)
[SEG] → POSITIONING (vel=+0.15m/s  R=+9.00m  trig=X_LOCAL=+1.550)
[POSITIONING] x=+0.800m y=+0.000m yaw_rel=+0.00° t=0.50s vx=+0.15m/s
[SEG] POSITIONING completato — pos=(1.551, 0.002)m  yaw_rel=+0.12°
[SEG] → PRE_STEER_R (vel=+0.00m/s  R=-0.65m  trig=TIME_ELAPSED=+0.250)
[SEG] PRE_STEER_R completato — pos=(1.551, 0.002)m  yaw_rel=+0.12°
[SEG] → ARC_1 (vel=-0.12m/s  R=-0.65m  trig=YAW_REL=-0.855)
[ARC_1] x=+1.350m y=-0.050m yaw_rel=-10.20° t=1.00s vx=-0.12m/s
...
```

Il log periodico all'interno di un segmento è stampato 1 volta al secondo (ogni `rate_hz` tick). I log di transizione (`[SEG] → ...` e `[SEG] ... completato`) sono sempre stampati.

Per log più verbosi sullo yaw (ogni ciclo `_cb_odom`), imposta `LOG_YAW = True` in cima a `parking_executioner.py` e ricompila (o sfrutta `--symlink-install`).

### 14.3 Overlay simulazione vs realtà

Il workflow tipico di debug è:

1. **Esegui** una manovra reale. Al termine, `parking_executioner_summary.csv` viene scritto automaticamente nella root del package.
2. **Sovrapponi** i punti misurati alla traiettoria simulata:
   ```bash
   python3 src/parking_maneuver/scripts/plot_parking_trajectory.py \
       --overlay src/parking_maneuver/parking_executioner_summary.csv
   ```
3. **Confronta**:
   - Se i triangolini neri dell'overlay cadono **sopra** le curve blu/rosse → la geometria simulata corrisponde alla realtà, manovra OK.
   - Se c'è **shift laterale costante** (tutti i punti spostati in y) → errore di `y_target` o di `LANE_Y_OFFSET` / `nose_offset_x`.
   - Se c'è **shift longitudinale crescente** → errore di `ODOM_SCALE` (scalatura encoder errata).
   - Se gli **archi terminano con yaw residuo** → errore di `theta1` o `yaw_tol_deg` troppo largo.
   - Se `FINAL_ADJUST` termina lontano da `enter_x_final` → errore di `x_tol` o di calibrazione longitudinale del POSITIONING.

Il confronto punto-per-punto tra `<seg>_end` simulato e reale permette di isolare a quale segmento corrisponde l'errore, semplificando la ricerca della causa.

### 14.4 Test manuali senza FSM

Per testare solo l'executioner (saltando il mapping):
```bash
# Forza l'ingresso nello stato "parking"
ros2 topic pub /current_state std_msgs/msg/String "data: 'parking'" --once

# Manda manualmente un ParkingInput (parcheggio destro, slot a x_abs = 1.5-2.2)
ros2 topic pub /parking_input custom_msgs/msg/ParkingInput \
  "{line1_m: 1.5, line2_m: 2.2, car_x_m: 2.5, park_right: true}" --once

# Forza unlock manuale (se rimane bloccato)
ros2 topic pub /unlock_decision std_msgs/msg/Bool "data: true" --once
```

Questo permette di iterare sui parametri dell'executioner senza dover rieseguire tutto il mapping ogni volta.

### 14.5 Problemi comuni

| Problema | Causa probabile | Diagnosi / Soluzione |
|---|---|---|
| La macchina non inizia la manovra | `/current_state` non è `"parking"` | `ros2 topic echo /current_state`; verificare la state machine principale |
| La manovra si ferma a metà segmento | `/current_state` è cambiato (abort) | Cercare `[ABORT]` nei log; verificare il lock del decision handler |
| `ARC_1` non triggera mai | `yaw_tol_deg` troppo stretto + rumore IMU | Aumentare `yaw_tol_deg` a 1.5–2° |
| `ARC_2` chiude con yaw residuo | `yaw_tol_deg` troppo largo | Ridurre `yaw_tol_deg` a 0.5° |
| La macchina non parcheggia centrata in x | `enter_x_start` / `enter_theta1_deg` incoerenti | Rigenerare con `compute_slot_to_params` |
| Shift laterale sistematico | `nose_offset_x` o `y_target` calibrato male | Confronto overlay CSV, ricalibrare offset |
| Deriva crescente col tempo | `ODOM_SCALE` errato | Cronometrare una corsa nota e ricalibrare `ODOM_SCALE` |
| `FINAL_ADJUST` oscilla | `x_tol` troppo stretto + `final_vel` alto | Ridurre `final_vel` o allargare `x_tol` |
| PRE_STEER_* chiude troppo presto | `STOP_VEL_THRESHOLD` troppo alto | Ridurre `STOP_VEL_THRESHOLD` (attenzione a rumore encoder) |
| L'uscita non parte | `EXIT_ENABLED = False` | Impostare `EXIT_ENABLED = True` in `parking_executioner.py` |
| Dopo l'uscita il lanekeeping non riaggancia | `exit_x_clear` troppo corto | Aumentare `exit_x_clear` (deve essere oltre Line2 con margine) |
| `KeyError` all'avvio su un parametro | Il YAML non ha il nuovo campo | Aggiornare `config/parking_params.yaml` con tutti i 14 parametri di [§7.2](#72-sezione-parking_executioner) |

---

## 15. Flusso Operativo Completo

Sequenza temporale tipica di una manovra di parcheggio a destra (tempi indicativi, dipendono dai parametri):

```
t=0s    La state_machine pubblica "parking" su /current_state
        ├── parking_fsm: IDLE → MAPPING
        ├── Pubblica lock_decision("parking")
        └── Inizia ad avanzare con mapping_vel

t=2s    parking_fsm: rileva Line 0 (prima linea)
t=4s    parking_fsm: rileva Line 1 → slot [L0, L1] definito
        └── Valuta: free_r=False, free_l=True

t=5s    parking_fsm: rileva Line 2 → slot [L1, L2] definito
        ├── Valuta: free_r=True
        └── Pubblica ParkingInput(park_right=true) → MAPPING_DONE

t=5s    parking_executioner: riceve /parking_input → IDLE → ENTERING
        ├── Costruisce build_enter_sequence (7 segmenti)
        ├── Snapshot yaw_0 al primo odom
        └── POSITIONING: avanza a positioning_vel con raggio da lanekeeping

t=10s   POSITIONING_end @ car_x ≈ enter_x_start
        └── → PRE_STEER_R: servo a -R_min, attende tau_servo dal fermo

t=11s   ARC_1: retromarcia con R=-R_min, integra yaw_rel fino a -theta1
t=14s   ARC_1_end @ yaw_rel ≈ -49°
        └── → PRE_STEER_L: servo a +R_min

t=15s   ARC_2: retromarcia con R=+R_min, yaw_rel torna a 0
t=18s   ARC_2_end @ yaw_rel ≈ 0°
        └── → PRE_STEER_STR: servo dritto

t=19s   FINAL_ADJUST: rettilineo con vel dinamica verso enter_x_final
t=21s   FINAL_ADJUST_end @ car_x ≈ enter_x_final
        ├── Phase ENTERING → PARKED
        ├── Scrive summary CSV parziale
        └── Attende EXIT_WAIT_SECONDS

t=25s   Fine attesa → PARKED → EXITING
        ├── Costruisce build_exit_sequence (5 segmenti)
        ├── Re-snapshot yaw_0 → yaw_rel riparte da 0
        └── → PRE_STEER_L (uscita)

t=26s   ARC_OUT_1: avanti con R=+R_min, yaw_rel scende a -theta1_exit
t=29s   → PRE_STEER_R → ARC_OUT_2: avanti con R=-R_min, yaw_rel torna a 0
t=32s   ARC_OUT_2_end @ yaw_rel ≈ 0°

t=33s   EXIT_CLEAR: rettilineo avanti fino a exit_x_clear
t=35s   EXIT_CLEAR_end → Phase EXITING → EXIT_DONE
        ├── Scrive summary CSV completo
        └── Pubblica unlock_decision(true)

t=35s+  state_machine passa a un altro stato → reset a IDLE
```
