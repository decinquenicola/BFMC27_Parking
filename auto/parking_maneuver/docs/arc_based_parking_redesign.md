# Redesign della manovra di parcheggio: da Bezier ad archi a R costante

> **Stato**: proposta tecnica, non ancora implementata.
> Questo documento riassume l'analisi dell'attuale approccio Bezier, i suoi
> limiti, e la proposta di sostituzione con una manovra a 2 archi a raggio
> costante con switch su yaw. Va letto prima di mettere mano a
> `parking_executioner.py`.

---

## 1. Contesto: come funziona oggi il parcheggio

Il package `parking_maneuver` gestisce parcheggio parallelo autonomo tramite
due nodi: `parking_fsm` (mapping degli slot) e `parking_executioner`
(esecuzione della manovra). L'executioner attuale legge **quattro CSV** per
ciascun lato (`right_park/`, `left_park/`):

| File | Cosa contiene | Come è usato |
|---|---|---|
| `bezier_in.csv` | LUT Bezier cubica, 502 punti `(arc_dist, R)` | Retromarcia ingresso |
| `correction_in.csv` | Arco singolo a R costante | Avanti, raddrizza |
| `correction_out.csv` | Arco singolo a R costante | Indietro, scollega |
| `bezier_out.csv` | LUT Bezier (letta a ritroso) | Avanti, uscita |

Il comando inviato al basso livello è `MotionControl(vel, radius)`. La
posizione lungo la curva è data da `_exec_dist`, integrale di
`|v_encoder| * dt * ODOM_SCALE`. Il basso livello accetta **solo** il raggio
di curvatura `R` (non l'angolo di sterzo).

---

## 2. Perché la Bezier non funziona bene

### 2.1 Vincolo hardware: servo lento

Misure pratiche del veicolo:

- velocità di manovra: ~`0.15 m/s`
- tempo lock-to-lock del servo: ~`1.0 s`

Durante un cambio completo della sterzata la macchina percorre **15 cm**.

La Bezier cubica ha curvatura che varia continuamente lungo l'arco e
attraversa un punto di flesso (passaggio per `R = inf`). L'executioner manda
al basso livello un setpoint `R(s)` aggiornato ad ogni ciclo, ma il servo
non riesce a inseguirlo: la curva *reale* disegnata dalla macchina è una
versione filtrata e sfasata della Bezier nominale.

### 2.2 Sintomi osservati

1. Servono i due archi `correction_in` / `correction_out` *in aggiunta*
   alla Bezier per chiudere l'errore residuo. Sono toppe geometriche, non
   parte naturale della curva.
2. `ODOM_SCALE = 0.974` e' una costante moltiplicativa fissa che compensa
   un errore sistematico nell'integrazione. La sua esistenza dimostra che
   la geometria reale non corrisponde a quella nominale.
3. Il tuning dei punti di controllo Bezier (P1, P2) e' non locale: cambiare
   un punto modifica curvatura, lunghezza e forma di tutta la curva.
4. La manovra e' molto consistente (replica se stessa) ma in modo opaco:
   ogni iterazione di tuning richiede di ricalcolare l'intera LUT e
   riprovare sul veicolo.

### 2.3 Conclusione dell'analisi

Con un servo da 1 secondo lock-to-lock **qualsiasi traiettoria a curvatura
non costante e' una bugia**: il setpoint cambia piu' velocemente di quanto
il servo possa inseguirlo. La consistenza attuale viene dalle correction,
non dalla Bezier. Vale la pena buttare la Bezier e ripensare la manovra
sulla base dei vincoli hardware reali.

---

## 3. La proposta: 2 archi a R costante + switch su yaw

### 3.1 Idea di fondo

- Sostituire la Bezier con **due archi a raggio R = R_min costante**, di
  segno opposto, percorsi in retromarcia.
- Tra un arco e l'altro: **stop completo + cambio sterzata + attesa
  `tau_servo`**. Solo dopo si riparte. Cosi' il servo arriva fisicamente al
  setpoint *prima* che la macchina si muova, e ogni arco e' a curvatura
  davvero costante.
- Trigger di passaggio tra fasi: **yaw assoluto rispetto allo yaw iniziale**,
  non distanza percorsa. Lo yaw fuso BNO055+EKF non drifta, ed e' la
  quantita' geometricamente significativa per allineare la macchina allo
  slot.
- Eventuale segmento finale dritto (`R = 9.0`) per centrare la posizione
  longitudinale `x`.

Tre soli valori distinti di `R` durante tutta la manovra: `-R_min`,
`+R_min`, `9.0`.

### 3.2 Geometria della manovra (vista dall'alto)

```
            corsia                         slot occupato
   ───────────────────────────────────  ────────────────
   →→→ posizione iniziale, yaw=0
        ┌───┐
        │ M │  ─────────►                 ┌───┐
        └───┘                             │ X │
                                          └───┘
                                          ┌───┐
                                          │ X │
                                          └───┘
   ─────────  Line1  ─────────  Line2  ────────────────
                     [    SLOT LIBERO    ]
                     ┌───┐ posizione finale, yaw=0
                     │ M │
                     └───┘

   1) Posizione iniziale a (x_start, 0, yaw=0) sopra la corsia.

   2) ARC_1: sterzo MAX a destra (R = -R_min), retromarcia
              ╲
               ╲    ←  raggio R_min costante
                ╲
                 ╲                  yaw passa da 0 a -theta1
                  ╲                 (la macchina "punta" verso lo slot)
                   M  yaw=-theta1

   3) ARC_2: sterzo MAX a sinistra (R = +R_min), retromarcia
                   ╱
                  ╱    ←  raggio R_min costante
                 ╱
                ╱                   yaw torna da -theta1 a 0
               M  yaw=0             (parallela allo slot)

   4) FINAL_ADJUST: dritto, +/- qualche cm per centrare in x.
```

### 3.3 Cos'e' `theta1`

`theta1` e' l'**angolo di yaw raggiunto a fine ARC_1**. E' l'unico angolo
che descrive la geometria della manovra: il secondo arco riporta la
macchina a yaw = 0 percorrendo lo stesso angolo in senso opposto.

- `theta1` grande -> la macchina si inclina molto -> entra piu' lateralmente
  nello slot ma anche retrocede molto.
- `theta1` piccolo -> manovra piu' delicata in spazio longitudinale ma
  insufficiente a entrare nello slot.

### 3.4 Formule chiuse della manovra a 2 archi simmetrici

Partendo da `(x_start, 0, yaw=0)` e percorrendo i due archi di ampiezza
`theta1` con raggio `R_min`:

```
Delta_x = -2 * R_min * sin(theta1)        (negativo: si va indietro)
Delta_y = +2 * R_min * (1 - cos(theta1))  (positivo verso lo slot)
Delta_yaw = 0                              (parallela allo slot)
```

Posizione finale a fine ARC_2:

```
x_end = x_start - 2 * R_min * sin(theta1)
y_end = 2 * R_min * (1 - cos(theta1))
yaw_end = 0
```

### 3.5 Tabella di riferimento (R_min = 0.65 m)

| theta1 | Delta_y (laterale) | Delta_x (retro) |
|---|---|---|
| 30° | 0.174 m | 0.650 m |
| 40° | 0.302 m | 0.836 m |
| **49°** | **0.434 m** | **0.981 m** |
| 60° | 0.650 m | 1.126 m |

### 3.6 Inversione: dato lo slot, ricava i parametri

Dato `y_target` (offset laterale tra centro corsia e centro slot) e
`x_target` (centro longitudinale dello slot, in coordinate locali rispetto
a Line 1):

```
theta1   = arccos( 1 - y_target / (2 * R_min) )
x_start  = x_target + 2 * R_min * sin(theta1)
```

Tre numeri (`x_start`, `theta1`, `x_final`) per tre vincoli geometrici
(`x`, `y`, `theta`). Sistema esattamente determinato. **I tre parametri
sono ortogonali**: cambiarne uno modifica un solo aspetto della manovra.

---

## 4. Statico vs dinamico: scelta progettuale

Lo slot della competizione e' **fisso** in dimensioni e posizione relativa.
La tentazione e' calcolare `theta1` e `x_start` a runtime, dentro
`_cb_parking_input`, partendo dai dati misurati dal mapping. **Non lo
facciamo.**

### 4.1 Perche' statico

1. **Ripetibilita' assoluta**: gli input al runtime sono sempre identici,
   quindi la manovra e' bit-per-bit la stessa ad ogni esecuzione.
2. **Nessun rumore di misura propagato**: se `parking_fsm` misura `line1_m`
   con 1 cm di rumore, una manovra calcolata dinamicamente sarebbe
   leggermente diversa ogni volta. Statico = nessuna propagazione.
3. **Tuning chirurgico**: ogni numero del YAML ha un significato geometrico
   chiaro e si tuna a mano in pochi tentativi.
4. **Debug semplice**: se la manovra fallisce, i parametri non possono
   essere "cambiati silenziosamente da un input"; sono sempre gli stessi.

### 4.2 Cosa e' dinamico (poco)

L'unica cosa che cambia tra una manovra e l'altra e' l'**origine** del
frame locale (`car_x_local = car_x_m - line1_m`). Tutti i parametri della
manovra sono espressi in coordinate locali rispetto a Line 1, quindi sono
indipendenti dalla posizione assoluta dello slot.

### 4.3 Helper offline per ricavare i parametri

Si fornisce uno script `scripts/compute_parking_geometry.py` (offline,
non runtime) che prende le misure del parcheggio e stampa i tre valori
da copiare nel YAML:

```
$ python3 scripts/compute_parking_geometry.py
Inputs:
  R_min          = 0.650 m
  slot_width     = 0.500 m
  slot_length    = 0.700 m
  lane_y_offset  = 0.450 m
  car_length     = 0.380 m
  wheelbase      = ...
  ...

Computed:
  enter_theta1_deg = 49.18
  enter_x_start    = 1.547
  enter_x_final    = 0.450

  Copia questi valori in config/parking_params.yaml.
```

E' lo stesso pattern di `calculate_bezier.py` di oggi: lo script vive
nello scripts/, viene lanciato a tavolino, il nodo legge solo i numeri
"congelati" nel YAML.

---

## 5. FSM e segmenti

### 5.1 Sequenza di ingresso

| # | Stato | vel | R | Trigger di uscita |
|---|---|---|---|---|
| 1 | `POSITIONING` | `+positioning_vel` | da `/lanekeeping/cmd_vel` | `x_local >= enter_x_start` |
| 2 | `PRE_STEER_R` | `0` | `-R_min` | `t >= tau_servo` |
| 3 | `ARC_1` | `-park_vel` | `-R_min` | `yaw_rel <= -enter_theta1` |
| 4 | `PRE_STEER_L` | `0` | `+R_min` | `t >= tau_servo` |
| 5 | `ARC_2` | `-park_vel` | `+R_min` | `yaw_rel >= 0` |
| 6 | `PRE_STEER_STR` | `0` | `9.0` | `t >= tau_servo` |
| 7 | `FINAL_ADJUST` | `+/-final_vel` | `9.0` | `|x_local - enter_x_final| <= x_tol` |
| 8 | `PARKED` | `0` | `9.0` | `t >= EXIT_WAIT_SECONDS` (se `EXIT_ENABLED`) |

`FINAL_ADJUST` decide il segno della velocita' in base a
`sign(enter_x_final - x_local)` -> puo' sia avanzare che retrocedere per
centrare la posizione longitudinale.

### 5.2 Sequenza di uscita

Speculare, in avanti:

| # | Stato | vel | R | Trigger di uscita |
|---|---|---|---|---|
| 9  | `PRE_STEER_L` | `0` | `+R_min` | `t >= tau_servo` |
| 10 | `ARC_OUT_1` | `+park_vel` | `+R_min` | `yaw_rel >= +exit_theta1` |
| 11 | `PRE_STEER_R` | `0` | `-R_min` | `t >= tau_servo` |
| 12 | `ARC_OUT_2` | `+park_vel` | `-R_min` | `yaw_rel <= 0` |
| 13 | `EXIT_DONE` | `0` | `9.0` | publish `unlock_decision` |

Niente fase di `correction_out` separata: i due archi di uscita riportano
la macchina sia fuori dallo slot sia parallela alla corsia.

### 5.3 Lato sinistro

Tutto quello sopra e' descritto per parcheggio a **destra**. Per il
sinistro, come gia' avviene oggi, il segno dei raggi e dei target di yaw
viene flippato a runtime da `_side_sign()`. **Stessi numeri nel YAML, due
manovre speculari.**

---

## 6. Nuovo `parking_params.yaml` (sezione executioner)

```yaml
parking_executioner:
  ros__parameters:
    control_rate_hz: 50.0

    # ── Hardware ─────────────────────────────────────────────
    R_min: 0.65            # raggio minimo veicolo [m]
    tau_servo: 1.0         # tempo lock-to-lock servo [s]

    # ── Velocita' manovra ────────────────────────────────────
    positioning_vel: 0.15  # m/s, avanti, fino a x_start
    park_vel: 0.12         # m/s, |vel| degli archi
    final_vel: 0.10        # m/s, |vel| del FINAL_ADJUST

    # ── Geometria parcheggio (lato destro; il sinistro usa
    #     side_sign per flippare i segni) ───────────────────
    enter_x_start: 1.55    # x_local di inizio ARC_1 [m]
    enter_theta1_deg: 49.0 # ampiezza ARC_1 (e ARC_2) [deg]
    enter_x_final: 0.45    # x_local target FINAL_ADJUST [m]

    exit_theta1_deg: 49.0  # ampiezza archi di uscita
    exit_x_clear: 1.50     # safety: x_local oltre cui considerare
                           # l'uscita conclusa anche se yaw non torna

    # ── Tolleranze ───────────────────────────────────────────
    pos_tol: 0.03          # tolleranza POSITIONING -> x_start [m]
    yaw_tol_deg: 1.0       # tolleranza switch su yaw [deg]
    x_tol: 0.02            # tolleranza FINAL_ADJUST [m]
```

**Sette numeri tunabili** (piu' tre velocita' che non incidono sulla
geometria). Tutti ortogonali, ognuno con un significato geometrico
isolato.

---

## 7. Cosa cambia rispetto a oggi

### 7.1 File rimossi (spostati in `OLD/bezier_v1/`)

- `parking_maneuver/parking_executioner.py` (versione Bezier)
- `scripts/calculate_bezier.py`
- `scripts/parking_planner.py`
- `scripts/bezier_analysis.png`
- `csv/right_park/`, `csv/left_park/`, `csv/parking_trajectory.csv`
- Si aggiunge un `OLD/bezier_v1/README.md` che spiega come ripristinare
  l'approccio Bezier se necessario.

### 7.2 File nuovi

- `parking_maneuver/parking_executioner.py` riscritto da zero (~250 righe
  vs. 650 attuali). Struttura a lista di `Segment` con trigger generici
  (`YawDelta`, `XLocal`, `TimeElapsed`, `LanekeepingUntilXLocal`).
- `scripts/compute_parking_geometry.py` helper offline.

### 7.3 File invariati

- `parking_maneuver/parking_fsm.py` (mapping)
- `launch/parking.launch.py`
- `package.xml`, `setup.py`
- `OLD/` contenuti preesistenti

### 7.4 Concetti che spariscono

- LUT, interpolazione binaria, `_load_bezier_csv`, `_load_correction_csv`
- `ODOM_SCALE` come parametro critico (rimane solo come fattore di
  correzione marginale per il summary CSV — i trigger principali sono su
  yaw, non su distanza)
- Punti di controllo Bezier P0..P3
- Curve a curvatura variabile

### 7.5 Cosa sopravvive del codice attuale

- Frame di riferimento locale (Line 1 = origine)
- Integrazione di posa con yaw da EKF + velocita' da basso livello
- `_side_sign()` per right/left
- Lock decision / unlock decision verso `prediction_handler`
- Topic, QoS, gestione `/current_state` per safety abort
- Summary CSV con le posizioni chiave della manovra
- `EXIT_ENABLED`, `EXIT_WAIT_SECONDS` come oggi

---

## 8. Misure necessarie per il calcolo iniziale

Per generare i valori di default dei parametri YAML servono le seguenti
misure del veicolo e del parcheggio della competizione:

- `R_min` reale del veicolo (limite meccanico, verificato — il `0.65`
  della Bezier era nominale)
- Larghezza slot (perpendicolare alla corsia)
- Lunghezza slot (lungo la corsia, da Line 1 a Line 2)
- Distanza laterale tra centro corsia (dove la macchina sta in
  lanekeeping) e centro slot -> e' la `Delta_y` desiderata
- Lunghezza macchina (per margine longitudinale)
- Passo macchina `L` (wheelbase)
- Posizione di Line 1 e Line 2 rispetto ai bordi reali dello slot
  (linee disassate o coincidenti?)

Una volta noti questi numeri si lancia
`compute_parking_geometry.py` una sola volta e si copiano i valori nel
YAML.

---

## 9. Punti aperti / da verificare

- **`tau_servo` esatto**: stimato a 1.0 s. Vale la pena uno script di
  misura che mandi `R = -R_min` da fermo e registri l'istante in cui yaw
  inizia a cambiare. Non blocca l'implementazione, ma migliora il default.
- **`R_min` reale**: il valore nominale 0.65 m e' il limite meccanico
  vero, o un margine conservativo? Se la macchina puo' fare 0.55 reali,
  conviene usare quello: piu' angolo per metro percorso -> manovra
  piu' compatta.
- **Drift yaw** durante 30 s di manovra in retromarcia: misurato come
  trascurabile, ma vale la pena verificarlo nel test di validazione
  finale registrando `yaw_rel` a inizio e fine manovra.
- Nel `FINAL_ADJUST`: se `enter_x_final` viene posto leggermente piu'
  avanti del centro reale, la macchina termina con un margine extra dal
  bordo posteriore dello slot. Margine di sicurezza utile.

---

## 10. Riassunto: 2 colonne, vecchio vs nuovo

| Aspetto | Bezier (oggi) | Archi a R_min (proposto) |
|---|---|---|
| Curve totali | 4 (2 Bezier 502-pt + 2 archi) | 4 archi a R costante (2 in + 2 out) |
| Valori di R distinti | continuo da `-R_min` a `+inf` a `+R_min` | 3 soli (`-R_min`, `+R_min`, `9.0`) |
| Trigger di switch | `_exec_dist >= bezier_total` | `yaw_rel >= theta_target` |
| Parametri tunabili | P0..P3 (4 punti × 2 coord) + 2 correction | 3 numeri geometrici |
| Ortogonalita' tuning | no (P1 modifica tutta la curva) | si' (theta1 / x_start / x_final) |
| Risposta servo | inseguimento continuo, sempre in ritardo | setpoint costante per arco |
| `ODOM_SCALE` critico | si' (`0.974`) | no |
| File di traiettoria | 4 CSV per lato, 502 punti ciascuno | nessuno (3 numeri nel YAML) |
| Smoothness | alta | bassa (stop+steer+go) |
| Ripetibilita' | buona, ma per chiusura empirica delle correction | massima per costruzione |
| Tunabilita' | difficile (non locale) | semplice (chirurgica) |
