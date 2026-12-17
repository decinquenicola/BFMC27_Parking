# Planner di parcheggio a S – Membri A e B (offline)

> **Ruolo (11/12):** è un planner **di base**. Non abbiamo il codice della macchina (niente accesso SSH), quindi serve come riferimento e banco di prova, non come sostituto del planner di bordo.
> **Da aggiornare:** `raggio_minimo_m` = 0,60 è il valore comandato. Dalle bag del 10/12 il raggio reale con lo sterzo a fine corsa (circa ±20°) risulta circa 0,87 m a sinistra e circa 0,70 m a destra (vedi `analisi/20261210_auto2`).
> Prova veloce con R = 0,87 m: S1 e D1 del Rettilineo restano risolti (1,10 m), ma il margine scende a 2,2 cm.

Aggiornato il 10/12/2026. Lavoro solo sull'auto 2, sulle mappe del Riepilogo Boschina **senza modificarle**.

## Cartelle
- `mappe/rettilineo_run03/`, `mappe/curva_run02/`: Mappa.png e Maschera.png (copie), scene estratte, misure a nastro.
- `risultati/<mappa>_<scala>/`: un piano per stallo/scenario/curva (`piano_*.json` + `piano_*.png`) e un unico `riepilogo.csv`.

## Script
| Script | Cosa fa | Uso |
|---|---|---|
| `estrai_stalli.py` | Membro A: stalli dalla maschera (linee del nastro, poligoni, copertura dei lati, completo/incompleto; nessuna linea inventata) | `python3 estrai_stalli.py mappe/rettilineo_run03 dichiarata` |
| `crea_scena_nastro.py` | Scena ideale per M3: stalli rettangolari con le misure a nastro, posizione e asse presi dalla mappa | `python3 crea_scena_nastro.py mappe/rettilineo_run03` |
| `planner_s.py` | Membro B: S in retromarcia (Bézier cubica o quintica), verifica di curvatura, velocità di sterzo e ingombro | vedi sotto |

`python3 planner_s.py <scena.yaml> <S1|S2|D1|D2|tutti> <cubica|quintica|entrambe> <occupati|liberi|entrambi> [sconfino_cm]`

- La scala è quella dichiarata, 3,7344 mm/px: rispetto al nastro gli stalli risultano entro ±2 cm.
- Riferimento mappa: origine nel pixel in basso a sinistra, X a destra, Y nel senso di marcia, in metri. S = sinistra, D = destra; 1 = primo stallo incontrato, 2 = il più lontano.
- Lo spazio percorribile è la corsia più tutti gli stalli; il nastro si può attraversare.
  - `occupati`: c'è un'auto di 42×20 cm al centro di ogni altro stallo.
  - `liberi`: nessuna auto negli altri stalli.
- Margine di sicurezza 2 cm. Curvatura massima pari al 90% di 1/0,60 m. Per la quintica, variazione di curvatura entro il limite del servo (47°/s a 0,15 m/s).
- `sconfino_cm` è un'ipotesi da verificare: considera libera una fascia oltre la linea di corsia dal lato dello stallo (variabile d'ambiente `SCONFINO_LATO=stallo|opposto|entrambi`, predefinito `stallo`). Va usata solo se a nastro si verifica che il pavimento è libero.
- Il JSON segue ParkingPlan/ParkingSegment: un segmento in retro (direction −1), punti ogni 1 cm con s, x, y, psi, kappa, v = −0,15 m/s, in coordinate mappa, riferiti all'asse posteriore.

## Risultati (curva cubica, altri stalli occupati)
| Mappa | S1 | S2 | D1 | D2 |
|---|---|---|---|---|
| Rettilineo, mappa | OK 1,01 m, margine 4,8 cm | nessuna soluzione | OK 0,95 m, 4,7 cm | nessuna soluzione |
| Rettilineo, nastro | OK 0,95 m, 5,2 cm | nessuna soluzione | OK 0,95 m, 6,0 cm | nessuna soluzione |
| Curva, mappa | stallo incompleto | nessuna soluzione | OK 0,95 m, 3,6 cm | stallo incompleto |

- La cubica richiede circa 20° di sterzo da fermo prima di partire.
- La quintica parte con le ruote dritte, ma è più lunga (1,05–1,17 m) e il margine scende a 2,0–2,6 cm quando gli stalli sono occupati.

**Stalli 2 (S2, D2):** nell'ultima fase il muso dell'auto taglia l'angolo oltre la fine dello stallo, dal lato dello stallo, dove la mappa non ha né stallo né corsia. Le soluzioni compaiono con questa fascia libera oltre la linea:
- D2: almeno 10 cm (0,95 m, margine 3,6 cm);
- S2: almeno 15 cm (1,01 m, margine 2,4 cm).

Da verificare a nastro prima di usarle.

**Limiti noti:**
- Nella Curva la corsia è trattata come una retta.
- Il planner cerca su una griglia, quindi non garantisce l'ottimo.
- Il parcheggio in una sola manovra non è validato sull'auto (Riepilogo). STM32 senza watchdog: una persona sempre accanto all'auto.
