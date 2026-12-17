# Analisi bag – indice

| Cartella | Giornata | Auto | Bag (in `bags/<data>/`) | Formato |
|---|---|---|---|---|
| `20261126_auto1/` | 26/11/2026 | prima auto | run01, run02_fermo, run04_ruote_alzate, run05_terra, run06_terra_con_cartelli, run07_parcheggio2, run08_parchSX | MCAP |
| `20261201_auto2/` | 01/12/2026 | seconda auto | run_on_01, run_on_02, run_on_03 | sqlite3 (.db3) |

Ogni cartella contiene `RISULTATI.md` (numeri e conclusioni), `frames_<run>/` (un frame BEV ogni 5 cm + `frames.csv`; per l'auto 2 anche immagini originali `cam0_*.png`) e le figure per run: `mosaico_`, `linee_` (+ .json), `stallo_`, `scena_`, `occupancy_`, `fusione_`, `hough_`, `blu_`, `timing_`.
`scripts/` è comune alle due giornate. `_da_cancellare/` contiene due immagini provvisorie: si può eliminare.

## Parametri per rilanciare gli script

Argomenti: `<cache> <run> <cartella_output> S V0 K LAG` (S = px/m della BEV, V0 = riga pixel dell'asse posteriore, K = scala odometria, LAG = ritardo camera in s).

| Auto | Estrazione | S | V0 | K | LAG |
|---|---|---|---|---|---|
| 1 (26/11) | `01_extract.py` | 222 | 254 | 0.53 | 0.60 |
| 2 (01/12) | `01b_extract_db3.py` | 248 | 267 | 1.00 | 0.60 |

Esempio (auto 2): `python3 scripts/04_mosaic.py <cache> run_on_01 20261201_auto2 248 267 1.0 0.6`, poi `04b_lines.py`, `04c_lines_frames.py`, `05_occupancy.py`, `05b_scene.py` con la stessa cartella di output.
Per l'auto 1, `04_mosaic.py` senza gli ultimi quattro argomenti usa già i valori della prima riga.
