# Analisi bag del 01/12, seconda auto (run_on_01, 02, 03; sqlite3)

Parametri stimati per questa auto (usati per mosaico e allineamento):
- encoder: corretto (comando 0.20 -> 0.199, ±0.15 -> 0.142/0.152 m/s); K = 1.0
- ritardo camera rispetto all'encoder: 0.51-0.62 s (uguale alla prima auto)
- scala BEV longitudinale: ≈ 248 px/m al centro (fughe 250, ECC 243-255, moto 235-244); trasversale 216 (sx) → 305 (dx) px/m
- asse posteriore: 267 px sotto il bordo alto della BEV (≈ 0.46 m dietro il bordo basso)
- distorsione: forte a barile (visibile in cam0 e nella BEV)
- allineamento odometria+ECC: errore mediano 1.6-1.7 px (≈ 7 mm), p90 ≈ 3.5 px
- passo fughe nel mosaico: 11.0 / 20.8-23.1 cm (atteso 11 / 21)

| | run_on_01 | run_on_02 | run_on_03 |
|---|---|---|---|
| Durata / guida (ON) | 82.8 / 49 s | 74.2 / 52 s | 53.7 / 42 s |
| Passo linee trasversali | 0.78, 0.82 m | 0.77, 0.82 m | 0.78, 0.83 m |
| Posa finale: errore longitudinale | −0.05 m | 0.00 m | ≈ +0.06 m (stima manuale) |
| errore laterale | +0.01 m | +0.06 m | ≈ +0.04 m (stima manuale) |
| imbardata | −2.1° | −2.8° | −2.0° |
| var EKF x / y a fine run | 14 / 1070 m² | 101 / 4690 m² | 433 / 7550 m² |

Laterale: affetto dalla scala trasversale non uniforme della BEV (la linea esterna cade dove la scala è +15-20%).
File: frames_run_on_0X/ (frame ogni 5 cm, CSV, 7 immagini cam0), mosaico_/linee_/stallo_/scena_/occupancy_/timing_run_on_0X.png, panoramica_20261201.png.
