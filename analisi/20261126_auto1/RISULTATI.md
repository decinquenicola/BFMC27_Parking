# Analisi offline dei bag del 26/11 (run05–run08)

Dati: BEV `/perspective_ROI_frame_topic` (328×153, ~20 Hz), `/scan` (~10 Hz), `/odometry/filtered`, `/odom_encoder`, `/imu/data`, `/motion_control`.
Tempo di riferimento: `log_time` del bag (gli stamp delle immagini sono 0). Misure a terra: piastrella 10×20 cm + fuga 1 cm (passo 11×21 cm), stallo 34×80 cm.

## Risultati principali

| Grandezza | Valore misurato | Valore usato nel codice | Come |
|---|---|---|---|
| Scala reale / encoder (distanza) | **0.53** (LiDAR 0.53–0.54 su 4 run, camera 0.52–0.53) | ODOM_SCALE = 0.974 | distanza da parete col LiDAR e spostamento immagine vs encoder |
| Velocità reale con comando 0.30 m/s | ~0.16 m/s | 0.30 m/s | idem |
| Ritardo camera rispetto all'encoder | 0.60–0.62 s | 0 | fit velocità immagine vs encoder |
| Ritardo LiDAR rispetto all'encoder | 0.02–0.16 s | 0 | variazione distanza frontale vs encoder |
| Scala BEV al centro | 217–227 px/m | 234.7 px/m (`meter_pixel_ratio`) | passo delle fughe |
| Scala BEV ai bordi (trasversale) | 205 px/m a sinistra, 247 px/m a destra | costante | idem, per bande |
| Anisotropia BEV (sx/sy) | ~1.0 (IQR 0.95–1.13) | 1 | ECC affine in curva |
| Asse posteriore rispetto al bordo basso della BEV | 0.455 m dietro (101 px) | tf `bev_frame` 0.405 m | centro di rotazione ECC in curva |
| Verso di rotazione scansioni | CCW standard (ICP/IMU = +0.93…+0.96) | — | ICP in curva |

## Allineamento fra frame (coppie a 6 cm, 220 coppie per run)

| Metodo | Errore vs ECC/odometria |
|---|---|
| Odometria grezza | 7–8 px (≈3.5 cm): inutilizzabile senza correzione |
| Odometria corretta (×0.53, ritardo 0.6 s) | mediana 1.4–1.5 px (≈7 mm), p90 ≈2.7 px (≈1.2 cm) |
| phaseCorrelate (solo traslazione) | entro 2 px dall'ECC nel 62–67% dei casi; ambiguo sul passo periodico delle piastrelle |
| ECC euclideo inizializzato da odometria corretta | converge nel 91–96% delle coppie, correlazione 0.88 |

Scelta: odometria corretta come stima iniziale + ECC come raffinamento.

## Stallo ricostruito (mosaico + Hough sul nastro blu, frame per frame)

| | run08_parchSX | run07_parcheggio2 | Nominale |
|---|---|---|---|
| Lunghezza stallo A (c-c linee) | 0.754 m | 0.744 m | 0.80 m |
| Lunghezza stallo B (c-c linee) | 0.806 m | 0.810 m | 0.80 m |
| Larghezza (c-c linee) | 0.362 m | 0.369 m | 0.34 m (interna?) |
| Passo fughe nel mosaico (x / y) | 10.6 / 22.5 cm | 10.6 / 22.6 cm | 11 / 21 cm |

## Posa a fine manovra di ingresso (stallo A)

| | run08 | run07 |
|---|---|---|
| Centro auto − centro stallo, longitudinale | +0.185 m (in avanti) | +0.156 m |
| idem, laterale | +0.114 m (verso strada) | +0.097 m |
| Imbardata | +0.2° | +1.2° |
| Margine lato strada | −0.033 m (sporge) | −0.016 m |

Incertezza: ±5 cm longitudinale (posizione dell'asse posteriore nella BEV), laterale non nota finché non si misura l'offset laterale della camera.

## File
- `frames_<run>/`: un frame ogni 5 cm + `frames.csv` (tempo, posa, comando, fase, scan più vicino).
- `mosaico_*.png`, `linee_*.png` (giallo lungo strada, rosso trasversali), `stallo_*.png`, `scena_*.png` (occupancy + mosaico + traiettoria + auto), `occupancy_*.png`, `timing_*.png`.
- `../scripts/`: 01_extract → 02_scale → 02b_scale_local → 03_align, 03b…03e (controlli) → 04_mosaic → 04c_lines_frames → 05_occupancy → 05b_scene. Cache in una cartella a scelta (primo argomento).
