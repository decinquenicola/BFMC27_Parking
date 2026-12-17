# Calibrazione camera auto 2 – 02/12/2026

## File da usare
- `risultati/camera_calibration_auto2_PROPOSTA.yaml`: sostituisce `cam0_publisher/calib/camera_calibration.yaml` (stesso formato, letto dal launch). Cambia solo `perspective_matrix` (bev_matrix); dimensioni 328x153 e 4.26 mm/px invariate.
- `risultati/camera_intrinseci_auto2.yaml`: focale e distorsione (formato ROS camera_info).
- `bev/auto2_bev_maps.yaml`: mappa esatta pixel per pixel (cv::remap), alternativa piu' precisa alla bev_matrix.

## Risultati
| Grandezza | Valore |
|---|---|
| Calibrazione lente | 53 immagini, RMS 0.55 px, copertura 62% |
| fx / fy / cx / cy | 1148.3 / 854.4 / 1080.8 / 644.4 px (fx/fy = 1.344: crop GStreamer non applicato) |
| Omografia pavimento (fughe 11x21 cm) | residuo 2 mm (mediana), 7 mm (p90) su ~2.5 m |
| Ripetibilita' fra due posizioni dell'auto | 12 mm mediana, 25 mm p90 |
| Scala BEV nuova (fughe 11 cm) | 11.02 / 11.01 / 10.91 cm a sinistra / centro / destra (prima: ±10%) |
| bev_matrix vs mappa esatta | 0.57 px mediana (2.4 mm), 1.9 px p95 (8 mm) |
| Asse auto | camera ruotata ~2 deg rispetto al centro ottico; da simmetria cofano/LiDAR, confermato dalle corsie nei rettilinei (88.3 vs 88.6 deg) |
| Bordo basso BEV | 0.45 m davanti all'asse posteriore (= bev_offset_forward 0.32 m da base_link di lane_detection) |
| Larghezza nastro blu | ~14 mm (da confermare col metro) |

## Incertezze e cosa conferma il metro
- direzione dell'asse auto: ±1 deg circa; posizione laterale: ±1-2 cm (ipotesi: camera montata sull'asse dell'auto)
- posizione longitudinale dell'asse posteriore: ±2 cm (vincolo di non slittamento, 1236 coppie di frame)
- Prova col metro: auto ferma e allineata alle fughe, scacchiera a terra davanti, misure A-E (vedi procedura).

## Note
- La tf `base_footprint -> bev_frame` (0.405 m) non coincide con quanto usato da lane_detection (0.45 m): va allineata.
- Se si corregge il crop nella pipeline GStreamer, la calibrazione va rifatta.
- `bev/auto2_estrinseci_PRIMA_STIMA_scartata.json`: stima dell'asse dal solo moto (93.6 deg), scartata dal test delle corsie.
- Script: `analisi/scripts/06_calib_lens.py`, `07b_ground_fit.py`, `07c_compare_H.py`, `08*`, `09_make_bev.py`, `09b_heading_lane_test.py`.
