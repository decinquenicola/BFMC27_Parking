# Allineamento frame BEV – nota del Membro 2 (03/12/2026)

Piano: "Boschina – Membro 2 – Allineamento dei frame BEV". Dati: bag del 01/12 (`run_on_01–03`, auto 2).
Tre BEV analizzate con gli stessi passi e le stesse metriche:
- **bev_originale**: quella pubblicata dall'auto (20 Hz), parametri del documento di Alessandro (S 248, V0 267, ritardo 0.55 s).
- **bev_v2**: Membro 1 (`genera_bev_v2.py`), rigenerata dai frame `/cam0_frame_topic` (~10 Hz).
- **bev_calibrata**: calibrazione del 02/12 (lente + pavimento + asse auto), dai frame cam0 (~10 Hz).

## Risultati (tabella completa: `risultati/riepilogo_generale.csv`)

| BEV | pre-allineato entro 2 px dall'ECC | mediana / p90 [px] | grezzo entro 2 px | uscita − andata, odometria [cm] | uscita − andata, camera [cm] |
|---|---|---|---|---|---|
| originale | 99.5–100% | 0.31–0.37 / 0.81–0.95 | 68–79% | −1.8 / −2.2 / −3.8 | +1.1 / +0.7 / +0.4 |
| v2 | 99.4–100% | 0.26–0.40 / 0.63–0.92 | 70–73% | −6.3 / −5.1 / −5.5 | −0.3 / −0.9 / −0.9 |
| calibrata | 96.9–99.0% | 0.30–0.39 / 0.75–0.84 | 57–64% | −4.4 / −6.4 / −7.7 | +0.5 / −0.7 / n.d. |

"uscita − andata": distanza fra la stessa linea blu lungo strada vista all'andata e all'uscita, al centro del tratto comune (0.5–1.3 m), rette robuste di Huber. Valori per run 01 / 02 / 03.
Tempi per coppia sul PC: pre-allineato + phaseCorrelate 0.6–0.7 ms, ECC 7–10 ms.

## Conclusioni
1. **Metodo riprodotto e confermato.** Il pre-allineamento elimina l'ambiguità delle piastrelle su tutte e tre le BEV. Test sintetico (rotazioni fino a 5°, errori odometrici fino a 11 px): errore dopo la correzione < 0.06 px; l'ECC sullo stesso test ha un errore proprio di ~0.3 px.
2. **Discrepanza laterale (analisi prioritaria).** Con le pose della camera, le linee dell'uscita coincidono con quelle dell'andata entro ±1.1 cm in tutti i run e su tutte le BEV. Con l'odometria l'uscita risulta sempre più in basso: 2–4 cm con la BEV originale, **4–8 cm con le BEV corrette**. L'ipotesi di una deriva dell'odometria durante la manovra è confermata, ma l'entità sul luogo del parcheggio è 5–7 cm, non 15–20.
3. **Il "dy finale" di 15–25 cm non è un errore sul parcheggio.** Confronta due stime in un riferimento arbitrario: 7–18 cm si accumulano già nell'andata (prima della retromarcia) e il resto nella curva finale di uscita. Con passi di concatenazione di 1.5, 3 o 6 cm il valore non cambia (16–18 cm a fine andata in run_on_03): non è un artefatto della concatenazione.
4. **Residuo laterale sistematico in marcia avanti (~5 cm per metro)**, presente con tutte e tre le BEV. Ha due componenti: una dipende dalla curvatura (≈ −6 cm/m per 1/m in avanti e in retromarcia: compatibile con un errore di ~6 cm sul centro di rotazione o di ~8% sull'ampiezza dello yaw IMU), l'altra appare anche nei tratti che l'odometria considera dritti. Con la BEV originale dipende anche dalla posizione della finestra (da 4.1° a 1.1°: effetto della deformazione). Dai bag non si separano le cause: servono prove controllate.
5. **Distanza camera/odometria**: 0.99 con originale e v2, 0.97 con la calibrata. Il 3% va verificato con il metro (scala della BEV calibrata o encoder).

## Criticità
- `phaseCorrelate` di OpenCV dà uno scarto fisso di 0.5 px se la finestra non ha dimensioni ottimali per la DFT (es. 130 righe). Lo script lo controlla (`cv2.getOptimalDFTSize`). Da verificare nello script di Alessandro e nel futuro nodo ROS2.
- **BEV v2** (misurata rispetto alla calibrazione del pavimento): scala trasversale ~262 px/m (dichiarata 267.8), longitudinale 243–249 px/m: anisotropia ~6%. Ruotata di +1.15° rispetto all'asse auto; asse posteriore a V0 ≈ 242 px (bordo basso ~0.27 m davanti all'asse). Senza correzione della lente lo scarto da una vista dall'alto uniforme ha mediana 1 cm. Da confrontare con la validazione a scacchiera del Membro 1.
- `/cam0_frame_topic` nei bag è a ~10 Hz (sqlite3): bastano per coppie a 3–6 cm a 0.2 m/s, non a velocità più alte.
- Lettura dei bag: la libreria `rosbags` restituisce "database disk image is malformed" su run_on_02/03, mentre `sqlite3` legge tutto senza `ORDER BY`. I bag sono integri.
- Per bev_calibrata/run_on_03 nessuna linea in comune riconosciuta dalla camera (tratto comune troppo corto).

## Prove da fare sulla macchina (insieme)
1. **Dritto senza lane keeping**: 3 m a 0.15 m/s con `drive_straight.py`, nastro sul pavimento all'inizio e alla fine sotto l'asse posteriore; misurare lo spostamento laterale reale col metro e registrare cam0 + odometria. Separa deriva reale, asse della camera e odometria.
2. **Cerchio a sterzo fisso**, a sinistra e a destra, un giro completo: rotazione reale (allineando alle fughe) contro yaw IMU, e centro di rotazione. Spiega il termine proporzionale alla curvatura.
3. **Metro per V0** di ciascuna BEV (asse posteriore rispetto al bordo basso).
4. Registrare con MCAP per avere cam0 a frequenza piena.
5. Poi il nodo ROS2: coppie consecutive, pre-allineamento, phaseCorrelate sul residuo con ROI di dimensione DFT ottimale, scarto se risposta < 0.45 o residuo > 10 px.

## Aggiornamento 04/12 – prova dell'ECC euclideo per la rotazione
Variabile `ROT_ECC` di `allinea_bev.py` (`no` | `curve` | `sempre`): dopo il pre-allineamento + phaseCorrelate, ECC euclideo inizializzato dalla stima corrente (50 iterazioni, eps 1e-5, gaussFilt 5, maschera valida). Risultato usato solo se correlazione > 0.6, rotazione entro 2° dall'odometria e traslazione entro 3 px. Risultati in `risultati/<bev>_ecc_curve` e `_ecc_sempre`.

| BEV | convergenza | tempo/coppia | rot. ECC / rot. IMU in curva | scarto medio per coppia (dev. std) | yaw a fine run: IMU → con ECC |
|---|---|---|---|---|---|
| calibrata | 89–95% | 2.8–3.2 ms | 0.99–1.00 | −0.05 to −0.06° (0.50–0.58°) | +55→+51, +90→+85, −2→−6 |
| v2 | 86–92% | 3.8–4.2 ms | 1.02–1.05 | −0.05 to −0.10° (0.42–0.49°) | +52→+48, +84→+79, −2→−8 |
| originale | 98–99% | 2.8–3.0 ms | 0.97–0.99 | +0.04 to +0.10° (0.42–0.44°) | +55→+60, +90→+95, −3→+8 |

Conclusioni:
- In curva l'ECC conferma l'ampiezza della rotazione dell'IMU entro 1–5%: **nessun errore di scala dello yaw**. Il termine del residuo laterale proporzionale alla curvatura va quindi attribuito al centro di rotazione (V0, ~6 cm), non all'IMU.
- Coppia per coppia l'ECC è molto più rumoroso dell'IMU (±0.4–0.6°) e ha uno scarto sistematico il cui segno dipende dalla BEV: concatenato, porta l'imbardata fuori di 4–10° a fine run.
- Con l'ECC sulla rotazione la misura andata/uscita non migliora (il tratto comune si accorcia, scarti da −0.5 a −2.8 cm).
- **Raccomandazione**: rotazione sempre dall'IMU; ECC non nel nodo online. Resta utile offline come riferimento di confronto.

## Aggiornamento 04/12 – come usare l'ECC
Prove su bev_calibrata, 3 run (`ROT_ECC=trasl | trasl_solo`, `PASSO_M=0.10`; risultati in `risultati/bev_calibrata_ecc_*` e `_base_10cm`).

| Variante | convergenza | tempo | accordo con phaseCorrelate | linee uscita−andata (camera) |
|---|---|---|---|---|
| ECC **solo traslazione** sul frame pre-allineato con l'IMU, init da phaseCorrelate | 100% | 1.4 ms | mediana 0.22–0.28 px, p95 0.7–0.9 px | +0.6/+0.7, −0.4/−0.7 cm (come phaseCorrelate) |
| idem, init zero (senza phaseCorrelate) | 100% | 1.5–1.8 ms | identico sui dati reali | identico |
| ECC euclideo su frame a 10 cm | 79–81% | 3.2–3.5 ms | rotazione: scarto −0.03/−0.23°, std 0.64–0.72° | −1.4, −3.0 cm (peggio del riferimento a 10 cm: −1.0/+0.5) |

Test sintetico (errore odometrico noto fino a 11 px): ECC traslazione 0.001–0.05 px contro 0.01–0.10 px di phaseCorrelate; partendo da zero, con errore di 11 px e rotazione di 5°, una volta su tre l'ECC aggancia un minimo sbagliato (6.9 px).

**Schema consigliato con ECC**: rotazione dall'IMU → pre-allineamento → phaseCorrelate (stima grossolana robusta, scarto se risposta < 0.45 o residuo > 10 px) → ECC `MOTION_TRANSLATION` inizializzato da phaseCorrelate (affinamento) → accetta se correlazione > 0.6 e |ECC − phaseCorrelate| < 3 px, altrimenti tiene phaseCorrelate. ECC euclideo/affine solo offline.
