# Perché la manovra è ad archi e non una Bézier

La prima versione del parcheggio seguiva una Bézier cubica: una tabella di raggi R(s) calcolata offline e inviata al basso livello a ogni ciclo, più due archi di correzione alla fine.

## Il problema

- Il servo dello sterzo impiega circa 1 s da un fine corsa all'altro. A 0,15 m/s, in quel tempo l'auto percorre 15 cm.
- La curvatura di una Bézier cambia di continuo e passa per lo zero nel flesso. Il raggio richiesto varia più in fretta di quanto il servo riesca a seguirlo, quindi l'auto disegna una curva in ritardo e smussata rispetto a quella pianificata.
- Per chiudere l'errore servivano gli archi di correzione, e ogni ritocco dei punti di controllo cambiava tutta la curva: la taratura sull'auto era lenta e poco prevedibile.

## La soluzione

- Solo archi a raggio costante. Tra un arco e l'altro l'auto si ferma e il servo si porta al nuovo raggio prima di ripartire (segmenti `PRE_STEER`), così ogni arco viene percorso davvero alla curvatura comandata.
- Ogni arco finisce quando lo yaw relativo raggiunge un valore (`theta1`, `theta2`, 0), non dopo una distanza: lo yaw dell'EKF è affidabile e descrive direttamente l'allineamento con lo stallo.
- Sequenza attuale (`park_geometry.py`): avanti fino a `x_start`, ARC_1 in retromarcia fino a `theta1`, ARC_2 in retromarcia con sterzo opposto fino a `theta2`, ARC_3 in avanti fino a yaw 0. L'uscita ripercorre gli archi al contrario.
- Ogni parametro corregge una cosa sola: `x_start` la posizione lungo lo stallo, `theta1` quanto l'auto entra di lato, `theta2` quanto resta da raddrizzare con l'arco in avanti.

## Formule

Per due archi simmetrici di raggio R e ampiezza θ1 in retromarcia, partendo da yaw 0:

```
Δx = -2 R sin(θ1)
Δy =  2 R (1 - cos(θ1))
```

Dato lo spostamento laterale `y_target` e il centro dello stallo `x_target` (rispetto alla prima linea):

```
θ1      = arccos(1 - y_target / (2 R))
x_start = x_target + 2 R sin(θ1)
```

È il calcolo di `compute_slot_to_params` in `park_geometry.py`; il terzo arco in avanti e la taratura sull'auto correggono il resto.

Il raggio comandato è 0,65 m, ma il servo satura a circa ±20°. Dalle bag del 10/12 il raggio reale a fine corsa è circa 0,70 m a destra e 0,87 m a sinistra: per questo `theta1` e `x_start` sono tarati sull'auto e non presi solo dalle formule.
