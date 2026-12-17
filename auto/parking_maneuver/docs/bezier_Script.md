## Obiettivo
Lo script deve accettare 4 punti di una curva cubica di bezier e tirare fuori una look up table salvata come csv con il nome "parking_trajectory.csv". Il file avrà la struttura:

> type,x_rel_m,y_rel_m,arc_dist_m,radius_m
P0,0.0000,0.0000,,
P1,-1.2400,0.0214,,
P2,-1.1030,0.2716,,
P3,-1.4288,0.4450,,
POINT,0.0000,0.0000,0.0000,9.1329
POINT,-0.0124,0.0002,0.0124,8.9721
POINT,-0.0247,0.0005,0.0247,8.8137

Deve quindi stampare per 500 campioni i raggi di curvatura della bezier e la distanza cumulativa in quanto mi servono punti di riferimento per assegnare i raggi.

Fammi inserire hard coded i 4 punti nel codice con coordinate X e Y.

Salva lo script in src/parking_maneuver/scripts/calculate_bezier.py.
Salva il csv in src/parking_maneuver/csv/parking_trajectory.csv