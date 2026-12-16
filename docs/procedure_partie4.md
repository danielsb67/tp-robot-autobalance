# Partie 4 – Procédure sur le robot

## 1. Mesure du bruit (4.1)

1. Poser le robot à plat, immobile, sur une table qu'on ne touchera pas (moteurs non alimentés). Le laisser sous tension 2 à 3 minutes avant la mesure : le biais du gyro bouge pendant que le capteur chauffe.
2. VS Code : ouvrir Arduino/IMU_noise/IMU_noise.ino, carte Arduino Mega 2560, puis Upload.
3. Fermer le moniteur série de VS Code (sinon le port est occupé).
4. Dans un terminal, à la racine du dépôt (une seule fois : pip install pyserial) :
   python tools/capture_serial.py COM5 --out data.csv
   en remplaçant COM5 par le port de la carte (visible dans la barre d'état de VS Code).
5. Attendre 5 minutes : la LED 13 clignote pendant l'acquisition, puis reste allumée. Le script s'arrête tout seul à « # FIN ». Ne pas toucher la table.
6. Sans Python : moniteur série à 115200 bauds, taper s, attendre la fin, copier les lignes de valeurs dans data.csv (sans les lignes qui commencent par #).

## 2. Analyse Matlab

1. Lancer kalman_analyse.m depuis la racine du dépôt (data.csv à côté du script). Les figures sont enregistrées dans figures_partie4/ (sans le suffixe _simule cette fois), puis fermées.
2. Relever dans la console : moyennes, écarts-types et variances de psi_acc et psi_gyro, le biais (moyenne du gyro), les rapports mesure/datasheet, R_measure et Q_angle proposés, K0 permanent et l'alpha équivalent.
3. Remplir les [Valeur : …] du rapport, remplacer les figures _simule par les nouvelles et supprimer les anciennes.

## 3. Kalman sur le robot (4.2)

1. Ouvrir Arduino/robot/robot.ino et faire l'Upload. Moniteur série à 115200, robot immobile pendant la mesure du biais au démarrage.
2. Entrer les valeurs mesurées, telles qu'affichées par Matlab : n (R_measure), q (Q_angle), b (Q_bias). Exemple : n0.13 puis q0.000064 puis b0.003. La commande ? affiche l'état (Q, R, K0, 1 - alpha_cf, biais estimé).
3. Taper f (affichage de comparaison) puis l (20 lignes par seconde), et ouvrir le Serial Plotter.
4. Robot immobile : comparer le bruit de cf et de kf, et K0x100 à 1-a_x100 (attendu : K0 proche de 1 - alpha_cf). [Capture]
5. Pencher le robot à la main, lentement puis vite : kf et cf doivent suivre sans retard visible et sans dépasser. Regarder biais_kf : il doit rester stable. [Capture]
6. Régler en direct :
   - m plus grand : moins de confiance dans l'accéléro, angle plus lisse mais qui revient plus lentement (K0 baisse) ;
   - q plus grand : plus de confiance dans l'accéléro, angle plus bruité ;
   - b plus petit : biais plus stable mais qui suit moins vite une dérive.
7. Taper k pour que le Kalman pilote le PID (? doit afficher « Filtre = KALMAN »), puis g pour lancer les moteurs, avec les gains PID de la partie 3. Comparer l'équilibre avec le complémentaire (k à nouveau). [Capture]
8. Optionnel : mesurer la durée de kf.update() avec micros() (elle doit être très inférieure à 10 ms).

## Ce qu'il faut observer

- psi_acc bruité mais centré ; gyro intégré qui dérive (pente égale au biais).
- Un sigma gyro du même ordre que 0,005 multiplié par la racine de 256, soit environ 0,08 deg/s ; un sigma acc d'environ 0,37 deg (DLPF par défaut).
- Un K0 qui part de 0, se stabilise en quelques secondes et reste ensuite constant : le Kalman permanent est un complémentaire avec alpha = 1 - K0, plus une correction du biais.
