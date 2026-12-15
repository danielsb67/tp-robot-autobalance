# Idées hors TP (à regarder après la partie 4)

| # | Idée | Pourquoi | État |
|---|------|----------|------|
| 1 | **Autocorrection de la consigne** (commande `m`) | L'angle d'équilibre change si la batterie bouge ; une boucle lente recale la consigne d'après la moyenne de u | Codé, à tester : `m0.01`, si la consigne part à la dérive → `m-0.01` |
| 2 | **Zone morte par moteur** (`x` / `y`) | Une roue oscille plus que l'autre | Codé, valeur `y` à trouver |
| 3 | Gains en dur + démarrage auto sans USB | Démo sans câble qui perturbe l'équilibre | À faire une fois les gains trouvés |
| 4 | Module Bluetooth HC-05 sur Serial1 | Régler p/i/d sans câble | Idée |
| 5 | Fixer rigidement la batterie | Centre de gravité stable → consigne stable | Mécanique |
| 6 | Réparer l'encodeur droit → boucle de vitesse externe (cascade) | Empêche le robot de dériver en translation | Matériel |
| 7 | Mesurer la tension batterie (pont diviseur sur A0) | Corriger les gains quand la batterie se vide (facteur 255/Vbat) | Idée |
| 8 | Auto-réglage par relais (Åström-Hägglund) | Le robot trouve lui-même kp/kd | Idée |
| 9 | Commande par retour d'état LQR | Le modèle d'état existe déjà dans pid_script.m | Idée |
| 10 | Kalman sur le lacet (yaw) + consigne de direction | Piloter le robot | Après partie 4 |
| 11 | Corriger les constantes encodeur (700 impulsions/tour) | ToRPM / theta_Step faux | Petit fix |
| 12 | Script Python de capture série → CSV → courbes | Figures propres pour le rapport | Idée |
| 13 | Rejet des mesures accéléro quand la norme de l'accélération est loin de 1 g (ou R adaptatif dans Kalman) | Les pics de psi_acc dus aux accélérations du robot ne sont pas du bruit gaussien ; plus efficace qu'un filtre médian, sans retard | Idée |
