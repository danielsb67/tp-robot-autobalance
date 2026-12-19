// Robot auto-balancé : toutes les 10 ms, on mesure l'angle (complémentaire ou Kalman),
// le PID calcule la commande des moteurs et la cascade corrige la consigne avec la vitesse de la roue.
// Tous les réglages se changent en direct depuis le moniteur série (115200 bauds).
#include "timer.h"
#include "driveMotors.h"
#include "encoder.h"
#include "imu.h"
#include "pid.h"
#include "kalman.h"

// ================= Réglages =================

#define ANGLE_CHUTE    40.0f   // au-delà, le robot est tombé : on coupe les moteurs
#define ANGLE_ARMEMENT 6.0f    // fenêtre autour de la consigne pour l'armement automatique

// PID d'angle (kp, ki, kd), trouvé avec tools/autotune.py
PID pid(24.0f, 2.0f, 0.5f, -255.0f, 255.0f);
uint8_t dzG = DEADBAND, dzD = DEADBAND;   // zone morte du moteur gauche et du moteur droit
float gainDroite = 1.0f;                  // gain du moteur droit, plus lent que le gauche

// Consigne d'angle : l'angle d'équilibre mesuré vaut 3,3 deg, 3,8 tient mieux aux essais
float consigneRef = 3.8f;
float consigne = 3.8f;     // consigne appliquée = consigneRef + correction

// Autocorrection lente de la consigne, inactive quand la cascade tourne
float Ka = 0.01f;
float uMoy = 0.0f;         // moyenne de la commande sur environ 1 s

// Kalman : Q_angle et R viennent des mesures de bruit de la partie 4.1
#define KF_Q_ANGLE   0.000127f   // Ts x sigma_gyro^2, avec sigma_gyro = 0,112 deg/s
#define KF_Q_BIAS    0.003f      // réglé à la main
#define KF_R_MEASURE 0.0874f     // sigma_acc^2, avec sigma_acc = 0,296 deg
Kalman kf(KF_Q_ANGLE, KF_Q_BIAS, KF_R_MEASURE);
bool useKalman = true;     // true : Kalman, false : complémentaire

// Cascade : la position et la vitesse de la roue décalent la consigne d'angle
#define DT_EXT    0.05f    // la boucle externe tourne toutes les 50 ms (5 x Ts)
#define DECAL_MAX 3.0f     // décalage max de la consigne [deg]
float Kx = 0.0f;           // gain position [deg/tour]
float Kv = 1.0f;           // gain vitesse [deg/(tour/s)], trouvé avec tools/test_w.py
uint8_t cptExt = 0;

// ================= État =================

volatile bool isrSampleTime_imu = false;
volatile bool isrSampleTime_mot = false;
bool imuOk = false;
bool moteursOn = false;
bool autoArm = true;
uint8_t cptArmement = 0;

uint8_t nbAff = 0;
uint8_t periodeAff = 50;   // une ligne toutes les 50 x 10 ms, 'l' passe à 5 x 10 ms
bool modeBrut = false;
bool modeFiltres = false;

// ================= Fonctions =================

// Affiche la liste des commandes série.
void aide() {
    Serial.println(F("Commandes : g = marche/arret moteurs | p15 = kp | d0.5 = kd | i1 = ki"));
    Serial.println(F("            c2 = consigne (deg) | a0.98 = alpha_cf | r1.1 = gain moteur droit | x34 / y34 = zone morte gauche / droite | m0.01 = autocorrection consigne (m0 = off) | v = axes bruts | l = affichage lent/rapide | ? = etat"));
    Serial.println(F("Cascade   : w1 = Kv (deg par tour/s) | z0.5 = Kx (deg par tour) | w0 puis z0 = boucle externe coupee (si ca diverge plus vite, inverser le signe)"));
    Serial.println(F("Kalman    : k = filtre complementaire/Kalman | q0.001 = Q_angle | b0.003 = Q_bias | n0.03 = R_measure | f = affichage comparaison filtres"));
}

// Affiche tous les réglages en cours.
void etat() {
    Serial.print(F("kp=")); Serial.print(pid.getKp());
    Serial.print(F(" ki=")); Serial.print(pid.getKi());
    Serial.print(F(" kd=")); Serial.print(pid.getKd());
    Serial.print(F(" consigne=")); Serial.print(consigne);
    Serial.print(F(" Ka=")); Serial.print(Ka, 3);
    Serial.print(F(" Kv=")); Serial.print(Kv, 2); Serial.print(F(" Kx=")); Serial.print(Kx, 2);
    Serial.print(F(" alpha_cf=")); Serial.print(alphaCF, 3);
    Serial.print(F(" gainDroite=")); Serial.print(gainDroite, 2);
    Serial.print(F(" dzG=")); Serial.print(dzG); Serial.print(F(" dzD=")); Serial.print(dzD);
    Serial.println(moteursOn ? F(" | MOTEURS ON") : F(" | moteurs off"));
    Serial.print(useKalman ? F("Filtre = KALMAN") : F("Filtre = complementaire"));
    Serial.print(F(" Q_angle=")); Serial.print(kf.getQangle(), 6);
    Serial.print(F(" Q_bias="));  Serial.print(kf.getQbias(), 6);
    Serial.print(F(" R=")); Serial.print(kf.getRmeasure(), 6);
    Serial.print(F(" K0=")); Serial.print(kf.getK0(), 4);
    Serial.print(F(" (1-alpha_cf=")); Serial.print(1.0f - alphaCF, 4);
    Serial.print(F(") K1=")); Serial.print(kf.getK1(), 4);
    Serial.print(F(" biais_kf=")); Serial.print(kf.getBias(), 3); Serial.println(F(" deg/s"));
}

// Remet la cascade à zéro : la position actuelle de la roue devient l'origine.
// Appelée à l'armement, à la chute et quand on change Kx ou Kv.
void resetBoucleExterne() {
    wheelLeftReset();
    cptExt = 4;            // la consigne sera recalculée dès le pas suivant
    if (Kx != 0.0f || Kv != 0.0f) consigne = consigneRef;
}

// Lit une commande sur le moniteur série et applique le réglage :
//   g         marche / arrêt des moteurs (coupe aussi l'armement automatique)
//   k         bascule entre le complémentaire et Kalman
//   p, i, d   gains du PID              c        consigne d'angle [deg]
//   a         alpha du complémentaire   r        gain du moteur droit
//   x, y      zone morte gauche, droite m        autocorrection de la consigne
//   w, z      gains Kv et Kx de la cascade
//   q, b, n   Q_angle, Q_bias et R_measure du Kalman
//   f, v, l   affichage des filtres, des axes bruts, lent / rapide
//   ?         affiche l'état
// La valeur s'écrit collée à la lettre, par exemple p24 ou n0.08.
void lireCommande() {
    if (!Serial.available()) return;
    char c = Serial.read();

    if (c == 'g') {
        if (!imuOk) Serial.println(F("IMU absente : moteurs bloques"));
        else { moteursOn = !moteursOn; autoArm = moteursOn; pid.reset(); }
    }
    else if (c == 'p' || c == 'i' || c == 'd' || c == 'c' || c == 'a' || c == 'r' || c == 'x' || c == 'y'
             || c == 'm' || c == 'q' || c == 'b' || c == 'n' || c == 'w' || c == 'z') {
        String txt = Serial.readStringUntil('\n'); txt.trim();
        if (txt.length() == 0) { Serial.println(F("Valeur manquante (ex : d0.5)")); etat(); return; }
        float v = txt.toFloat();

        // Réglages du Kalman : seul le filtre change, donc pas de reset du PID
        if (c == 'q' || c == 'b' || c == 'n') {
            v = max(v, 1e-7f);           // une covariance doit rester positive
            if (c == 'q')      kf.setQangle(v);
            else if (c == 'b') kf.setQbias(v);
            else               kf.setRmeasure(v);
            etat();
            return;
        }

        if (c == 'p')      pid.setGains(v, pid.getKi(), pid.getKd());
        else if (c == 'i') pid.setGains(pid.getKp(), v, pid.getKd());
        else if (c == 'd') pid.setGains(pid.getKp(), pid.getKi(), v);
        else if (c == 'c') { consigne = v; consigneRef = v; }
        else if (c == 'm') Ka = constrain(v, -0.2f, 0.2f);
        else if (c == 'r') gainDroite = constrain(v, 0.5f, 2.0f);
        else if (c == 'x') dzG = constrain(v, 0, 80);
        else if (c == 'y') dzD = constrain(v, 0, 80);
        else if (c == 'w') { Kv = constrain(v, -20.0f, 20.0f); resetBoucleExterne(); }
        else if (c == 'z') { Kx = constrain(v, -20.0f, 20.0f); resetBoucleExterne(); }
        else               alphaCF = constrain(v, 0.0f, 1.0f);
        pid.reset();
    }
    else if (c == 'k') { useKalman = !useKalman; pid.reset(); }
    else if (c == 'f') modeFiltres = !modeFiltres;
    else if (c == 'v') modeBrut = !modeBrut;
    else if (c == 'l') periodeAff = (periodeAff == 50) ? 5 : 50;
    else if (c != '?') return;           // autre caractère (fin de ligne...) : ignoré
    etat();
}

// Armement automatique : si on tient le robot droit pendant 0,5 s, les moteurs démarrent.
// La LED 13 clignote pendant l'attente et reste allumée quand les moteurs tournent.
void armementAuto(float angle) {
    if (!moteursOn && autoArm) {
        if (fabs(angle - consigne) < ANGLE_ARMEMENT) {
            if (++cptArmement >= 50) { moteursOn = true; pid.reset(); cptArmement = 0; resetBoucleExterne(); }
        } else cptArmement = 0;
    }
    digitalWrite(LED_BUILTIN, moteursOn ? HIGH : ((cptArmement / 5) & 1));
}

// Calcule la commande du PID, corrige la consigne (cascade ou autocorrection) et pilote les moteurs.
// Si le robot est tombé, coupe les moteurs. Renvoie la commande u.
float equilibre(float angle, float vitesse) {
    float u = 0.0f;
    if (moteursOn && fabs(angle - consigne) < ANGLE_CHUTE) {
        u = pid.compute(consigne, angle, vitesse);
        uMoy += (SENS_MOTEUR * u - uMoy) * (Ts / 1.0f);

        if (Kx != 0.0f || Kv != 0.0f) {
            // Cascade : le robot roule vers l'avant, on décale la consigne pour le freiner
            if (cptExt == 0)
                consigne = consigneRef + constrain(Kx * wheelLeftPos + Kv * wheelLeftSpeed, -DECAL_MAX, DECAL_MAX);
        }
        else if (Ka != 0.0f)
            // Autocorrection : s'il roule en moyenne vers l'avant, la consigne est trop en avant
            consigne = constrain(consigne - Ka * uMoy * Ts, consigneRef - 5.0f, consigneRef + 5.0f);

        motorsCommand(u, dzG, dzD, gainDroite);
    } else {
        if (moteursOn) {
            moteursOn = false;
            resetBoucleExterne();
            Serial.println(F("Chute detectee : moteurs coupes (redresser le robot pour relancer)"));
        }
        pid.reset();
        uMoy = 0.0f;
        driveMotors(0, 0);
    }
    return u;
}

// Envoie une ligne de mesures 2 fois par seconde (20 avec 'l'), lisible dans le Serial Plotter.
// Trois formats : axes bruts ('v'), comparaison des filtres ('f'), ou suivi de l'équilibre par défaut.
void afficher(float angle_cf, float angle_kf, float angle, float u) {
    if (++nbAff < periodeAff) return;
    nbAff = 0;

    if (modeBrut) {
        Serial.print(F("ax:")); Serial.print(ax, 2); Serial.print(F(",ay:")); Serial.print(ay, 2);
        Serial.print(F(",az:")); Serial.print(az, 2); Serial.print(F(",gx:")); Serial.print(gx, 1);
        Serial.print(F(",gy:")); Serial.print(gy, 1); Serial.print(F(",gz:")); Serial.println(gz, 1);
        return;
    }
    if (modeFiltres) {
        Serial.print(F("acc:"));       Serial.print(psi_acc, 2);
        Serial.print(F(",cf:"));       Serial.print(angle_cf, 2);
        Serial.print(F(",kf:"));       Serial.print(angle_kf, 2);
        Serial.print(F(",K0x100:"));   Serial.print(100.0f * kf.getK0(), 3);
        Serial.print(F(",1-a_x100:")); Serial.print(100.0f * (1.0f - alphaCF), 3);
        Serial.print(F(",biais_kf:")); Serial.println(kf.getBias(), 3);
        return;
    }
    Serial.print(F("acc:"));   Serial.print(psi_acc, 2);
    Serial.print(F(",gyro:")); Serial.print(psi_gyro, 2);
    Serial.print(F(",psi:"));  Serial.print(angle, 2);
    Serial.print(F(",u:"));    Serial.print(u / 10.0f, 1);   // u/10 pour rester à l'échelle des angles
    Serial.print(F(",cons:")); Serial.print(consigne, 2);
    Serial.print(F(",x:"));    Serial.print(wheelLeftPos, 2);
    Serial.print(F(",v:"));    Serial.println(wheelLeftSpeed, 2);
}

// ================= Programme =================

// Démarrage : moteurs arrêtés, codeurs, IMU et biais du gyro, puis lancement de TIMER1.
// Le robot doit rester immobile environ 1 s pendant la mesure du biais.
void setup()
{
    Serial.begin(115200);
    Serial.setTimeout(50);       // une valeur se lit en 50 ms max, sans bloquer la boucle

    motorsInit();
    pinMode(LED_BUILTIN, OUTPUT);
    encoderInit();

    imuOk = initMPU6050(OFF_AX, OFF_AY, OFF_AZ, OFF_GX, OFF_GY, OFF_GZ);
    if (imuOk) {
        Serial.println(F("Ne bouge pas le robot : mesure du biais gyro..."));
        calibGyroBias(500);
        kf.setAngle(readAccAngle());   // le Kalman part de l'angle réel et non de 0
    }

    aide();
    etat();
    timer1Start();
    sei();
}

// Lit les commandes série, puis toutes les 10 ms : angle, armement, roue, PID et affichage.
// Les deux filtres tournent en permanence pour pouvoir basculer avec 'k' sans saut d'angle.
void loop()
{
    lireCommande();

    if (isrSampleTime_mot) {
        isrSampleTime_mot = false;
        if (!imuOk) return;

        float angle_cf = getAngle();
        float angle_kf = kf.update(psi_acc, psi_rate, Ts);
        float angle   = useKalman ? angle_kf : angle_cf;
        float vitesse = useKalman ? kf.getRate() : psi_rate;

        armementAuto(angle);
        if (++cptExt >= 5) { cptExt = 0; wheelLeftUpdate(DT_EXT); }   // roue lue toutes les 50 ms, même moteurs coupés
        float u = equilibre(angle, vitesse);
        afficher(angle_cf, angle_kf, angle, u);
    }
}

// TIMER1 déborde toutes les 10 ms : on recharge le compteur en premier et on lève un drapeau.
// Le calcul se fait dans loop() pour que l'interruption reste courte.
ISR(TIMER1_OVF_vect) {
    TCNT1 = TCNT1_offset;
    isrSampleTime_mot = true;
}

// TIMER5 n'est pas démarré dans ce programme.
ISR(TIMER5_OVF_vect) {
    TCNT5 = TCNT5_offset;
    isrSampleTime_imu = true;
}
