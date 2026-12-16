#include "timer.h"
#include "driveMotors.h"
#include "encoder.h"
#include "imu.h"
#include "pid.h"
#include "kalman.h"

// ---------------- Parametres ----------------
// 3.2.1 : offsets donnes par calibration.ino (ordre : ax ay az gx gy gz) (module joy-it, calibration du 15/12, lectures : -1 4 16392 1 0 0)
#define OFF_AX 2100   // 373 + ~1 g : calibration faite module debout (X vertical) ; 2421 donnait ax = 1,17 g -> ajuste a 2100
#define OFF_AY -1668
#define OFF_AZ 1693   // 3741 - 2048 : retrait du +1 g force par calibration.ino (1 g = 2048 unites d offset)
#define OFF_GX 38
#define OFF_GY -68
#define OFF_GZ 58

#define DEADBAND     34      // zone morte mesuree en 3.1.5 (PWM min de demarrage)
#define ANGLE_CHUTE  40.0f   // au-dela : robot tombe -> moteurs coupes
#define SENS_MOTEUR  (-1)    // inverser (1 / -1) si les roues accelerent la chute au lieu de la rattraper

// 3.3 : gains de depart (kp seul, puis kd, puis ki)
PID pid(15.0f, 0.0f, 0.0f, -255.0f, 255.0f);
uint8_t dzG = DEADBAND, dzD = DEADBAND;  // zone morte par moteur (x = gauche EN1, y = droit EN2)
float gainDroite = 1.0f;     // compensation : moteur droit plus lent que le gauche (mesure 3.1)
float Ka = 0.0f;             // 'm' : vitesse d autocorrection de la consigne (0 = coupee)
float uMoy = 0.0f;           // moyenne lente de la commande (tau = 1 s)
float consigneRef = 3.3f;    // consigne tapee avec 'c' : l autocorrection reste a +-5 deg autour
float consigne = 3.3f;       // angle d equilibre mesure robot tenu en equilibre (psi = +3,26 deg en moyenne sur 24 mesures le 16/12, apres desserrage des vis ; +0,3 le 15/12)

// 4.2 : filtre de Kalman (tourne en parallele du complementaire, 'k' choisit celui qui pilote le PID)
// Valeurs de depart a remplacer par celles de 4.1 : R = var(psi_acc), Q_angle = var(gyro)*Ts (voir kalman_analyse.m)
#define KF_Q_ANGLE   0.001f  // [deg^2/s]
#define KF_Q_BIAS    0.003f  // [(deg/s)^2/s]
#define KF_R_MEASURE 0.03f   // [deg^2]
Kalman kf(KF_Q_ANGLE, KF_Q_BIAS, KF_R_MEASURE);
bool useKalman = false;      // false = complementaire (parties 2-3), true = Kalman

// ---------------- Etat ----------------
volatile bool isrSampleTime_imu = false;
volatile bool isrSampleTime_mot = false;
bool imuOk = false;
bool moteursOn = false;      // demarrage moteurs coupes (securite)
uint8_t nbAff = 0;
uint8_t periodeAff = 50;     // affichage toutes les 50 x 10 ms = 2 lignes/s ('l' : 5 x 10 ms = 20 lignes/s)
bool modeBrut = false;       // 'v' : affiche les 6 axes (choix des axes selon le montage de l'IMU)
bool modeFiltres = false;    // 'f' : affiche acc / complementaire / Kalman / K0 / 1-alpha (partie 4)

void aide() {
    Serial.println(F("Commandes : g = marche/arret moteurs | p15 = kp | d0.5 = kd | i1 = ki"));
    Serial.println(F("            c2 = consigne (deg) | a0.98 = alpha_cf | r1.1 = gain moteur droit | x34 / y34 = zone morte gauche / droite | m0.01 = autocorrection consigne (m0 = off) | v = axes bruts | l = affichage lent/rapide | ? = etat"));
    Serial.println(F("Kalman    : k = filtre complementaire/Kalman | q0.001 = Q_angle | b0.003 = Q_bias | n0.03 = R_measure | f = affichage comparaison filtres"));
}

void etat() {
    Serial.print(F("kp=")); Serial.print(pid.getKp());
    Serial.print(F(" ki=")); Serial.print(pid.getKi());
    Serial.print(F(" kd=")); Serial.print(pid.getKd());
    Serial.print(F(" consigne=")); Serial.print(consigne);
    Serial.print(F(" Ka=")); Serial.print(Ka, 3);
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

void setup()
{
    Serial.begin(115200);
    Serial.setTimeout(50);  // lecture d une valeur : 50 ms max (au lieu de 1 s qui bloquait la boucle)

    pinMode(EN1, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
    pinMode(EN2, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
    driveMotors(0, 0);
    encoderInit();

    // 3.2 : IMU + biais gyro (robot immobile pendant ~1 s)
    imuOk = initMPU6050(OFF_AX, OFF_AY, OFF_AZ, OFF_GX, OFF_GY, OFF_GZ);
    if (imuOk) {
        Serial.println(F("Ne bouge pas le robot : mesure du biais gyro..."));
        calibGyroBias(500);
        // 4.2 : Kalman initialise sur l'angle accelero (sinon transitoire depuis 0 avec P = 0)
        readMPU6050();
        scaleMPU6050();
        kf.setAngle(atan2(ACC_AXE, ACC_VERT) * rad_to_deg);
    }

    aide();
    etat();
    timer1Start();          // Ts = 10 ms : lecture IMU + PID + moteurs
    sei();
}

void loop()
{
    // --- Reglage en direct depuis le moniteur serie ---
    if (Serial.available()) {
        char c = Serial.read();
        if (c == 'g') {
            if (!imuOk) Serial.println(F("IMU absente : moteurs bloques"));
            else { moteursOn = !moteursOn; pid.reset(); }
        }
        else if (c == 'p' || c == 'i' || c == 'd' || c == 'c' || c == 'a' || c == 'r' || c == 'x' || c == 'y'
                 || c == 'm' || c == 'q' || c == 'b' || c == 'n') {
            String txt = Serial.readStringUntil('\n'); txt.trim();
            if (txt.length() == 0) { Serial.println(F("Valeur manquante (ex : d0.5)")); etat(); return; }
            float v = txt.toFloat();
            if (c == 'q' || c == 'b' || c == 'n') {          // 4.2 : reglage Q / R en direct (n = bruit de mesure R)
                v = max(v, 1e-7f);                           // covariance strictement positive
                if (c == 'q')      kf.setQangle(v);
                else if (c == 'b') kf.setQbias(v);
                else               kf.setRmeasure(v);
                etat();
                return;                                      // pas de reset du PID : le filtre seul change
            }
            if (c == 'p')      pid.setGains(v, pid.getKi(), pid.getKd());
            else if (c == 'i') pid.setGains(pid.getKp(), v, pid.getKd());
            else if (c == 'd') pid.setGains(pid.getKp(), pid.getKi(), v);
            else if (c == 'c') { consigne = v; consigneRef = v; }
            else if (c == 'm') Ka = constrain(v, -0.2f, 0.2f);  // negatif = sens inverse si la consigne diverge
            else if (c == 'r') gainDroite = constrain(v, 0.5f, 2.0f);
            else if (c == 'x') dzG = constrain(v, 0, 80);
            else if (c == 'y') dzD = constrain(v, 0, 80);
            else               alphaCF = constrain(v, 0.0f, 1.0f);
            pid.reset();
        }
        else if (c == 'k') { useKalman = !useKalman; pid.reset(); }   // 4.2 : choix du filtre
        else if (c == 'f') modeFiltres = !modeFiltres;
        else if (c == 'v') modeBrut = !modeBrut;
        else if (c == 'l') periodeAff = (periodeAff == 50) ? 5 : 50;
        else if (c != '?') return;
        etat();
    }

    if (isrSampleTime_mot == true) {
        isrSampleTime_mot = false;
        if (!imuOk) return;

        // 3.2 : angle par filtre complementaire (met aussi a jour psi_acc et psi_rate)
        float angle_cf = getAngle();
        // 4.2 : Kalman calcule a chaque pas (meme si non utilise) -> bascule 'k' sans saut
        float angle_kf = kf.update(psi_acc, psi_rate, Ts);
        float angle = useKalman ? angle_kf : angle_cf;
        float vitesse = useKalman ? kf.getRate() : psi_rate;   // Kalman : vitesse corrigee du biais estime

        // 3.3 : PID appele avant la commande des moteurs
        float u = 0.0f;
        if (moteursOn && fabs(angle - consigne) < ANGLE_CHUTE) {
            u = pid.compute(consigne, angle, vitesse);    // action D = vitesse gyro (ou Kalman)
            // Autocorrection de la consigne (boucle externe lente) :
            // si le robot roule en moyenne vers l avant (SENS_MOTEUR*u > 0), la consigne est trop
            // en avant du vrai point d equilibre (batterie deplacee...) -> on la recule, et inversement.
            uMoy += (SENS_MOTEUR * u - uMoy) * (Ts / 1.0f);
            if (Ka != 0.0f)
                consigne = constrain(consigne - Ka * uMoy * Ts, consigneRef - 5.0f, consigneRef + 5.0f);
            int16_t cmdG = (int16_t)(SENS_MOTEUR * deadZone(u, dzG, 1.0f));
            int16_t cmdD = (int16_t)(SENS_MOTEUR * deadZone(u, dzD, 1.0f) * gainDroite);
            driveMotors(cmdG, cmdD);
        } else {
            if (moteursOn) { moteursOn = false; Serial.println(F("Chute detectee : moteurs coupes (g pour relancer)")); }
            pid.reset();
            uMoy = 0.0f;
            driveMotors(0, 0);
        }

        // Affichage 2 Hz (lecture) ou 20 Hz (Serial Plotter) : acc / gyro seul / filtre / commande
        if (++nbAff >= periodeAff) {
            nbAff = 0;
            if (modeBrut) {
                Serial.print(F("ax:")); Serial.print(ax, 2); Serial.print(F(",ay:")); Serial.print(ay, 2);
                Serial.print(F(",az:")); Serial.print(az, 2); Serial.print(F(",gx:")); Serial.print(gx, 1);
                Serial.print(F(",gy:")); Serial.print(gy, 1); Serial.print(F(",gz:")); Serial.println(gz, 1);
                return;
            }
            if (modeFiltres) {      // 4.2 : comparaison complementaire / Kalman (Serial Plotter : 'l' pour 20 Hz)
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
            Serial.print(F(",u:"));    Serial.println(u / 10.0f, 1);   // u/10 pour l'echelle
        }
    }
}

ISR(TIMER1_OVF_vect) {
    TCNT1 = TCNT1_offset;       // rechargement en premier
    isrSampleTime_mot = true;   // TIMER1 : IMU + PID + moteurs a Ts = 10 ms
}

ISR(TIMER5_OVF_vect) {
    TCNT5 = TCNT5_offset;
    isrSampleTime_imu = true;   // non utilise (TIMER5 arrete)
}
