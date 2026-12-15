
#include "imu.h"
#include "timer.h"

// default I2C address is 0x68
volatile int16_t ax_raw =0, ay_raw =0, az_raw=0;
volatile int16_t gx_raw =0, gy_raw =0, gz_raw=0;
float ax, ay, az, gx, gy, gz;   // scales values after reading
volatile float prev_psi = 0, psi = 0;
float psi_acc = 0, psi_gyro = 0;
float psi_rate = 0;
float alphaCF = alpha_cf;
static float gyroBias = 0;          // biais du gyro sur l'axe de tangage [deg/s]
static bool psiInit = false;        // 1er appel : psi initialise sur l'accelero

MPU6050 imu;

bool initMPU6050(int XAccelOffset, int YAccelOffset, int ZAccelOffset, int XGyroOffset, int YGyroOffset, int ZGyroOffset){
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);  // evite de bloquer le programme si le bus I2C est coince
  Serial.println("Initialisation du MPU6050...");
  Wire.beginTransmission(0x68);     // le capteur repond-il a son adresse ?
  if (Wire.endTransmission() != 0) {
    Serial.println("ERREUR : aucun capteur a l'adresse 0x68");
    return false;
  }
  // Initialize device with : 
  // -> Full scale range of the accelerometer according to = +/- 2.0g / 16384.0
  // -> Full scale range of the gyrometer according to = +/- 250 °/sec / 16384.0
  imu.initialize();
  imu.setXAccelOffset(XAccelOffset);
  imu.setYAccelOffset(YAccelOffset);
  imu.setZAccelOffset(ZAccelOffset);
  imu.setXGyroOffset(XGyroOffset);
  imu.setYGyroOffset(YGyroOffset);
  imu.setZGyroOffset(ZGyroOffset);
  Serial.print("MPU initialise, WHO_AM_I = 0x");
  Serial.println(imu.getDeviceID() << 1, HEX);   // 0x68 = MPU6050, 0x70 = MPU6500, 0x71 = MPU9250
  return true;
}

void readMPU6050(){
  int16_t ax_tmp, ay_tmp, az_tmp, gx_tmp, gy_tmp, gz_tmp;
  imu.getMotion6(&ax_tmp, &ay_tmp, &az_tmp,&gx_tmp, &gy_tmp, &gz_tmp);
  ax_raw = ax_tmp;
  ay_raw = ay_tmp;
  az_raw = az_tmp;
  gx_raw = gx_tmp;
  gy_raw = gy_tmp;
  gz_raw = gz_tmp;
}

void scaleMPU6050()
{
  ax=(float)((float)ax_raw)/16384;
  ay=(float)((float)ay_raw)/16384;
  az=(float)((float)az_raw)/16384;
  gx=(float)((float)gx_raw)/131;
  gy=(float)((float)gy_raw)/131;
  gz=(float)((float)gz_raw)/131;
}  

void lpf(float* ax_addr, float* ay_addr, float* az_addr){
  // static : la valeur filtree doit etre memorisee d'un appel a l'autre
  static float ax_lpf = 0.0f, ay_lpf = 0.0f, az_lpf = 1.0f;
  ax_lpf=(1-alpha_lpf)*(*ax_addr) + (alpha_lpf*(ax_lpf));
  ay_lpf=(1-alpha_lpf)*(*ay_addr) + (alpha_lpf*(ay_lpf));
  az_lpf=(1-alpha_lpf)*(*az_addr) + (alpha_lpf*(az_lpf));
  (*ax_addr)=ax_lpf;
  (*ay_addr)=ay_lpf;
  (*az_addr)=az_lpf;
}

void hpf(float* gx, float* gy)
{
  static float gx_hpf = 0.0f, gy_hpf = 0.0f, gx_prev = 0.0f, gy_prev = 0.0f;
  gx_hpf = (1-alpha_hpf)*gx_hpf + (1-alpha_hpf)*((*gx) - gx_prev);
  gy_hpf = (1-alpha_hpf)*gy_hpf + (1-alpha_hpf)*((*gy) - gy_prev);
  gx_prev = *gx;
  gy_prev = *gy;
  (*gx)=gx_hpf;
  (*gy)=gy_hpf;
}

void calibGyroBias(uint16_t n)
{
  float somme = 0;
  for (uint16_t k = 0; k < n; k++) {
    readMPU6050();
    scaleMPU6050();
    somme += GYRO_SIGNE * GYRO_AXE;
    delay(2);
  }
  gyroBias = somme / n;
  Serial.print("Biais gyro = "); Serial.print(gyroBias, 3); Serial.println(" deg/s");
}

// Filtre complementaire : psi = alphaCF*(psi + w*Ts) + (1 - alphaCF)*psi_acc
// - le gyro (integre) est fiable a court terme mais derive (biais)
// - l'accelero est juste en moyenne mais bruite (vibrations, acceleration du robot)
float getAngle()
{
  readMPU6050();
  scaleMPU6050();
  float w = GYRO_SIGNE * GYRO_AXE - gyroBias;           // vitesse de tangage [deg/s]
  psi_rate = w;
  psi_acc = atan2(ACC_AXE, ACC_VERT) * rad_to_deg;            // angle par la gravite [deg]
  if (!psiInit) { psi = psi_acc; psi_gyro = psi_acc; psiInit = true; }
  psi_gyro += w * Ts;                                   // gyro seul (pour comparaison)
  prev_psi = psi;
  psi = alphaCF * (psi + w * Ts) + (1.0f - alphaCF) * psi_acc;
  return psi;
}
