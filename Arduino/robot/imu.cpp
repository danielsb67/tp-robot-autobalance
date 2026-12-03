
#include "imu.h"
#include "timer.h"

// default I2C address is 0x68
volatile int16_t ax_raw =0, ay_raw =0, az_raw=0;
volatile int16_t gx_raw =0, gy_raw =0, gz_raw=0;
float ax, ay, az, gx, gy, gz;   // scales values after reading
volatile float prev_psi = 0, psi = 0;

MPU6050 imu;

void initMPU6050(int XAccelOffset, int YAccelOffset, int ZAccelOffset, int XGyroOffset, int YGyroOffset, int ZGyroOffset){
  Wire.begin();
  Wire.setClock(400000);
  Serial.println("Initialisation du MPU6050...");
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
  Serial.println("MPU6050 initialisé avec succès !");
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
  float ax_lpf, ay_lpf, az_lpf;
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
