
bool isrSampleTime_imu = false;
bool isrSampleTime_mot = false;

void setup()
{
}

void loop()
{
    if (isrSampleTime_imu==true){
    }

    if (isrSampleTime_mot==true){
    }
}

ISR(TIMER1_OVF_vect){
    isrSampleTime_imu = true;
}

ISR(TIMER5_OVF_vect){
    isrSampleTime_mot = true;
}
