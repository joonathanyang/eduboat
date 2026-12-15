//main loop, do the asynconic update here
#include "../include/gyro.h"
#include "../include/accelerometer.h"
#include "../include/magnetometer.h"
#include "../include/ekf.h"
#include "../include/calibrationAcc.h"
#include "../include/config.h"

attitude::Config cfg;

Magnetometer magOBJ;
Accelerometer accOBJ;
Gyro gyroOBJ;

//allows us to initilize bg0 with correkt values
Ekf* ekfOBJ = nullptr;

Sensors* sensors[] = {&gyroOBJ, &accOBJ, &magOBJ};

unsigned long loop_timer;        
void setup()
{
    Serial.begin(115200);
    Wire.begin();

    for (Sensors* sensor: sensors)
    {
        sensor->initSensor();
    }
    delay(500);

    sensors[0]->initGyroCal(cfg);
    ekfOBJ = new Ekf(cfg);
    loop_timer = micros();
}

void loop()
{
    const Eigen::Vector3d gyro_meas = sensors[0]->readSensor();
    const Eigen::Vector3d acc_meas = sensors[1]->readSensor();

    //50hz update for mag
    static uint8_t mag_count = 0;
    static Eigen::Vector3d mag_meas = Eigen::Vector3d::Zero();
    bool new_mag = false;
    if (++mag_count >= 5) {
        mag_count = 0;
        mag_meas = sensors[2]->readSensor();
        new_mag = true;
    }

    ekfOBJ->fusion(gyro_meas, acc_meas, mag_meas, new_mag);
    Eigen::Vector3d euler_angles = ekfOBJ->calculateOrientation();

    if (new_mag) {
        Serial.printf("roll %.2f pitch %.2f yaw %.2f dip %.2f ref %.2f gated %d\n",
        euler_angles.x(), euler_angles.y(), euler_angles.z(),
        ekfOBJ->dbg_dip, ekfOBJ->dip_ref, (int)ekfOBJ->dbg_gated);
    }
        
    // if (new_mag) {
    //     Serial.printf("%.5f %.5f %.5f %.5f %.5f %.5f %.3f\n",
    //     ekfOBJ->dbg_acc.x(), ekfOBJ->dbg_acc.y(), ekfOBJ->dbg_acc.z(),
    //     ekfOBJ->dbg_cm.x(),  ekfOBJ->dbg_cm.y(),  ekfOBJ->dbg_cm.z(),
    //     ekfOBJ->dbg_cm_norm);
    //     }

    // Serial.printf("|cm| %.3f\n", ekfOBJ->dbg_cm_norm);

    // Serial.print("roll, ppitch, yaw: ");
    // Serial.print(euler_angles.x(), 4); Serial.print(", ");
    // Serial.print(euler_angles.y(), 4); Serial.print(", ");
    // Serial.println(euler_angles.z(), 4);
    
    while(micros() - loop_timer < 4000);
    loop_timer = micros();
}

//ta bort R_mag2imu för riktiga sysm som är rätt monterat
// fixa en wrap till yaw så att den kan vara global vinkel
//vad extrem försiktig med gating
//var konsekvent med axklarna samma gäller för cers cal

//cross-scale factor för acc done
//corss-scale for mag done (iron calibration)

//att göra:
//separeta accelerometer bias
//corss-scale för gyro
//borde studera innovationen se att den är gaussian
//gyro borde scalfactor och corss coup fixas se woodman

//ta reda på porjketionen i acc
