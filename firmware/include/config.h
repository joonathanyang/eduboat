#ifndef CONFIG_H
#define CONFIG_H

#include <ArduinoEigenDense.h>

//use namespace to avoid conflics
namespace attitude
{
  //sensors configuration are tunable
  //make sure to initialize gyro bias and acc bias correct
  struct Config
  {
    //constant bias offset updated by sys
    Eigen::Vector3d bg0 = Eigen::Vector3d(0, 0, 0);

    //angle randowm walk (white noise). scalar tweak in real system
    const Eigen::Matrix3d Q_gyro_d = 
    Eigen::Vector3d(0.00215139, 0.00237424, 0.00810711).asDiagonal();

    //rate random walk, conti allen-varins from datasheet
    const Eigen::Matrix3d Q_bias_d = 
    Eigen::Vector3d(1e-9, 1e-9, 1e-9).asDiagonal();    

    //acc bias har random walk, scala för vibrationer
    const Eigen::Matrix3d Ra_d = 
    Eigen::Vector3d(0.00001642, 0.00000878, 0.00000472).asDiagonal();
 
    //cross-corr and scalefaktor 
    const Eigen::Matrix3d T {{0.998836, -0.001087, 0.030525}, 
                             {0.000759,  0.997029, 0.003696},
                             {-0.027469, 0.013294, 0.985879}};

    //konstant bias, initereras med kalibrering
    const Eigen::Vector3d ba0 {0.019775, -0.000193, 0.277388};

    const Eigen::Matrix3d Rm_d = Eigen::Vector3d(0, 0, 0).asDiagonal();
    
    const Eigen::Vector3d g0 = Eigen::Vector3d(0, 0, -1);

    //uncertainty in initation
    const double quant_error_var = 0.1;
    const double b0_error_var = 1e-3;
  };
}
#endif
