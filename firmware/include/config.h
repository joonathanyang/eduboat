#ifndef CONFIG_H
#define CONFIG_H

#include <ArduinoEigenDense.h>

//use namespace to avoid conflics
namespace attitude
{
  struct Config
  {
    // ------------ GYRO ------------
    
    //constant bias offset updated by sys
    Eigen::Vector3d bg0 = Eigen::Vector3d(0, 0, 0);

    //angle randowm walk (white noise). scalar tweak in real system
    const Eigen::Matrix3d Q_gyro_d = 
    Eigen::Vector3d(6.55e-7, 7.23e-7, 2.47e-6).asDiagonal();

    //rate random walk, conti allen-varins from datasheet
    const Eigen::Matrix3d Q_bias_d = 
    Eigen::Vector3d(1e-9, 1e-9, 1e-9).asDiagonal();    

    // ------------ ACCELEROMETER ------------
    
    //acc bias har random walk, scale it if needed
    const Eigen::Matrix3d Ra_d = 1 * 
    Eigen::Vector3d(0.00001642, 0.00000878, 0.00000472).asDiagonal();
 
    //cross-corr and scalefaktor 
    const Eigen::Matrix3d T {{0.998836, -0.001087, 0.030525}, 
                             {0.000759,  0.997029, 0.003696},
                             {-0.027469, 0.013294, 0.985879}};

    //konstant bias, initereras med kalibrering
    const Eigen::Vector3d ba0 {0.019775, -0.000193, 0.277388};
    const Eigen::Vector3d g0 = Eigen::Vector3d(0, 0, 1);
    
    // ------------ MAGNEOTOMETER ------------
    
    const Eigen::Matrix3d Rm_d = 10000 *
    Eigen::Vector3d(1.6e-6, 1.1e-6, 2.4e-6).asDiagonal();
   
    const Eigen::Matrix3d A_inv
    {{ 0.0193446851, -0.0000635367, -0.0001303189},
     {-0.0000635367,  0.0197935074, -0.0008194321},
     {-0.0001303189, -0.0008194321,  0.0225671360}};
 
     const Eigen::Vector3d b_soft
     {-38.1131268, 2.7819039, 12.3036798}; 

    //uncertainty in initation
    const double quant_error_var = 0.1;
    const double b0_error_var = 1e-3;
  };
}
#endif
