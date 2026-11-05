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
    //constant bias offset
    const Eigen::Matrix3d b0 = Eigen::Vector3d(0, 0, 0);

    //angle randowm walk (white noise). Take varinace of b0
    const Eigen::Matrix3d Q_gyro_d = Eigen::Vector3d(0, 0, 0).asDiagonal();

    //rate random walk, conti allen-varins 
    const Eigen::Matrix3d Q_bias_d = Eigen::Vector3d(0, 0, 0).asDiagonal();    

    const Eigen::Vector3d Ra = Eigen::Vector3d(0, 0, 0).asDiagonal();
    const Eigen::Vector3d Ra_bias = Eigen::Vector3d(0, 0, 0);

    const Eigen::Vector3d Rm = Eigen::Vector3d(0, 0, 0).asDiagonal();
    const Eigen::Vector3d g0 = Eigen::Vector3d(0, 0, -9.81);
    const Eigen::Vector3d m0 = Eigen::Vector3d(0, 0, 0);

    //uncertainty in initation
    const double quant_error_var = 0.1;
    const double b0_error_var = 1e-3;
  };
}

#endif
