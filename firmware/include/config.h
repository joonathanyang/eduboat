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
    
    Eigen::Vector3d Q_til = Eigen::Vector3d(0, 0, 0).asDiagonal();
    Eigen::Vector3d gyro_bias = Eigen::Vector3d(0, 0, 0);

    Eigen::Vector3d Ra = Eigen::Vector3d(0, 0, 0).asDiagonal();
    Eigen::Vector3d acc_bias = Eigen::Vector3d(0, 0, 0);

    Eigen::Vector3d Rm = Eigen::Vector3d(0, 0, 0).asDiagonal();
    Eigen::Vector3d g = Eigen::Vector3d(0, 0, 9.81);
    Eigen::Vector3d m0 = Eigen::Vector3d(0, 0, 0);
  };
}

#endif
