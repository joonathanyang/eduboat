#ifndef CONFIG_H
#define CONFIG_H

#include <ArduinoEigenDense.h>

//use namespace to avoid conflics
namespace attitude
{
  //sensors configuration are tunable
  struct Config
  {
    Eigen::Matrix3d Q_til = Eigen::Vector3d(0, 0, 0).asDiagonal();
    Eigen::Matrix3d Ra = Eigen::Vector3d(0, 0, 0).asDiagonal();
    Eigen::Matrix3d Rm = Eigen::Vector3d(0, 0, 0).asDiagonal();
    Eigen::Vector3d g = Eigen::Vector3d(0,0,9.81);
    Eigen::Vector3d m0 = Eigen::Vector3d(0,0,0);
  };
}

#endif
