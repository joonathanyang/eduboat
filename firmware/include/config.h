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
   
    //angle randowm walk (white noise). Take varinace of b0
    const Eigen::Vector3d Q_til = Eigen::Vector3d(0, 0, 0).asDiagonal();

    //rate random walk (bias noise), get from allan-varians or data sheet. Drifts very slowly
    //b = b + v, där v är biasbrus inte gyro brus
    Eigen::Vector3d Q_bias = Eigen::Vector3d(0, 0, 0);    

    const Eigen::Vector3d Ra = Eigen::Vector3d(0, 0, 0).asDiagonal();
    const Eigen::Vector3d Ra_bias = Eigen::Vector3d(0, 0, 0);

    const Eigen::Vector3d Rm = Eigen::Vector3d(0, 0, 0).asDiagonal();
    const Eigen::Vector3d g = Eigen::Vector3d(0, 0, 9.81);
    const Eigen::Vector3d m0 = Eigen::Vector3d(0, 0, 0);

    //uncertainty in P initation
    const double quant_error_var = 0.1;
    const double b0_error_var = 1e-3;
  };
}

#endif
