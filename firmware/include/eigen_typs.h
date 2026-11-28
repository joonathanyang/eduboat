#ifndef EIGENTYPS_H
#define EIGENTYPS_H

#include <ArduinoEigenDense.h>

namespace Eigentype
{
  using Matrix7d = Eigen::Matrix<double,7,7>;
  using Vector7d = Eigen::Matrix<double,7,1>;
  using Matrix7x3 = Eigen::Matrix<double,7,3>;
  using Matrix3x4 = Eigen::Matrix<double,3,4>;
  using Matrix3x12 = Eigen::Matrix<double,3,12>;
  using Matrix3x7 = Eigen::Matrix<double,3,7>;
  using Matrix7d = Eigen::Matrix<double,7,7>;
  using Matrix3x11 = Eigen::Matrix<double,3,11>;
}

#endif
