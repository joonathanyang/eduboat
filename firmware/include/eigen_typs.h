#ifndef EIGENTYPS_H
#define EIGENTYPS_H

#include <ArduinoEigenDense.h>

namespace Eigentype
{
  using Matrix7d = Eigen::Matrix<double,7,7>;
  using Vector7d = Eigen::Matrix<double,7,1>;
  using Vector7x3 = Eigen::Matrix<double,7,3>;
}


#endif
