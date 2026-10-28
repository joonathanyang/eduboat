#ifndef EKF_H
#define EKF_H

#include <ArduinoEigenDense.h>
#include "eigen_typs.h" 
#include "config.h"

//forward declaration
namespace attitude 
{
  class Config; 
}

class Ekf
{
private:
  
  Eigen::Vector3d state;
  Eigentypes::Matrix7d P;  

public:

  Ekf();
  void timeUpdate(const Eigen::Vector3d& omega, 
                  const Eigen::Vector3d& q,
                  const attitude::Config&);

  void measurmentUpdateAcc();  
  
  void measurmentUpdateMag();  

  
};

#endif
