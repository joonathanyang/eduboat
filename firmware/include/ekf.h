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
  
  Eigentype::Vector7d state;
  Eigentypes::Matrix7d P;  
  Eigen::Matrix3d A_inv;
  Eigen::Vector3d b;

public:

  Ekf(const attitude::Config&);
  
  void timeUpdate(const Eigen::Vector3d& omega, 
                  const attitude::Config&);

  //compare with simplifed time update
  void timeUpdate2(const Eigen::Vector3d& omega, 
                  const attitude::Config&);
  
  void measurmentUpdateAcc(const Eigen::Vector3d&,
                           const attitude::Config&,
                           const Eigen::Vector4d&);  
  
  void measurmentUpdateMag(const Eigen::Vector3d&,
                           const attitude::Config&,
                           const Eigen::Vector4d&);  

  
};

#endif
