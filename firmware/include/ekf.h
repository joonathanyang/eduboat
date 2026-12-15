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
  void timeUpdate(const Eigen::Vector3d& omega);
  void measurmentUpdateAcc(const Eigen::Vector3d&);  
  void measurmentUpdateMag(const Eigen::Vector3d&);  

  Eigentype::Vector7d state;
  Eigentype::Matrix7d P;  
  const attitude::Config& cfg;
  static constexpr double dt = 0.004; //250hz refresh rate 

public:
  Ekf(const attitude::Config&);
  
  void fusion(
       const Eigen::Vector3d&,
       const Eigen::Vector3d&,
       const Eigen::Vector3d&,
       bool);

  Eigen::Vector3d calculateOrientation();   

  //debug
  double dbg_innov_deg = 0.0;
  double dbg_cm_norm   = 0.0;   
  Eigen::Vector3d dbg_cm  = Eigen::Vector3d::Zero();  
  Eigen::Vector3d dbg_acc = Eigen::Vector3d::Zero();  
 
  //dip gating
  double dip_ref   = 0.0;    
  int    dip_n     = 0;      
  double dbg_dip   = 0.0;    
  bool   dbg_gated = false;  
};

#endif
