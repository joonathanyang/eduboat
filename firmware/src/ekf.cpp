#include "../include/ekf.h"
#include "../include/quant_utils.h"
#include <ArduinoEigenDense.h>

Ekf::Ekf(): P(P), state(state)
{
  // all states are zero when staring
  state.setZero();

  //initialze noise cov a bit larger to ensure konvergence
  P.diagonal() << Eigen::Vector4d::Ones() * 0.1, 
                  Eigen::Vector3d::Ones() * 1e-3;
}

void Ekf::timeUpdate(
    const Eigen::Vector3d& omega,
    const Eigen::Vector3d& q,
    const attitude::Config& cfg)
{
  
  //compute partial derivites
  
  Eigentype::Matrix7d A = Eigentype::Matrix7d::Zero();
  A.topRows<4>() << 0.5*quant::Somega(omega), -0.5*quant::Sdash(q);
  
  Eigentype::Matrix7x3 Lv;
  Lv << 0.5*quant::Sdash(q),
        Eigen::Matrix3d::Identity();
  
  //Discretize process and noise  with forward euler
  
  Eigentype::Matrix7d F =  Eigentype::Matrix7d::Identity() + A * dt;  Eigentype::Matrix7x3 L = Lv * dt;
  
  // perform time update, dont multiply with dt again.
  P = F * P * F.transpose() + L * cfg.Q_til * L.transpose(); 
  state = 
}

