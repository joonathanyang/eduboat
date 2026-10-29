#include "../include/ekf.h"
#include "../include/quant_utils.h"
#include <ArduinoEigenDense.h>

Ekf::Ekf(): P(P), state(state)
{
  //quanterions are zero at start, initialize bias as the mean offset in gyro measurments
  state.setZero();

  //how certain we are on the state initations, have a margin for better convergence
  P.diagonal() << Eigen::Vector4d::Ones() * 0.1, 
                  Eigen::Vector3d::Ones() * 1e-3;
}

void Ekf::timeUpdate(
    const Eigen::Vector3d& omega,
    const attitude::Config& cfg)
{
  
  const Eigen::Vector4d q = state.head<4>(); 
  const Eigen::Vector3d b = state.tail<3>();

  //compute Jakobians. Subtract bias to be more accurate
  Eigentype::Matrix7d A = Eigentype::Matrix7d::Zero();
  A.topRows<4>() << 0.5*quant::Somega(omega - b), -0.5*quant::Sdash(q);
  
  Eigentype::Matrix7x3 Lv;
  Lv << 0.5*quant::Sdash(q),
        Eigen::Matrix3d::Identity();
  
  //Discretize process and noise with forward euler 
  Eigentype::Matrix7d F =  Eigentype::Matrix7d::Identity() + A * dt;
  Eigentype::Matrix7x3 L = Lv * dt;
  
  // perform time update, ie predict orientation
  P = F * P * F.transpose() + L * cfg.Q_til * L.transpose(); 

  //use disctrized fk-1 not continues qdot. bias is not predicted
  state.head<4>() = q + dt * 0.5 * quant::Somega(omega - b);
}

// se om det är nödväningt att dela upp Lv, i gyroburs och biasbrus, titta boken
// använt disrceta state uppatering inte konti
// skillnad mellan bias drift, och bias noise?
// vi måste normalizera kvanterionen med!
