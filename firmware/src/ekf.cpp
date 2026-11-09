#include "../include/ekf.h"
#include "../include/quant_utils.h"
#include <ArduinoEigenDense.h>

Ekf::Ekf(const attitude::Config& cfg): P(P), state(state)
{
  //quanterions are zero at start, initialize bias as the mean offset in gyro measurments
  state.head<4>().setZero();
  state.tail<3>() = cfg.bg0;

  //how certain we are on the state initations, have a margin for better convergence
  P.diagonal() << Eigen::Vector4d::Ones() * cfg.quant_error_var, // in rad^2
                  Eigen::Vector3d::Ones() * cfg.b0_error_var;    // in (rad/s)^2, mean 0 
}

void Ekf::timeUpdate(
    const Eigen::Vector3d& omega,
    const attitude::Config& cfg)
{
  
  const Eigen::Vector4d q = state.head<4>(); 
  const Eigen::Vector3d bg = state.tail<3>();

  //compute Jakobians. Subtract bias to be more accurate
  Eigentype::Matrix7d A = Eigentype::Matrix7d::Zero();
  A.topRows<4>() << 0.5*quant::Somega(omega - bg), -0.5*quant::Sdash(q);
  
  Eigentype::Matrix7x3 Lv;
  Lv << 0.5*quant::Sdash(q),
        Eigen::Matrix3d::Identity();
  
  //Discretize process and noise with forward euler 
  Eigentype::Matrix7d F =  Eigentype::Matrix7d::Identity() + A * dt;
  Eigentype::Matrix7x3 L = Lv * dt;
  
  // perform time update, ie predict orientation
  P = F * P * F.transpose() + L * cfg.Q_gyro_d * L.transpose(); 

  //use disctrized fk-1 not continues qdot. bias is not predicted
  Eigen::Vector4d fk_1 = q + dt * 0.5 * quant::Somega(omega - bg) * q;

  //normalize
  state.head<4>() = fk_1.normalized();
}

// this time update seperates gyro noise and bias noise
void Ekf::timeUpdate2(
    const Eigen::Vector3d& omega,
    const attitude::Config& cfg)
{
  const Eigen::Vector4d q = state.head<4>(); 
  const Eigen::Vector3d bg = state.tail<3>();
  const Eigentype::Matrix7d Q_bias = Eigentype::Matrix7d::Zero();
  Q_bias.bottomRightCorner<3,3>() = cfg.Q_bias_d;

  //compute Jakobians. Subtract bias to be more accurate
  Eigentype::Matrix7d A = Eigentype::Matrix7d::Zero();
  A.topRows<4>() << 0.5*quant::Somega(omega - bg), -0.5*quant::Sdash(q);
 
  //bias is not driven by gyro noise
  Eigentype::Matrix7x3 Lv;
  Lv << 0.5*quant::Sdash(q),
        Eigen::Matrix3d::Zero();
  
  //Discretize process and gyro noise with forward euler 
  Eigentype::Matrix7d F =  Eigentype::Matrix7d::Identity() + A * dt;
  Eigentype::Matrix7x3 L = Lv * dt;
  
  // perform time update, ie predict orientation. Qbias * dt since we use conti allen-varins
  P = F * P * F.transpose() + L * cfg.Q_gyro_d * L.transpose() + Q_bias * dt; 

  //use disctrized fk-1 not continues qdot. bias is not predicted
  Eigen::Vector4d fk_1 = q + dt * 0.5 * quant::Somega(omega - bg) * q;

  //normalize
  state.head<4>() = fk_1.normalized();
}

void Ekf::measurmentUpdateAcc(
    const Eigen::Vector3d& acc_meas,
    const attitude::Config& cfg,
    const Eigen::Vector4d& q)
{
  //linearize by computing jacobians
  const Eigentype::Matrix3x12 jacobians = quant::dh_dq(q, cfg.g0);
  const Eigentype::Matrix3x4 dh_dq3 = jacobians.middleCols<4>(8);
  const Eigen::Matrix3d dh_db = Eigen::Matrix3d::Zero();

  Eigentype::Matrix3x7 H << dh_dq3, dh_db;
  H = cfg.g0(2) *  H;
  const Eigen::Matrix3d M = Eigen::Matrix3d::Identity();
  
  const auto S = H * P * H.transpose() + M * cfg.Ra_d * M.transpose(); 
  const auto K = P * H.transpose() * S.inverse();
  state =  state + K * ((acc_means - cfg.ba0) - )
 
}

//initeringen ska inte var cfg.Q_bias, då detta är en covmat
//den ska bara bara vara en vektor b0 av mean värderna, fixa detta

//initera bias state som b0, osäkerheten kommer ändras i timeupdatedvs P, men själva värdet av bias ändra genom b = b + Qbias förrens i mearsument update där Kalman gain löser det




