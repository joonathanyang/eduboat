#include "../include/ekf.h"
#include "../include/quant_utils.h"
#include <ArduinoEigenDense.h>
#include <cmath>

Ekf::Ekf(const attitude::Config& cfg): P(P), state(state)
{
  //quanterions are zero at start, initialize bias as the mean offset in gyro measurments, ie consant gyro noise 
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
  Eigentype::Matrix7d Q_bias = Eigentype::Matrix7d::Zero();
  Q_bias.bottomRightCorner<3,3>() = cfg.Q_bias_d;

  //compute Jakobians. Subtract bias to be more accurate
  Eigentype::Matrix7d A = Eigentype::Matrix7d::Zero();
  A.topRows<4>() << 0.5*quant::Somega(omega - bg), -0.5*quant::Sdash(q);
 
  //bias is not driven by gyro noise, drivs a biasnoise, ej i state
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

//inovation gating med chi test och mah samt normtest
void Ekf::measurmentUpdateAcc(
    const Eigen::Vector3d& acc_meas,
    const attitude::Config& cfg,
    const Eigen::Vector4d& q)
{
  const Eigen::Vector3d yhat = quant::h_Omega(q, cfg.g0);

  //linearize by computing jacobians
  const Eigentype::Matrix3x12 jacobians = quant::dh_dq(q);
  Eigentype::Matrix3x7 H = Eigentype::Matrix3x7::Zero();
  H.leftCols<4>() = cfg.g0(2) * jacobians.middleCols<4>(8);

  //bias uppdateras av kalman gain, predictas ej i timeupdate
  const Eigen::Matrix3d M = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d S = H * P * H.transpose() + M * cfg.Ra_d * M.transpose(); 
  const Eigentype::Matrix7x3 K = P * H.transpose() * S.inverse();

  //innovation should be gaussian
  state =  state + K * ((acc_meas - cfg.ba0) - yhat);
  P = (Eigentype::Matrix7d::Identity() - K * H) * P;

  state.head<4>() = state.head<4>().normalized();
}

//only compensates for yaw
void Ekf::measurmentUpdateMag(const Eigen::Vector3d& mag_meas,
                              const attitude::Config& cfg,
                              const Eigen::Vector4d& q,
                              const Calibration& calOBJ)
{
  //m0 has to be in worldframe
  const Eigen::Vector3d cm = calOBJ.applyCal(mag_meas).normalized();
  const Eigen::Matrix3d sensor2World = quant::rotMat(q);
  const Eigen::Vector3d h = sensor2World * cm;
  const Eigen::Vector3d ref_vec << std::hypot(h.x(),h.y()),
                                   0.0,
                                   h.z();

  const Eigen::Vector3d yhat = quant::h_Omega(q,ref_vec);
  const Eigentype::Matrix3x12 jacobians = quant::dh_dq(q);
  Eigentype::Matrix3x11 H = Eigentype::Matrix3x11::Zero();
  H.leftCols<4>() = ref_vec.x() * jacobians.middleCols<4>(4);
  H.middleCols<4>(4) = ref_vec.z() * jacobians.middleCols<4>(8);

  const Eigen::Matrix3d M = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d S = H * P * H.transpose() + M * cfg.Rm_d * M.transpose(); 
  const Eigentype::Matrix7x3 K = P * H.transpose() * S.inverse();

  //innovation should be gaussian
  state =  state + K * (mag_meas - yhat);
  P = (Eigentype::Matrix7d::Identity() - K * H) * P;

  state.head<4>() = state.head<4>().normalized();
 
  //norm of meas should be 1
}


//cross coupling fixa för acc, samt separaera acc noise och bias
//borde studera innovationen se att den är gaussian
//gyro borde scalfactor fixas se woodman

//fixa innvovations gaintg för mag och acc
