#include "../include/ekf.h"
#include "../include/quant_utils.h"
#include <ArduinoEigenDense.h>
#include <cmath>
#include "../include/outlier.h"

#define RAD_2_DEG (180 / M_PI)

Ekf::Ekf(const attitude::Config& cfg): cfg(cfg) 
{
  //quanterions are zero at start, initialize bias as the mean offset in gyro measurments, ie consant gyro noise 
  state.head<4>() << 1.0, 0, 0, 0;
  state.tail<3>() = cfg.bg0;

  //how certain we are on the state initations, have a margin for better convergence
  P.setZero();
  P.diagonal() << Eigen::Vector4d::Ones() * cfg.quant_error_var, // in rad^2
                  Eigen::Vector3d::Ones() * cfg.b0_error_var;    // in (rad/s)^2, mean 0 
}

void Ekf::timeUpdate(
    const Eigen::Vector3d& omega)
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
void Ekf::timeUpdate2(const Eigen::Vector3d& omega)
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

  //normalize, bias not predicted!
  state.head<4>() = fk_1.normalized();
}

//inovation gating with chi test and mah, normtest. 250 hz
void Ekf::measurmentUpdateAcc(const Eigen::Vector3d& acc_meas)
{
  const Eigen::Vector4d q = state.head<4>(); 
  const Eigen::Vector3d yhat = quant::h_Omega(q, cfg.g0);
  const Eigen::Vector3d y_raw = cfg.T * (acc_meas - cfg.ba0);
  const Eigen::Vector3d y = y_raw.normalized();
  
  //linearize by computing jacobians
  const Eigentype::Matrix3x12 jacobians = quant::dh_dq(q);
  Eigentype::Matrix3x7 H = Eigentype::Matrix3x7::Zero();
  H.leftCols<4>() = cfg.g0(2) * jacobians.middleCols<4>(8);

  //projkection, calude tips
  const Eigen::Matrix4d Pq = Eigen::Matrix4d::Identity() - q * q.transpose();
  H.leftCols<4>() = H.leftCols<4>() * Pq;      

  //innovation
  const Eigen::Matrix3d M = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d S = H * P * H.transpose() + M * cfg.Ra_d * M.transpose(); 

  //check outlier
  bool reject_outlier = outlier_test::rejectOutlierAcc(y_raw, y, yhat, S); 
  if (reject_outlier) return; 

  //bias uppdateras av kalman gain
  const Eigentype::Matrix7x3 K = P * H.transpose() * S.inverse();
  state =  state + K * (y - yhat);
  P = (Eigentype::Matrix7d::Identity() - K * H) * P;

  state.head<4>() = state.head<4>().normalized();
}

//only compensates for yaw. 50hz 
void Ekf::measurmentUpdateMag(const Eigen::Vector3d& mag_meas)
{

  //breadboard kan inte montera så att mag och gyro axklar är samma
  const Eigen::Matrix3d R_mag2imu = (Eigen::Matrix3d() <<
     0,  1,  0,
    -1,  0,  0,
     0,  0,  1).finished();

  const Eigen::Vector4d q = state.head<4>(); 
  
  //m0 measures relative ned has to be in worldframe
  const Eigen::Vector3d cm = R_mag2imu *  
  (cfg.A_inv * (mag_meas - cfg.b_soft));
  
  const Eigen::Matrix3d sensor2World = quant::rotMat(q);
  const Eigen::Vector3d h = sensor2World * cm;
  Eigen::Vector3d ref_vec;
  ref_vec << std::hypot(h.x(),h.y()),
            0.0,
            h.z();

  const Eigen::Vector3d yhat = quant::h_Omega(q,ref_vec);
  
  //linearize
  const Eigentype::Matrix3x12 jacobians = quant::dh_dq(q);
  Eigentype::Matrix3x7 H = Eigentype::Matrix3x7::Zero();
  H.leftCols<4>() = ref_vec.x() * jacobians.leftCols<4>() + 
  ref_vec.z() * jacobians.middleCols<4>(8);

  const Eigen::Matrix3d M = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d S = H * P * H.transpose() + M * cfg.Rm_d * M.transpose(); 
 
  //check outlier
  bool reject_outlier = outlier_test::rejectOutlierMag(cm, yhat, S);
  if (reject_outlier) return; 

  const Eigentype::Matrix7x3 K = P * H.transpose() * S.inverse();
  state =  state + K * (cm - yhat);
  P = (Eigentype::Matrix7d::Identity() - K * H) * P;

  state.head<4>() = state.head<4>().normalized();
}

//add mag after
void Ekf::fusion(const Eigen::Vector3d& omega,
                 const Eigen::Vector3d& acc_meas,
                 const Eigen::Vector3d& mag_meas)
{
  timeUpdate2(omega);
  measurmentUpdateAcc(acc_meas);
  measurmentUpdateMag(mag_meas);
}

//to illustrat the orientation, dont use euler causes gimballock
Eigen::Vector3d Ekf::calculateOrientation()
{
  const Eigen::Vector4d q = state.head<4>();
  const double qw = q(0), qx = q(1), qy = q(2), qz = q(3);
  const Eigen::Vector3d g = quant::h_Omega(state.head<4>(), Eigen::Vector3d(0, 0, 1));

  double roll  =  std::asin(std::clamp(g.y(), -1.0, 1.0));
  double pitch = -std::asin(std::clamp(g.x(), -1.0, 1.0)); 
  double yaw = std::atan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz));

  Eigen::Vector3d euler_orientation {roll, pitch, yaw};
  return euler_orientation * RAD_2_DEG;
}



//cross-scale factor för acc done
//corss-scale for mag done (iron calibration)

//att göra:
//separeta accelerometer bias
//corss-scale för gyro
//borde studera innovationen se att den är gaussian
//gyro borde scalfactor och corss coup fixas se woodman

//ta reda på porjketionen i acc

//fixa yaw drift