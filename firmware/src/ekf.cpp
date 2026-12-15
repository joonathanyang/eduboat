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

// this time update seperates gyro noise and bias noise
void Ekf::timeUpdate(const Eigen::Vector3d& omega)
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

  dbg_acc = y_raw;
  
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

//add mag after
void Ekf::fusion(const Eigen::Vector3d& omega,
                 const Eigen::Vector3d& acc_meas,
                 const Eigen::Vector3d& mag_meas,
                 bool new_mag)
{
  timeUpdate(omega);
  measurmentUpdateAcc(acc_meas);
  if (new_mag) measurmentUpdateMag(mag_meas);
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

void Ekf::measurmentUpdateMag(const Eigen::Vector3d& mag_meas)
{
  const Eigen::Matrix3d R_mag2imu = (Eigen::Matrix3d() <<
     0,  1,  0,
    -1,  0,  0,
     0,  0,  1).finished();
  const double Rm_yaw = 1e-4;                       // varians för yaw [rad^2]

  const Eigen::Vector4d q = state.head<4>();
  const Eigen::Vector3d cm = cfg.A_inv * (R_mag2imu * mag_meas - cfg.b_soft);
  if (std::abs(cm.norm() - 1.0) > 0.5) return;      // stört fält -> hoppa över
  
  dbg_cm_norm = cm.norm();
  dbg_cm = cm;

  dbg_gated = false;

  if (std::abs(cm.norm() - 1.0) > 0.15) { dbg_gated = true; return; }

  const Eigen::Vector3d up_s = quant::rotMat(q).transpose() * Eigen::Vector3d::UnitZ();
  const double dip = std::asin(std::clamp(up_s.dot(cm.normalized()), -1.0, 1.0)) * 180.0 / M_PI;
  dbg_dip = dip;

  if (dip_n < 200) {                         // lär in referensen vid start
      dip_ref = (dip_ref * dip_n + dip) / (dip_n + 1);
      dip_n++;
  } else if (std::abs(dip - dip_ref) > 2.0) {
      dbg_gated = true;
      return;                                
  }

  const Eigen::Matrix3d R = quant::rotMat(q);

  const Eigen::Vector3d h = R * cm;                 
  if (std::hypot(h.x(), h.y()) < 0.1) return;       
  const double innov = -std::atan2(h.y(), h.x());   
  dbg_innov_deg = innov * 180.0 / M_PI;      

  const double r00 = R(0, 0);                       
  const double r10 = R(1, 0);                      

  const Eigentype::Matrix3x12 J = quant::dh_dq(q);
  const Eigen::RowVector4d dr00 = J.block<1, 4>(0, 0);   // dR00/dq
  const Eigen::RowVector4d dr10 = J.block<1, 4>(0, 4);   // dR10/dq

  Eigen::Matrix<double, 1, 7> H = Eigen::Matrix<double, 1, 7>::Zero();
  H.leftCols<4>() = (r00 * dr10 - r10 * dr00) / (r00 * r00 + r10 * r10);

  const Eigen::Matrix4d Pq = Eigen::Matrix4d::Identity() - q * q.transpose();
  H.leftCols<4>() = H.leftCols<4>() * Pq;

  const double S = (H * P * H.transpose())(0, 0) + Rm_yaw;
  const Eigen::Matrix<double, 7, 1> K = P * H.transpose() / S;

  state = state + K * innov;
  P = (Eigentype::Matrix7d::Identity() - K * H) * P;
  P = 0.5 * (P + P.transpose());
  state.head<4>() = state.head<4>().normalized();
}

