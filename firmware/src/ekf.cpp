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

//same method as madwich yaw correkts roll and pitch, not optimal
//not same as petterson, felet här blir att yaw har påverkar andra axlarna
void Ekf::measurmentUpdateMagMadwick(const Eigen::Vector3d& mag_meas)
{
  //breadboard kan inte montera så att mag och gyro axklar är samma
  const Eigen::Matrix3d R_mag2imu = (Eigen::Matrix3d() <<
     0,  1,  0,
    -1,  0,  0,
     0,  0,  1).finished();

  const Eigen::Vector4d q = state.head<4>(); 
  
  //m0 measures relative ned has to be in worldframe
  const Eigen::Vector3d cm = 
  (cfg.A_inv * (R_mag2imu * mag_meas - cfg.b_soft));
  
  //mag meas in worldframe
  Eigen::Vector3d h = quant::sensor2World(q) * cm;

  //ref vec in world
  Eigen::Vector3d ref_vec;
  ref_vec << std::hypot(h.x(),h.y()),
            0.0,
            h.z();

  //measruments should be in sensor frame
  const Eigen::Vector3d y = quant::world2Sensor(q) * h;
 
  //sensorframe
  const Eigen::Vector3d yhat = quant::h_Omega(q,ref_vec);
  
  //linearize
  const Eigentype::Matrix3x12 jacobians = quant::dh_dq(q);
  Eigentype::Matrix3x7 H = Eigentype::Matrix3x7::Zero();
  
  //remove z komponenet
  H.leftCols<4>() = ref_vec.x() * jacobians.leftCols<4>();
  //+ ref_vec.z() * jacobians.middleCols<4>(8);

  const Eigen::Matrix3d M = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d S = H * P * H.transpose() + M * cfg.Rm_d * M.transpose(); 
 
  //check outlier
  bool reject_outlier = outlier_test::rejectOutlierMag(cm, yhat, S);
  if (reject_outlier) return; 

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
  timeUpdate2(omega);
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

//only compensates for yaw. 50hz
//funkar bra men mag återhemtar sig lite långsamt
void Ekf::measurmentUpdateMag1(const Eigen::Vector3d& mag_meas)
{
  const Eigen::Matrix3d R_mag2imu = (Eigen::Matrix3d() <<
     0,  1,  0,
    -1,  0,  0,
     0,  0,  1).finished();

  const double Rm_yaw = 1e-3;

  const Eigen::Vector4d q = state.head<4>();
  const double qw = q(0), qx = q(1), qy = q(2), qz = q(3);

  //rotera först, kalibrera sedan (kalibreringen gjord i IMU-axlar)
  const Eigen::Vector3d cm = cfg.A_inv * (R_mag2imu * mag_meas - cfg.b_soft);

  //norm gating
  if (std::abs(cm.norm() - 1.0) > 10) return;

  //till världsramen
  const Eigen::Vector3d h = quant::sensor2World(q) * cm;
  if (std::hypot(h.x(), h.y()) < 0.1) return;

  //yaw-fel
  const double innov = -std::atan2(h.y(), h.x());

  //H = d(yaw)/dq
  const double a = 2.0 * (qw*qz + qx*qy);
  const double b = 1.0 - 2.0 * (qy*qy + qz*qz);
  const double den = a*a + b*b;

  Eigen::Matrix<double, 1, 7> H = Eigen::Matrix<double, 1, 7>::Zero();
  H(0) = (b * 2*qz) / den;
  H(1) = (b * 2*qy) / den;
  H(2) = (b * 2*qx + a * 4*qy) / den;
  H(3) = (b * 2*qw + a * 4*qz) / den;

  //projektion
  const Eigen::Matrix4d Pq = Eigen::Matrix4d::Identity() - q * q.transpose();
  H.leftCols<4>() = H.leftCols<4>() * Pq;

  //Kalman-uppdatering med ett tal
  const double S = (H * P * H.transpose())(0, 0) + Rm_yaw;
  const Eigen::Matrix<double, 7, 1> K = P * H.transpose() / S;

  state = state + K * innov;
  P = (Eigentype::Matrix7d::Identity() - K * H) * P;
  P = 0.5 * (P + P.transpose());

  state.head<4>() = state.head<4>().normalized();
}

// Funkar bra men har dessa nackdelar:
//magnometer beter sig skumt vid höga vinklar, hoppar från nära singularitet
//måste alltid projicera då P har en frihetsgrad mer än vinklar
//error state fixar båda problmeen
void Ekf::measurmentUpdateMag(const Eigen::Vector3d& mag_meas)
{
  // ---------- Inställningar ----------
  const Eigen::Matrix3d R_mag2imu = (Eigen::Matrix3d() <<
     0,  1,  0,
    -1,  0,  0,
     0,  0,  1).finished();
  const double Rm_yaw = 1e-4;                       // varians för yaw [rad^2]

  const Eigen::Vector4d q = state.head<4>();

  // ---------- 1. Kalibrera mätningen (rotera först, kalibrera sedan) ----------
  const Eigen::Vector3d cm = cfg.A_inv * (R_mag2imu * mag_meas - cfg.b_soft);
  if (std::abs(cm.norm() - 1.0) > 0.5) return;      // stört fält -> hoppa över

  //för att se vart vi borde kalibera mag
  dbg_cm_norm = cm.norm();
  dbg_cm = cm;

  dbg_gated = false;

// --- Grind 1: fältstyrka (Roetenberg m.fl. 2007) ---
  if (std::abs(cm.norm() - 1.0) > 0.15) { dbg_gated = true; return; }

  // --- Grind 2: inklination (Roetenberg m.fl. 2007) ---
  const Eigen::Vector3d up_s = quant::rotMat(q).transpose() * Eigen::Vector3d::UnitZ();
  const double dip = std::asin(std::clamp(up_s.dot(cm.normalized()), -1.0, 1.0)) * 180.0 / M_PI;
  dbg_dip = dip;

  if (dip_n < 200) {                         // lär in referensen vid start
      dip_ref = (dip_ref * dip_n + dip) / (dip_n + 1);
      dip_n++;
  } else if (std::abs(dip - dip_ref) > 2.0) {
      dbg_gated = true;
      return;                                // stört fält → ingen mag-uppdatering
  }

  // ---------- 2. Rotationsmatrisen R (sensor -> värld) ----------
  const Eigen::Matrix3d R = quant::rotMat(q);

  // ---------- 3. Innovation: hur fel är yaw? ----------
  const Eigen::Vector3d h = R * cm;                 // fältet i världen
  if (std::hypot(h.x(), h.y()) < 0.1) return;       // för litet horisontellt fält
  const double innov = -std::atan2(h.y(), h.x());   // sann - skattad yaw
  dbg_innov_deg = innov * 180.0 / M_PI;      // <-- NY

  // ---------- 4. Yaw = atan2(R10, R00): värdena ----------
  const double r00 = R(0, 0);                       // nosen mot norr
  const double r10 = R(1, 0);                       // nosen mot väster

  // ---------- 5. Derivatorna av R00 och R10 ur dh_dq ----------
  const Eigentype::Matrix3x12 J = quant::dh_dq(q);
  const Eigen::RowVector4d dr00 = J.block<1, 4>(0, 0);   // dR00/dq
  const Eigen::RowVector4d dr10 = J.block<1, 4>(0, 4);   // dR10/dq

  // ---------- 6. H = d(yaw)/dq, derivatan av atan2 (kedjeregeln) ----------
  //   d atan2(y,x) = (x*dy - y*dx) / (x^2 + y^2),  y = R10, x = R00
  Eigen::Matrix<double, 1, 7> H = Eigen::Matrix<double, 1, 7>::Zero();
  H.leftCols<4>() = (r00 * dr10 - r10 * dr00) / (r00 * r00 + r10 * r10);

  // ---------- 7. Projektion: ta bort q:s längdriktning ----------
  const Eigen::Matrix4d Pq = Eigen::Matrix4d::Identity() - q * q.transpose();
  H.leftCols<4>() = H.leftCols<4>() * Pq;
  // H(4..6) = 0: yaw beror inte direkt på gyrobias

  // ---------- 8. Kalman-steget ----------
  const double S = (H * P * H.transpose())(0, 0) + Rm_yaw;
  const Eigen::Matrix<double, 7, 1> K = P * H.transpose() / S;

  state = state + K * innov;
  P = (Eigentype::Matrix7d::Identity() - K * H) * P;
  P = 0.5 * (P + P.transpose());
  state.head<4>() = state.head<4>().normalized();
}
//mag ska ge yaw relativ startpunkt så borde alltid börja som 0
//vi vill bara ha ut "näsa" dvs norr och öst i x komponeten
//För att ta ut H behöver vi dervatan av yaw vinkel
//vi tar först ut yaw vinkel med Roch derverar, på papper ser vi
// att dervatan av vinkel behövser R och R'

//vi väljer att använda ESKF istället som löser det samt för koden lättare för exjobb
//funkar bra med odometri
//samma dip magnometer ska användas, kallibrear fysika värden
//norm av magnometer med

