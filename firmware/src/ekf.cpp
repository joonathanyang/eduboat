#include "../include/ekf.h"
#include "../include/quant_utils.h"
#include <ArduinoEigenDense.h>

Ekf::Ekf(const attitude::Config& cfg): P(P), state(state)
{
  //quanterions are zero at start, initialize Q_bias as the mean offset in gyro measurments
  state.head<4>().setZero();
  state.tail<3>() = cfg.Q_bias;

  //how certain we are on the state initations, have a margin for better convergence
  P.diagonal() << Eigen::Vector4d::Ones() * cfg.quant_error_var, // in radians
                  Eigen::Vector3d::Ones() * cfg.b0_error_var;    // in (rad/s)^2, mean 0 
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
  Eigen::Vector4d fk_1 = q + dt * 0.5 * quant::Somega(omega - b) * q;

  //normalize
  state.head<4>() = fk_1.normalized();
}

// this time update seperates gyro noise and bias noise
void Ekf::timeUpdate2(
    const Eigen::Vector3d& omega,
    const attitude::Config& cfg)
{
  
  const Eigen::Vector4d q = state.head<4>(); 
  const Eigen::Vector3d b = state.tail<3>();

  //compute Jakobians. Subtract bias to be more accurate
  Eigentype::Matrix7d A = Eigentype::Matrix7d::Zero();
  A.topRows<4>() << 0.5*quant::Somega(omega - b), -0.5*quant::Sdash(q);
 
  //bias is not driven by gyro noise
  Eigentype::Matrix7x3 Lv;
  Lv << 0.5*quant::Sdash(q),
        Eigen::Matrix3d::Zero();
  
  //Discretize process and gyro noise with forward euler 
  Eigentype::Matrix7d F =  Eigentype::Matrix7d::Identity() + A * dt;
  Eigentype::Matrix7x3 L = Lv * dt;
  
  // perform time update, ie predict orientation. Qbias multi with dt since we use conti allen-varins
  P = F * P * F.transpose() + L * cfg.Q_til * L.transpose() + cfg.Q_bias * dt; 

  //use disctrized fk-1 not continues qdot. bias is not predicted
  Eigen::Vector4d fk_1 = q + dt * 0.5 * quant::Somega(omega - b) * q;

  //normalize
  state.head<4>() = fk_1.normalized();
}

// notera skillad i Qbias och Qtil. Qbias är rate random walk brus som finns i bias. 
// initeringen subraheas bort men kommer långsamt driva pga flickering etc

//Q_til är gyro bruset dvs angle random walk (vittbrus). Det är gyro brus som varinerar mest. 
//Detta brus subtraheras inte utan ändrar på osäkerheten P i våran gyro mätning.

//Gyro bruset ger oss brus i mätning, detta rate brus integrear och ger vikel fel
//vita bruset har 0 mean så driften rate driften har igen speciell vinkel.
//Varför detta integration skapar drift även när mean är 0 
//förklarars av https://www.cl.cam.ac.uk//techreports/UCAM-CL-TR-696.pdf

//bias bruset ger självklart drift med då bias driftar -> integrering ger rate drift -> som ger vikel drift 
//viktigt: biasbrus är dervatan av rate, inte samma enhet som gyro bruset

//Nästa fråga: Varför Predictar vi inte bias, utan endast ändrar P beroende på bias? 

// Hur ska vi ens discretizera Q_bias? 
// Kom ihåg att Q_gyro (angle random walk varians) är discretizerad, dess varians är i (rad/s)^2
// discretiseringen kommer från att vi mätt märdet var(b0). Inte från allen-varins
// LQ_gyroL' ger oss rad^2, vilket alltså är quant error varains storleken.
// Dvs den matchar med quanterrorvar i P

// För Q_bias (rate random walk) tar vi värdet från allen-varins, dvs är det kontinuleigt
// rate random walk konti ger bias_std = rad/s/sqrt(s)
// => bias_var = rad^2 / s^3  dircretize ie multiplicera med dt => bias_var = (rad/s)^2
// nu är rate random walk samma storlek som b0_error_var i P

// Om värderna är tagna som discreta, multiplicera inte med dt, 
// oftast från allen-varinas eller databland är det given i konti

// att göra: fixa Q_bias til 7x7
// fixa så att enheterna blir rätt, kom ihåg att målet är inte att enherna ska matcha i P
// utan att det ska matcha med sin respetive del i P, 

//quant är i rad, quant_error_varians i P är i rad^2, dvs måste angle random walk varians vara i rad^2 i P matrixen
// bias är i rad/s, bias_error_varinas i P är i (rad/s)^2, dvs måste rate random walk varians vara i (rad/s)^2
// Antar att gyra noise till hör quant, och bias noise tillhör bias

