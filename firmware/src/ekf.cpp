#include "../include/ekf.h"
#include "../include/quant_utils.h"
#include <ArduinoEigenDense.h>

Ekf::Ekf(const attitude::Config& cfg): P(P), state(state)
{
  //quanterions are zero at start, initialize Q_bias as the mean offset in gyro measurments
  state.head<4>().setZero();
  state.tail<3>() = cfg.Q_bias;

  //how certain we are on the state initations, have a margin for better convergence
  P.diagonal() << Eigen::Vector4d::Ones() * cfg.quant_var, // in radians
                  Eigen::Vector3d::Ones() * cfg.b0_var;    // in (rad/s)^2, mean 0 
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
  
  // perform time update, ie predict orientation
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
// Om värderna är tagna som konti dvs bias_std = rad/s/sqrt(s) gäller för rate random walk 
// => bias_var = rad^2 / s^3  dircretize ie multiplicera med dt => bias_var = (rad/s)^2
// nu är rate random walk samma storlek som b0 i P, dvs det går ihop

// Om värderna är tagna som rad/s, multiplicera inte med dt, 
// oftast från allen-varinas eller databland är det given i konti

// att göra: fixa Q_bias til 7x7
// fixa så att enheterna blir rätt, kom ihåg att målet är inte att enherna ska matcha i P
// utan att det ska matcha med sin respetive del i P, 
// allså quant ska vara i rad, noise i rad, och bias noise i rad/s. 
// Antar att gyra noise till hör quant, och bias noise tillhör bias

