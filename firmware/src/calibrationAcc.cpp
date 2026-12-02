#include "../include/calibrationAcc.h"

CalibrationAcc::CalibrationAcc()
{
    C  << 1,  0, 0, 
         -1,  0, 0,
          0,  1, 0,
          0, -1, 0,
          0,  0, 1,
          0,  0,-1;

    //can add two more postions according to dfrobot
    M << 1.01766,  0.00663, 0.28495, 1,
        -0.98294,  0.00826, 0.22937, 1,
         0.02334,  0.98988, 0.27477, 1,
         0.02025, -1.01569, 0.30126, 1,
        -0.01088,  0.00138, 1.29990, 1,
         0.05122,  0.00838,-0.72592, 1; 

}

void CalibrationAcc::computeCalibration()
{
    const Eigen::Matrix<double,4,3> x = 
    (M.transpose() * M).inverse() * M.transpose() * C;

    //cross-axis and scale factor correction
    T = x.topRows<3>().transpose();
    
    //bias offset
    ba0 = -T.inverse() * x.row(3).transpose();
}

void CalibrationAcc::printParams()
{
  Serial.println("T:");
  for (int r = 0; r < 3; r++) 
  {
    Serial.print(T(r,0), 6); Serial.print(", ");
    Serial.print(T(r,1), 6); Serial.print(", ");
    Serial.println(T(r,2), 6);
  }

  Serial.println("ba0:");
  Serial.print(ba0(0), 6); Serial.print(", ");
  Serial.print(ba0(1), 6); Serial.print(", ");
  Serial.print(ba0(2), 6); 
}

