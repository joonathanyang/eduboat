#ifndef CALIBRATIONACC_H
#define CALIBRATIONACC_H

#include <ArduinoEigenDense.h>

//class only used for ofline calibration to find params
//use these params in config file
class CalibrationAcc
{
private:
    Eigen::Matrix<double,6,4> M;
    Eigen::Matrix<double,6,3> C;
    
    Eigen::Matrix3d T;
    Eigen::Vector3d ba0;

public:
    CalibrationAcc();
    void computeCalibration();
    void printParams();
};

#endif
