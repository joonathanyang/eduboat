#ifndef CALIBRATIONACC_H
#define CALIBRATIONACC_H
#include <Eigen/Dense>

class CalibrationAcc
{
private:
    Eigen::Matrix<double,6,4> M;
    Eigen::Matrix<double,6,3> C;
    Eigen::Matrix3d T;
    Eigen::Vector3d ba0;

public:
    void computeCalibration();
    void printParams();
};

#endif
