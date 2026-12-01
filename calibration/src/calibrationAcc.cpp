#include "calibrationAcc.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>

void CalibrationAcc::computeCalibration()
{
    const Eigen::Matrix<double,4,3> x = 
    (M.transpose() * M).inverse() * M.transpose() * C;

    //cross-axis and scale factor correction
    Eigen::Matrix3d T = x.topRows<3>().transpose();
    
    //bias offset
    Eigen::Vector3d ba0 = -T.inverse() * x.row(3).transpose();
}

void CalibrationAcc::printParams()
{
    std::cout << "T" << T << std::endl;
    std::cout << "ba0" << ba0 << std::endl;
}