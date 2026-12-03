#ifndef CALIBRATIONMAG_H
#define CALIBRATIONMAG_H
#include <Eigen/Dense>

class CalibrationMag
{
private:
  Eigen::Matrix3d A_inv;
  Eigen::Vector3d b;
  
public:
  //reads cvs data into matrix and returns 
  Eigen::Matrix<double,3, Eigen::Dynamic> readCsv2Matrix();
 
  //estimated calibrations parameters and saves them
  void ellipsoidFit(Eigen::Matrix<double,3, Eigen::Dynamic> mag_data);

  //prints Ainv and b, hard code into firmware
  void printParams();
};

#endif
