#ifndef CALIBRATION_H
#define CALIBRATION_H
#include <Eigen/Dense>

class Calibration
{
private:
  Eigen::Matrix3d A_inv;
  Eigen::Vector3d b;
  
public:
  //reads cvs data into matrix and returns 
  Eigen::Matrix<double,3, 2000> readCsv2Matrix();
 
  //estimated calibrations parameters and saves them
  void ellipsoidFit(Eigen::Matrix<double,3, 2000> mag_data);

  //prints Ainv and b
  void printParams();
  
  const Eigen::Vector3d applyCal(const Eigen::Vector3d&);

};

#endif
