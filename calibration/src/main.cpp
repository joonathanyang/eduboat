#include "../include/calibrationMag.h"
#include <Eigen/Dense>

//small program for offline clalibration. Use params för mag cal
int main()
{
  CalibrationMag calOBJ;
  Eigen::Matrix<double,3, Eigen::Dynamic> mag_data = calOBJ.readCsv2Matrix();
  calOBJ.ellipsoidFit(mag_data);
  calOBJ.printParams();

  return 0;
}


