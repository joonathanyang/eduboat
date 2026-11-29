#ifndef OUTLIER_H
#define OUTLIER_H

#include <ArduinoEigenDense.h>
#include <cmath>

namespace outlier_test
{
    inline bool innovationGating(
        const Eigen:.Vector3d& y,
        const Eigen:.Vector3d& yhat,
        const Eigen::Matrix3d& S)
    {
        const double mahobialis_dist = 
        (y - yhat).transpose() * S.inverse() * (y - yhat);
        
        if (mahobialis_dist < 11.345) return false;
        return true;
    }

    inline bool rejectOutlierAcc(
        const Eigen::Vector3d& acc_meas,
        const Eigen:.Vector3d& y,
        const Eigen:.Vector3d& yhat,
        const Eigen::Matrix3d& S)
    {
        //norm
        if (abs(acc_meas.norm() - 9.81) > 2.0) innovationGating(y , yhat, S);
    } 


    inline bool rejectOutlierMag(
        const Eigen::Vector3d& mag_meas,
        const Eigen::Vector3d& y,
        const Eigen:.Vector3d& yhat,
        const Eigen::Matrix3d& S)
    {
        //norm
        if (abs(mag_meas.norm() - 1.0) > 0.5) innovationGating(y, yhat, S);
    } 
}

#endif