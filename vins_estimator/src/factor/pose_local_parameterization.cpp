/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#include "pose_local_parameterization.h"

bool PoseLocalParameterization::Plus(const double* x,
                                     const double* delta,
                                     double* x_plus_delta) const
{
    Eigen::Map<const Eigen::Vector3d> p(x);
    Eigen::Quaterniond q(x[6], x[3], x[4], x[5]);

    Eigen::Map<const Eigen::Vector3d> dp(delta);
    Eigen::Vector3d dtheta(delta[3], delta[4], delta[5]);

    Eigen::Quaterniond dq = Utility::deltaQ(dtheta);

    Eigen::Map<Eigen::Vector3d> p_new(x_plus_delta);
    p_new = p + dp;

    Eigen::Quaterniond q_new = q * dq;
    q_new.normalize();

    x_plus_delta[3] = q_new.x();
    x_plus_delta[4] = q_new.y();
    x_plus_delta[5] = q_new.z();
    x_plus_delta[6] = q_new.w();

    return true;
}

bool PoseLocalParameterization::Minus(const double* y,
                                      const double* x,
                                      double* y_minus_x) const
{
    Eigen::Map<const Eigen::Vector3d> py(y);
    Eigen::Map<const Eigen::Vector3d> px(x);

    Eigen::Map<Eigen::Vector3d> dp(y_minus_x);
    dp = py - px;

    Eigen::Quaterniond qy(y[6], y[3], y[4], y[5]);
    Eigen::Quaterniond qx(x[6], x[3], x[4], x[5]);

    Eigen::Quaterniond dq = qx.inverse() * qy;
    dq.normalize();

    Eigen::AngleAxisd aa(dq);
    Eigen::Map<Eigen::Vector3d> dtheta(y_minus_x + 3);
    dtheta = aa.angle() * aa.axis();

    return true;
}

bool PoseLocalParameterization::PlusJacobian(const double*,
                                             double* jacobian) const
{
    Eigen::Map<Eigen::Matrix<double, 7, 6, Eigen::RowMajor>> J(jacobian);
    J.setZero();
    J.block<6,6>(0,0).setIdentity();
    return true;
}

bool PoseLocalParameterization::MinusJacobian(const double*,
                                              double* jacobian) const
{
    Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> J(jacobian);
    J.setZero();
    J.block<6,6>(0,0).setIdentity();
    return true;
}