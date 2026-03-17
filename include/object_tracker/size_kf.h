#pragma once

#include <Eigen/Dense>
#include <iostream>
class SizeKF
{
public:
    SizeKF();
    ~SizeKF();

    // 对外唯一接口
    void process(double l_meas, double w_meas, double h_meas);

    Eigen::Vector3d x_;   // state [l, w, h]

private:

    void init(double length, double width, double height);
    void predict();
    void update(double l_meas, double w_meas, double h_meas);

private:

    bool is_initialized_;

    Eigen::Matrix3d P_;   // covariance

    Eigen::Matrix3d F_;   // state transition
    Eigen::Matrix3d H_;   // observation matrix

    Eigen::Matrix3d Q_;   // process noise
    Eigen::Matrix3d R_;   // measurement noise
};