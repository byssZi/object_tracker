#include "object_tracker/size_kf.h"

SizeKF::SizeKF()
{
    is_initialized_ = false;

    x_.setZero();

    P_.setIdentity();
    P_ *= 0.5;

    F_.setIdentity();
    H_.setIdentity();

    // ===== Process Noise =====
    double std_l_process = 0.05;//结合实际情况调整，过程噪声标准差，预测模型越准确（Q越小），卡尔曼增益越小，滤波更相信模型预测，平滑性更好
    double std_w_process = 0.05;
    double std_h_process = 0.05;

    Q_.setZero();
    Q_(0,0) = std_l_process * std_l_process;// 过程噪声方差,预测模型越准确（Q越小），卡尔曼增益越小，滤波更相信模型预测，平滑性更好
    Q_(1,1) = std_w_process * std_w_process;
    Q_(2,2) = std_h_process * std_h_process;

    // ===== Measurement Noise =====
    double std_l_meas = 0.2;//结合实际情况调整，测量噪声标准差，传感器精度越高（R越小），卡尔曼增益越大，滤波更相信测量值，响应更快但可能更不稳定
    double std_w_meas = 0.2;
    double std_h_meas = 0.2;

    R_.setZero();
    R_(0,0) = std_l_meas * std_l_meas;//传感器精度越高（R越小），卡尔曼增益越大，滤波更相信测量值，响应更快但可能更不稳定
    R_(1,1) = std_w_meas * std_w_meas;
    R_(2,2) = std_h_meas * std_h_meas;
}

SizeKF::~SizeKF()
{
}

void SizeKF::init(double length, double width, double height)
{
    x_ << length, width, height;
    is_initialized_ = true;
}

void SizeKF::process(double l_meas, double w_meas, double h_meas)
{
    // ===== initialization =====
    if (!is_initialized_)
    {
        init(l_meas, w_meas, h_meas);
    }

    // ===== prediction =====
    predict();

    // ===== update =====
    update(l_meas, w_meas, h_meas);
}

void SizeKF::predict()
{
    if (!is_initialized_) return;

    //std::cout <<"!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"<< "\n";
    //std::cout << "before predict, state x_:\n" << x_.transpose() << "\n";
    x_ = F_ * x_;
    //std::cout << "after predict, state x_:\n" << x_.transpose() << "\n";
    //std::cout <<"!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"<< "\n";
    P_ = F_ * P_ * F_.transpose() + Q_;
    //std::cout << "P_ (Covariance Matrix):\n" << P_ << "\n\n";
    //std::cout <<"Kalman Gain K:\n" << P_ * H_.transpose() * (H_ * P_ * H_.transpose() + R_).inverse() << "\n\n";
}

void SizeKF::update(double l_meas, double w_meas, double h_meas)
{
    Eigen::Vector3d z;
    z << l_meas, w_meas, h_meas;

    Eigen::Vector3d y = z - H_ * x_;

    Eigen::Matrix3d S = H_ * P_ * H_.transpose() + R_;

    Eigen::Matrix3d K = P_ * H_.transpose() * S.inverse();

    x_ = x_ + K * y;

    Eigen::Matrix3d I = Eigen::Matrix3d::Identity();

    P_ = (I - K * H_) * P_;
}