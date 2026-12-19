#pragma once

#include <opencv2/opencv.hpp>
#include <algorithm>

//1D恒加速度卡尔曼滤波器（给变速大符用，状态是[角度, 角速度, 角加速度]）
struct KalmanCA
{
    cv::Vec3d x = cv::Vec3d(0.0, 0.0, 0.0); //状态向量 [theta, omega, alpha]
    cv::Matx33d P = cv::Matx33d::eye();     //3x3协方差矩阵

    double q_pos = 1e-4;
    double q_vel = 5e-2;
    double q_acc = 2.0;
    double r_meas = 0.015;

    bool inited = false;

    void set_noise(double qp, double qv, double qa, double rm)
    {
        q_pos = qp;
        q_vel = qv;
        q_acc = qa;
        r_meas = rm;
    }

    void init(double init_pos, double init_vel = 0.0, double init_acc = 0.0)
    {
        x = cv::Vec3d(init_pos, init_vel, init_acc);
        P = cv::Matx33d::zeros();
        P(0, 0) = 0.05;
        P(1, 1) = 10.0;
        P(2, 2) = 20.0;
        inited = true;
    }

    //切扇叶时只换角度，保留已经估好的角速度和角加速度
    void reset_pos_keep_motion(double new_pos, double new_p00 = 0.05)
    {
        x[0] = new_pos;
        P(0, 0) = new_p00;
        P(0, 1) = P(1, 0) = 0.0;
        P(0, 2) = P(2, 0) = 0.0;
        inited = true;
    }

    void reset()
    {
        inited = false;
    }

    //预测步：按匀加速公式外推状态，并更新协方差 P = F*P*F^T + Q
    void predict(double dt)
    {
        if (!inited || dt <= 0.0)
        {
            return;
        }

        cv::Matx33d F(
            1.0, dt,  0.5 * dt * dt,
            0.0, 1.0, dt,
            0.0, 0.0, 1.0
        );
        x = F * x;

        cv::Matx33d Q = cv::Matx33d::zeros();
        Q(0, 0) = q_pos * dt;
        Q(1, 1) = q_vel * dt;
        Q(2, 2) = q_acc * dt;

        P = F * P * F.t() + Q;
    }

    //更新步：拿角度观测同时修正角度、角速度和角加速度
    void update(double measured_pos)
    {
        if (!inited)
        {
            init(measured_pos);
            return;
        }

        double S = P(0, 0) + r_meas;
        cv::Vec3d K(P(0, 0) / S, P(1, 0) / S, P(2, 0) / S);
        x += K * (measured_pos - x[0]);

        cv::Matx33d I_KH = cv::Matx33d::eye();
        I_KH(0, 0) -= K[0];
        I_KH(1, 0) -= K[1];
        I_KH(2, 0) -= K[2];

        P = I_KH * P;
        P = 0.5 * (P + P.t()); //保持矩阵对称
        P(0, 0) = std::max(1e-9, P(0, 0));
        P(1, 1) = std::max(1e-9, P(1, 1));
        P(2, 2) = std::max(1e-9, P(2, 2));
    }

    //对角速度和角加速度限幅
    void clamp_motion(double max_v, double max_a)
    {
        x[1] = std::max(-max_v, std::min(max_v, x[1]));
        x[2] = std::max(-max_a, std::min(max_a, x[2]));
    }

    //往未来看dt_future秒，加速度项的时间上限卡在0.35s防止过冲
    double look_ahead(double dt_future) const
    {
        double dt_a = std::min(dt_future, 0.35);
        return x[0] + x[1] * dt_future + 0.5 * x[2] * dt_a * dt_a;
    }

    double pos() const { return x[0]; }
    double vel() const { return x[1]; }
    double acc() const { return x[2]; }
};
