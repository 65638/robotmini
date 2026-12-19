#pragma once

#include <algorithm>

//1D恒速卡尔曼滤波器（2D冷启动时用来滤x/y像素，轨道就绪后复用来滤旋转角度）
struct Kalman1D
{
    double pos = 0.0; //位置（像素或弧度）
    double vel = 0.0; //速度（像素/秒或角速度弧度/秒）

    //2x2对称协方差矩阵，只存3个数
    double p00 = 4.0;
    double p01 = 0.0;
    double p11 = 200.0;

    //过程噪声和测量噪声，默认按像素量级给初值
    double q_pos = 1.0;
    double q_vel = 50.0;
    double r_meas = 4.0;

    bool inited = false;

    //给不同单位场景（像素 vs 角度）重新设噪声参数
    void set_noise(double qp, double qv, double rm)
    {
        q_pos = qp;
        q_vel = qv;
        r_meas = rm;
    }

    //初始化或完全重置状态
    void init(double init_pos, double init_vel = 0.0,
              double init_p00 = 4.0, double init_p11 = 200.0)
    {
        pos = init_pos;
        vel = init_vel;
        p00 = init_p00;
        p01 = 0.0;
        p11 = init_p11;
        inited = true;
    }

    //切扇叶时只重置角度位置，保留已经估好的角速度vel
    void reset_pos_keep_vel(double new_pos, double new_p00 = 0.05)
    {
        pos = new_pos;
        p00 = new_p00;
        p01 = 0.0;
        inited = true;
    }

    //速度限幅，夹在[-max_abs_vel, max_abs_vel]之间
    void clamp_vel(double max_abs_vel)
    {
        vel = std::max(-max_abs_vel, std::min(max_abs_vel, vel));
    }

    void reset()
    {
        inited = false;
    }

    //预测步：按当前速度往前推dt，并更新协方差矩阵 P = F*P*F^T + Q
    void predict(double dt)
    {
        if (!inited || dt <= 0.0)
        {
            return;
        }

        pos += vel * dt;

        double next_p00 = p00 + 2.0 * dt * p01 + dt * dt * p11 + q_pos * dt;
        double next_p01 = p01 + dt * p11;
        double next_p11 = p11 + q_vel * dt;

        p00 = next_p00;
        p01 = next_p01;
        p11 = next_p11;
    }

    //更新步：拿新观测修正位置和速度，并收缩协方差矩阵 P = (I - K*H)*P
    void update(double measured_pos)
    {
        if (!inited)
        {
            init(measured_pos, 0.0);
            return;
        }

        double S = p00 + r_meas;
        double K0 = p00 / S; //位置修正权重
        double K1 = p01 / S; //速度修正权重

        double diff = measured_pos - pos;
        pos += K0 * diff;
        vel += K1 * diff;

        //先存旧值，防止改完p01后再算p11用错数
        double old_p00 = p00;
        double old_p01 = p01;
        double old_p11 = p11;

        p00 = (1.0 - K0) * old_p00;
        p01 = (1.0 - K0) * old_p01;
        p11 = std::max(1e-9, old_p11 - K1 * old_p01); //防止浮点误差减成负数
    }

    //往未来提前看dt_future秒（只读，不改状态）
    double look_ahead(double dt_future) const
    {
        return pos + vel * dt_future;
    }
};
