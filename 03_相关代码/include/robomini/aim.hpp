#pragma once

#include <opencv2/opencv.hpp>
#if __has_include(<opencv2/geometry.hpp>)
#include <opencv2/geometry.hpp>
#endif
#include <algorithm>
#include <cmath>
#include <vector>
#include "robomini/config.hpp"
#include "robomini/pose.hpp"
#include "robomini/predictor.hpp"
#include "robomini/vision.hpp"

//弹道解算结果
struct BallisticSolution
{
    bool valid = false;
    double distance_m = 0.0;
    double yaw_deg = 0.0;       //偏航角，左正右负
    double geo_pitch_deg = 0.0; //几何俯仰角，上正下负（不考虑重力）
    double bal_pitch_deg = 0.0; //加了重力下坠补偿后的仰角
    double t_fly = 0.0;         //子弹飞行时间
};

//把相机坐标系3D点转成枪口Yaw/Pitch和子弹飞行时间
inline BallisticSolution solveBallistic(const cv::Vec3d& p_cam, double bullet_speed)
{
    BallisticSolution sol;
    double xc = p_cam[0];
    double yc = p_cam[1];
    double zc = p_cam[2];
    if (zc <= 0.1 || bullet_speed <= 0.5)
    {
        return sol;
    }

    //转到枪口前-左-上坐标系
    double xw = zc;
    double yw = -xc;
    double zw = -yc;
    double horiz = std::hypot(xw, yw);

    double yaw_rad = std::atan2(yw, xw);
    double geo_pitch_rad = std::atan2(zw, horiz);

    sol.distance_m = std::sqrt(xc * xc + yc * yc + zc * zc);
    sol.yaw_deg = yaw_rad * 180.0 / CV_PI;
    sol.geo_pitch_deg = geo_pitch_rad * 180.0 / CV_PI;

    //抛物线重力补偿解析解
    const double g = 9.81;
    double v2 = bullet_speed * bullet_speed;
    double disc = 1.0 - (2.0 * g * zw) / v2 - (g * g * horiz * horiz) / (v2 * v2);
    if (disc >= 0.0 && horiz > 0.1)
    {
        double tan_theta = (v2 / (g * horiz)) * (1.0 - std::sqrt(disc));
        double bal_pitch_rad = std::atan(tan_theta);
        sol.bal_pitch_deg = bal_pitch_rad * 180.0 / CV_PI;
        sol.t_fly = horiz / (bullet_speed * std::cos(bal_pitch_rad));
    }
    else
    {
        sol.bal_pitch_deg = sol.geo_pitch_deg;
        sol.t_fly = sol.distance_m / bullet_speed;
    }

    sol.valid = true;
    return sol;
}

//把预测出来的2D像素点去畸变反投影成射线，再乘当前深度Z得到未来3D位置
inline cv::Vec3d backprojectPixel(const cv::Point2f& disp_pt,
                                  int cur_w,
                                  int cur_h,
                                  double z_cam,
                                  const CameraIntrinsics& cam)
{
    cv::Point2f calib_pt = cam.toCalibPixel(disp_pt, cur_w, cur_h);
    std::vector<cv::Point2f> src = {calib_pt};
    std::vector<cv::Point2f> norm_pts;
    cv::undistortPoints(src, norm_pts, cam.K, cam.D);

    double xn = norm_pts[0].x;
    double yn = norm_pts[0].y;
    return cv::Vec3d(z_cam * xn, z_cam * yn, z_cam);
}

//完整预测与瞄准结果（分开存当前位置和未来位置）
struct AimResult
{
    Prediction cur_filt;
    Prediction future;
    bool closed_loop = false;     //是否跑通了t_fly驱动的3D闭环
    bool ballistic_valid = false; //future_aim是否有效
    double total_lead_s = 0.0;    //最终用到的总提前量
    BallisticSolution current_aim;
    BallisticSolution future_aim; //未来位置对应的枪口转角
};

// 本机训练场相机固定，光轴仰角与发射架零位不同。将右、下、前转到云台零位。
// 0.020 m 为乒乓球与竖直靶面初次接触时的球心偏移。
inline cv::Vec3d unityPivotPoint(const cv::Vec3d& q)
{
    constexpr double c=0.98475254, s=0.17396128;
    return {q[0], c*q[1]-s*q[2]-(0.5371046-0.446),
            s*q[1]+c*q[2]+(2.070-2.0454042)-0.020};
}

//结合PnP深度和预测器：有有效深度就迭代3次算t_fly闭环，否则退回手动dt_lead的2D预测
inline AimResult forecastAim(const RunePredictor& predictor,
                             const PoseInfo& pose,
                             const CameraIntrinsics& cam,
                             const FrameInfo& frame,
                             const Config& cfg, bool unity=false)
{
    AimResult res;
    res.cur_filt = predictor.predictAt(0.0);

    //实车相机模式才把推理时间算进提前量
    double infer_delay = (cfg.input_mode == InputMode::CAMERA) ? frame.dt_infer : 0.0;

    if (pose.valid && cam.valid)
    {
        res.current_aim = solveBallistic(unity ? unityPivotPoint(pose.tvec) : pose.tvec, cfg.bullet_speed_mps);
        if (res.current_aim.valid)
        {
            double t_fly = res.current_aim.t_fly;
            //迭代3次让“提前时间”和“未来位置对应的飞行时间”收敛
            for (int iter = 0; iter < 3; ++iter)
            {
                double lead = t_fly + cfg.system_delay_s + infer_delay;
                Prediction pred = predictor.predictAt(lead);
                if (!pred.valid)
                {
                    break;
                }

                cv::Vec3d p_future = backprojectPixel(
                    pred.pixel, frame.image.cols, frame.image.rows, pose.tvec[2], cam
                );
                if (unity) p_future = unityPivotPoint(p_future);
                BallisticSolution sol = solveBallistic(p_future, cfg.bullet_speed_mps);
                if (!sol.valid)
                {
                    break;
                }

                t_fly = sol.t_fly;
                res.future = pred;
                res.future_aim = sol;
                res.total_lead_s = lead;
                res.ballistic_valid = true;
                res.closed_loop = true;
            }
            if (res.closed_loop)
            {
                return res;
            }
        }
    }

    //无有效PnP时走2D手动提前量
    res.total_lead_s = cfg.dt_lead + infer_delay;
    res.future = predictor.predictAt(res.total_lead_s);
    res.closed_loop = false;
    res.ballistic_valid = false;
    return res;
}
