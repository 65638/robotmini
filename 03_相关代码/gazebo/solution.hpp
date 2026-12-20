#pragma once
#include "robomini/aim.hpp"

// 坐标沿用 OpenCV 的右、下、前。变换到 yaw=pitch=0 时的云台转轴。
struct Mount
{
    cv::Matx33d R;
    cv::Vec3d camera{0, -0.075, 0.036};
    Mount(double yaw, double pitch)
    {
        double c = std::cos(yaw), s = std::sin(yaw);
        double a = std::cos(pitch), b = std::sin(pitch);
        R = cv::Matx33d(c, -s*b, -s*a, 0, a, -b, s, c*b, c*a);
    }
    cv::Vec3d pivot(cv::Vec3d point) const { return R * (point + camera); }
    cv::Point2f project(cv::Vec3d point, const CameraIntrinsics& cam) const
    {
        auto p = R.t() * point - camera;
        return {float(cam.K.at<double>(0,0)*p[0]/p[2] + cam.K.at<double>(0,2)),
                float(cam.K.at<double>(1,1)*p[1]/p[2] + cam.K.at<double>(1,2))};
    }
};

// 四灯条落在同一个竖直面。用当前 PnP 定平面，再把未来像素射线与它相交。
struct TargetPlane
{
    Mount mount;
    double forward;
    TargetPlane(Mount view, const PoseInfo& pose) : mount(view), forward(view.pivot(pose.tvec)[2]) {}
    cv::Vec3d point(cv::Point2f px, const CameraIntrinsics& cam) const
    {
        auto ray = mount.R * backprojectPixel(px, cam.calib_w, cam.calib_h, 1, cam);
        auto origin = mount.R * mount.camera;
        return origin + ray * ((forward - origin[2]) / ray[2]);
    }
};

inline BallisticSolution fromPivot(cv::Vec3d target, double speed)
{
    // 乒乓球半径 20 mm，球心出发点在转轴前 95 + 25 mm，随俯仰旋转。
    target[2] -= 0.020;
    auto sol = solveBallistic(target, speed);
    for (int i = 0; i < 3 && sol.valid; ++i)
    {
        Mount muzzle(sol.yaw_deg * CV_PI/180, sol.bal_pitch_deg * CV_PI/180);
        sol = solveBallistic(target - muzzle.R * cv::Vec3d(0, 0, 0.120), speed);
    }
    return sol;
}

inline AimResult forecastGazebo(const RunePredictor& predictor, const PoseInfo& pose,
                                const CameraIntrinsics& cam, const Config& cfg, Mount view)
{
    AimResult aim;
    if (!pose.valid || predictor.isSwitchPending()) return aim;
    TargetPlane plane(view, pose);
    aim.cur_filt = predictor.predictAt(0);
    aim.current_aim = fromPivot(view.pivot(pose.tvec), cfg.bullet_speed_mps);
    double flight = aim.current_aim.t_fly;
    for (int i = 0; i < 3; ++i)
    {
        aim.total_lead_s = cfg.system_delay_s + flight;
        aim.future = predictor.predictAt(aim.total_lead_s);
        if (!aim.future.valid) return aim;
        aim.future_aim = fromPivot(plane.point(aim.future.pixel, cam), cfg.bullet_speed_mps);
        if (!aim.future_aim.valid) return aim;
        flight = aim.future_aim.t_fly;
    }
    aim.ballistic_valid = aim.closed_loop = true;
    return aim;
}
