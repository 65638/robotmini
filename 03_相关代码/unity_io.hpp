#pragma once
#include <fstream>
#include <iomanip>
#include <iostream>
#include "robomini/aim.hpp"

// 固定高台相机。输入只有图片和仿真云台当前角度、余球数，时间步为 40 ms。
struct UnityIO
{
    std::ofstream canvasFile;
    double yaw=0, pitch=0;
    int ammo=0, stable=0, trackId=-1, releaseFrame=-100;
    int pendingFrame=0;
    double pendingYaw=0, pendingPitch=0;

    bool read(FrameInfo &frame, const Config &cfg)
    {
        std::string path;
        if (!(std::cin >> path >> yaw >> pitch >> ammo)) return false;
        frame.raw=cv::imread(path);
        CV_Assert(frame.raw.size()==cv::Size(1280,720));
        frame.dt_step=0.04;
        ++frame.id;
        cv::resize(frame.raw,frame.image,cv::Size(cfg.max_width, cfg.max_width*9/16));
        return true;
    }

    void issue(const FrameInfo& f, const cv::Mat& canvas, const Observation& obs,
               const PoseInfo& pose, const RunePredictor& predictor, const AimResult& aim,
               const Config& cfg)
    {
        CV_Assert(canvas.isContinuous() && canvas.type()==CV_8UC3 && canvas.size()==cv::Size(640,360));
        canvasFile.write(reinterpret_cast<const char*>(canvas.data),canvas.total()*canvas.elemSize());
        CV_Assert(canvasFile.good());

        // Unity 的偏航向右为正，HUD 和原程序向左为正。俯仰均为抬头正。
        const bool dynamic=cfg.rune_mode!=RuneMode::STATIC;
        const bool valid=obs.valid && pose.valid && aim.ballistic_valid &&
            aim.future.valid && !predictor.isSwitchPending() &&
            (!dynamic || aim.future.using_orbit) && std::isfinite(aim.future_aim.yaw_deg) &&
            std::isfinite(aim.future_aim.bal_pitch_deg);
        const double y=-aim.future_aim.yaw_deg;
        const double p=aim.future_aim.bal_pitch_deg;
        if (!valid || trackId!=aim.future.target_id) stable=0;
        trackId=aim.future.target_id;
        if (valid) ++stable;

        // 上一帧下发了同一个 AimResult 的角度。若本帧云台尚未到位或丢靶则放弃。
        const bool fire=pendingFrame==f.id-1 && pendingFrame>0 && valid && stable>=2 &&
            ammo>0 && std::abs(yaw-pendingYaw)<0.001 && std::abs(pitch-pendingPitch)<0.001;
        const int source=fire ? pendingFrame : 0;
        pendingFrame=0;
        if (fire) releaseFrame=f.id;
        const bool move=valid && f.id-releaseFrame>=7;
        const bool arm=move && ammo>0 && stable>=(dynamic ? 13 : 6) &&
            f.id-releaseFrame>=23 && f.id>=24 &&
            std::abs(y-yaw)<2.0 && std::abs(p-pitch)<2.0;
        if (arm) {
            pendingFrame=f.id;
            pendingYaw=y;
            pendingPitch=p;
        }
        std::cout << std::setprecision(12) << "LIVE " << f.id << ' ' << move << ' ' << y << ' ' << p
             << ' ' << arm << ' ' << fire << ' ' << source << ' ' << cfg.bullet_speed_mps
             << ' ' << obs.valid << ' ' << obs.confidence << ' ' << obs.center.x << ' ' << obs.center.y
             << ' ' << pose.valid << ' ' << pose.tvec[0] << ' ' << pose.tvec[1] << ' ' << pose.tvec[2]
             << ' ' << pose.rvec[0] << ' ' << pose.rvec[1] << ' ' << pose.rvec[2]
             << ' ' << pose.reproj_error_px << ' ' << aim.future.valid << ' ' << aim.future.pixel.x
             << ' ' << aim.future.pixel.y << ' ' << aim.future.using_orbit << ' ' << aim.future_aim.yaw_deg
             << ' ' << aim.future_aim.bal_pitch_deg << ' ' << aim.total_lead_s << ' ' << predictor.currentOmega()
             << ' ' << predictor.currentAlpha() << ' ' << f.dt_infer << std::endl;
    }
};
