#pragma once

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <chrono>
#include <vector>
#include "yolos/yolos.hpp"
#include "robomini/config.hpp"

//打包这一帧的画面、帧号和时间间隔，方便传给各个模块
struct FrameInfo
{
    int id = 0;
    double dt_step = 0.0;  //两帧之间的时间间隔（秒）
    double dt_infer = 0.0; //YOLO推理耗时（秒）
    cv::Mat raw;           //原始画面
    cv::Mat image;         //缩放后的画面（保持干净，不直接往上画框）
};

//相机模式下用来算真实帧间时间的秒表
struct FrameTimer
{
    bool has_last = false;
    std::chrono::steady_clock::time_point last_time{};

    //暂停后恢复时调用，避免把暂停的时间算进dt里
    void reset()
    {
        has_last = false;
    }

    double tick(double fallback_dt)
    {
        auto now = std::chrono::steady_clock::now();
        double dt = fallback_dt; //第一帧没有上一帧，先用兜底值
        if (has_last)
        {
            dt = std::chrono::duration<double>(now - last_time).count();
            dt = std::max(0.001, std::min(0.2, dt)); //夹在0.001s~0.2s之间，防止卡顿算飞
        }
        last_time = now;
        has_last = true;
        return dt;
    }
};

//挑出来的待激活靶块信息（直接拷值，不存指向detections的指针）
struct Observation
{
    bool valid = false;
    cv::Point2f center{};
    cv::Rect box{};
    float confidence = 0.0f;
};

//打开视频或摄像头，并顺便算出视频模式的固定帧间隔
inline bool openInput(cv::VideoCapture& cap, const Config& cfg, double& out_video_dt_step)
{
    if (cfg.input_mode == InputMode::CAMERA)
    {
        cap.open(cfg.camera_index);
    }
    else
    {
        cap.open(cfg.video_path);
    }

    if (!cap.isOpened())
    {
        return false;
    }

    double fps = cap.get(cv::CAP_PROP_FPS);
    out_video_dt_step = (fps > 1.0) ? (1.0 / fps) : (1.0 / 30.0);
    return true;
}

//读取一帧、更新计时，并按原比例缩放到max_width以内
inline bool readFrame(cv::VideoCapture& cap, FrameInfo& frame,
                      FrameTimer& timer, double video_dt_step, const Config& cfg)
{
    cap >> frame.raw;
    if (frame.raw.empty())
    {
        return false;
    }

    frame.id++;
    if (cfg.input_mode == InputMode::CAMERA)
    {
        frame.dt_step = timer.tick(video_dt_step);
    }
    else
    {
        frame.dt_step = video_dt_step;
    }

    if (frame.raw.cols > cfg.max_width)
    {
        double scale = static_cast<double>(cfg.max_width) / frame.raw.cols;
        cv::resize(frame.raw, frame.image, cv::Size(), scale, scale);
    }
    else
    {
        frame.image = frame.raw.clone();
    }

    return true;
}

//从所有检测框里挑出置信度最高的待激活靶块
inline Observation selectActive(const std::vector<yolos::det::Detection>& detections,
                                int active_class_id = 1,
                                float min_conf = 0.0f)
{
    Observation obs;
    float best_conf = min_conf;

    for (const auto& det : detections)
    {
        if (det.classId == active_class_id && det.conf > best_conf)
        {
            best_conf = det.conf;
            obs.valid = true;
            obs.confidence = det.conf;
            obs.box = cv::Rect(det.box.x, det.box.y, det.box.width, det.box.height);
            obs.center = cv::Point2f(
                det.box.x + det.box.width * 0.5f,
                det.box.y + det.box.height * 0.5f
            );
        }
    }

    return obs;
}
