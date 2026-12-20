#pragma once

#include <opencv2/opencv.hpp>
#if __has_include(<opencv2/geometry.hpp>)
#include <opencv2/geometry.hpp>
#endif
#include <algorithm>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>
#include "yolos/yolos.hpp"
#include "robomini/aim.hpp"
#include "robomini/backtest.hpp"
#include "robomini/config.hpp"
#include "robomini/pose.hpp"
#include "robomini/predictor.hpp"
#include "robomini/vision.hpp"

//把YOLO检测结果按类别画框和标签
inline void drawRuneLabels(cv::Mat& canvas, const std::vector<yolos::det::Detection>& detections)
{
    for (const auto& det : detections)
    {
        cv::Scalar color(160, 160, 160);
        std::string tag = "inactive";
        if (det.classId == 1)
        {
            color = cv::Scalar(0, 255, 0);
            tag = "ACTIVE";
        }
        else if (det.classId == 2)
        {
            color = cv::Scalar(255, 180, 0);
            tag = "HIT";
        }

        cv::Rect box(det.box.x, det.box.y, det.box.width, det.box.height);
        cv::rectangle(canvas, box, color, 2);

        std::ostringstream lb;
        lb << tag << " " << std::fixed << std::setprecision(2) << det.conf;
        cv::putText(canvas, lb.str(), cv::Point(box.x, std::max(12, box.y - 4)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.42, color, 1);
    }
}

//画抠出来的4角点，位姿有效时再画3D坐标轴（红X、绿Y、蓝Z）
inline void drawPose(cv::Mat& canvas,
                     const PoseInfo& pose,
                     const CameraIntrinsics& cam,
                     double axis_len_m)
{
    if (pose.corners.size() == 4)
    {
        cv::Scalar edge_color = (pose.corner_quality == CornerQuality::CONTOUR)
            ? cv::Scalar(255, 0, 255)
            : cv::Scalar(180, 180, 180);
        for (int i = 0; i < 4; ++i)
        {
            cv::line(canvas, pose.corners[i], pose.corners[(i + 1) % 4], edge_color, 1);
        }
    }

    if (!pose.valid || !cam.valid)
    {
        return;
    }

    float L = static_cast<float>(axis_len_m);
    std::vector<cv::Point3f> axis3d = {
        {0.0f, 0.0f, 0.0f},
        {L,    0.0f, 0.0f},
        {0.0f, L,    0.0f},
        {0.0f, 0.0f, L   }
    };
    std::vector<cv::Point2f> proj;
    cv::projectPoints(axis3d, pose.rvec, pose.tvec, cam.K, cam.D, proj);

    cv::Point2f o = cam.fromCalibPixel(proj[0], canvas.cols, canvas.rows);
    cv::Point2f x = cam.fromCalibPixel(proj[1], canvas.cols, canvas.rows);
    cv::Point2f y = cam.fromCalibPixel(proj[2], canvas.cols, canvas.rows);
    cv::Point2f z = cam.fromCalibPixel(proj[3], canvas.cols, canvas.rows);

    cv::line(canvas, o, x, cv::Scalar(0, 0, 255), 2);
    cv::line(canvas, o, y, cv::Scalar(0, 255, 0), 2);
    cv::line(canvas, o, z, cv::Scalar(255, 0, 0), 2);
}

//画绿点(观测)、黄点(滤波当前)、红点红框(未来预测)和连线
inline void drawPrediction(cv::Mat& canvas,
                           const Observation& obs,
                           const AimResult& aim,
                           int box_w,
                           int box_h)
{
    if (obs.valid)
    {
        cv::circle(canvas, obs.center, 4, cv::Scalar(0, 255, 0), -1);
    }
    if (aim.cur_filt.valid)
    {
        cv::circle(canvas, aim.cur_filt.pixel, 3, cv::Scalar(0, 255, 255), -1);
    }
    if (aim.future.valid)
    {
        cv::circle(canvas, aim.future.pixel, 4, cv::Scalar(0, 0, 255), -1);
        cv::Rect pred_rect(
            cvRound(aim.future.pixel.x - box_w * 0.5f),
            cvRound(aim.future.pixel.y - box_h * 0.5f),
            box_w,
            box_h
        );
        cv::rectangle(canvas, pred_rect, cv::Scalar(0, 0, 255), 2);
        if (obs.valid)
        {
            cv::line(canvas, obs.center, aim.future.pixel, cv::Scalar(255, 0, 0), 1);
        }
    }
}

//在10帧前预测的位置画黄色十字，方便肉眼对比和绿点差多少
inline void drawBacktestMarker(cv::Mat& canvas, const BacktestStats& bt)
{
    if (!bt.has_due_pt)
    {
        return;
    }
    cv::drawMarker(canvas,
                   cv::Point(cvRound(bt.due_pred_pt.x), cvRound(bt.due_pred_pt.y)),
                   cv::Scalar(0, 255, 255), cv::MARKER_CROSS, 12, 2);
}

//画左上角三行状态文字：模式/转速、3D弹道读数、10帧回测误差
inline void drawHud(cv::Mat& canvas,
                    const Config& cfg,
                    const FrameInfo& frame,
                    const RunePredictor& predictor,
                    const PoseInfo& pose,
                    const CameraIntrinsics& cam,
                    const AimResult& aim,
                    const BacktestStats& bt,
                    const double* yaw = nullptr, const double* pitch = nullptr)
{
    // 仿真原图宽 1280，浅色背景上给原来的状态文字加细描边。
    const bool gimbal = yaw && pitch;
    auto line = [&](const std::string& str, int row, double size, cv::Scalar color) {
        cv::Point origin(8, row * (gimbal ? 26 : 20));
        if (gimbal)
        {
            size = 0.60;
            cv::putText(canvas, str, origin, cv::FONT_HERSHEY_SIMPLEX, size, cv::Scalar::all(0), 3, cv::LINE_AA);
        }
        cv::putText(canvas, str, origin, cv::FONT_HERSHEY_SIMPLEX, size, color, 1, gimbal ? cv::LINE_AA : cv::LINE_8);
    };
    std::ostringstream h1;
    h1 << std::fixed << std::setprecision(2)
       << (predictor.automatic ? "AUTO " : "") << runeModeName(predictor.mode)
       << " | " << (aim.future.using_orbit
            ? (predictor.orbit.mode == OrbitMode::ELLIPSE ? "ELLIPSE" : "CIRCLE")
            : "2D")
       << " | " << (aim.closed_loop ? "3D-Lead:" : "2D-Lead:") << aim.total_lead_s << "s"
       << " | w:" << predictor.currentOmega();
    if (predictor.mode == RuneMode::VAR_VEL)
    {
        h1 << " a:" << predictor.currentAlpha();
    }
    h1 << " | infer:" << std::setprecision(1) << (frame.dt_infer * 1000.0) << "ms";
    line(h1.str(), 1, 0.45, cv::Scalar(0, 255, 255));

    std::ostringstream h2;
    cv::Scalar h2_color(0, 255, 0);
    if (aim.ballistic_valid)
    {
        h2 << std::fixed << std::setprecision(2)
           << (cam.is_approx ? "[APPROX] " : "")
           << (gimbal ? "PnP Z:" : "FUT Z:") << (pose.valid ? cv::format("%.2fm", pose.tvec[2]) : "--")
           << " | Yaw:" << aim.future_aim.yaw_deg << "deg"
           << " | Pitch(g/b):" << aim.future_aim.geo_pitch_deg
           << "/" << aim.future_aim.bal_pitch_deg << "deg"
           << " | t_fly:" << aim.future_aim.t_fly << "s";
    }
    else if (!cam.valid)
    {
        h2 << "Pose: NO CALIB (2D demo; put camera_calib.yaml or enable approx)";
        h2_color = cv::Scalar(0, 200, 255);
    }
    else if (pose.corner_quality == CornerQuality::BOX_FALLBACK)
    {
        h2 << "Pose: BOX_FALLBACK (depth skipped to avoid 45deg error)";
        h2_color = cv::Scalar(0, 200, 255);
    }
    else
    {
        h2 << "Pose: waiting target...";
        h2_color = cv::Scalar(180, 180, 180);
    }
    line(h2.str(), 2, 0.44, h2_color);
    if (gimbal && aim.ballistic_valid)
    {
        line(cv::format("dYaw:%+.2fdeg | dPitch:%+.2fdeg", aim.future_aim.yaw_deg - *yaw*180/CV_PI,
                        aim.future_aim.bal_pitch_deg - *pitch*180/CV_PI), 3, 0.44, cv::Scalar(255, 255, 0));
    }

    if (bt.count > 0)
    {
        std::ostringstream h3;
        h3 << std::fixed << std::setprecision(1)
           << "BT" << cfg.backtest_frames
           << " n:" << bt.count
           << " | last:" << bt.last_err
           << " | mean:" << bt.mean_err
           << " | med:" << bt.median_err
           << " | p90:" << bt.p90_err << "px";
        cv::putText(canvas, h3.str(), cv::Point(8, 60),
                    cv::FONT_HERSHEY_SIMPLEX, 0.44, cv::Scalar(255, 255, 0), 1);
    }
}
