#include <opencv2/opencv.hpp>
#include <iostream>
#include <chrono>
#include <algorithm>

#include "yolos/yolos.hpp"
#include "robomini/config.hpp"
#include "robomini/vision.hpp"
#include "robomini/predictor.hpp"
#include "robomini/pose.hpp"
#include "robomini/aim.hpp"
#include "robomini/backtest.hpp"
#include "robomini/view.hpp"
#include "unity_legacy/unity_io.hpp"

using namespace cv;
using namespace std;

int main(int argc, char** argv)
{
    //一些初始化操作
    Config cfg;
    const bool live = argc==5 && string(argv[1])=="--unity";
#ifdef ROBOMINI_SIM_ONLY
    if (!live) return 2;
#endif
    UnityIO unity;
    if (live) {
        cfg.rune_mode=RuneMode(stoi(argv[2]));
        cfg.calib_yaml="K1280.yaml";
        cfg.model_path=argv[4];
        cfg.classes_path="classes.txt";
        cfg.target_w_m=cfg.target_h_m=0.067175144;  // 四根灯条的中心构成的正方形
        cfg.system_delay_s=0.045;
        unity.canvasFile.open(argv[3],ios::binary);
        CV_Assert(unity.canvasFile.is_open());
    }

    yolos::det::YOLODetector detector(cfg.model_path, cfg.classes_path, cfg.use_gpu);

    VideoCapture cap;
    double video_dt_step = 1.0 / 30.0;
    if (!live && !openInput(cap, cfg, video_dt_step))
    {
        cout << "Failed to open input!" << endl;
        return -1;
    }

    CameraIntrinsics cam;
    if (!cam.loadFromYaml(cfg.calib_yaml, cfg.default_calib_w, cfg.default_calib_h))
    {
        cout << "[INFO] " << cfg.calib_yaml << " not found -> running 2D demo"
             << (cfg.allow_approx_intrinsics ? " with APPROX intrinsics." : " (pose disabled).")
             << endl;
    }

    RunePredictor predictor;
    predictor.configure(cfg);
    if (live) {
        predictor.kf_angle_ca.set_noise(1e-6, 3e-4, 2.0, 4e-5);
        predictor.kf_angle_cv.set_noise(1e-6, 1e-3, 4e-5);
    }

    Backtester backtester;
    backtester.configure(cfg.backtest_frames);

    FrameInfo frame;
    FrameTimer timer;
    bool paused = false;

    //开始主循环
    while (live ? unity.read(frame,cfg) : readFrame(cap, frame, timer, video_dt_step, cfg))
    {
        //没有标定yaml且允许近似内参时，拿第一帧原图分辨率初始化一次
        if (!cam.valid && cfg.allow_approx_intrinsics)
        {
            cam.initApprox(frame.raw.cols, frame.raw.rows);
        }

        //1. YOLO推理并挑出置信度最高的待激活靶块
        auto t0 = std::chrono::steady_clock::now();
        auto detections = detector.detect(frame.image, cfg.det_conf_thresh);
        auto t1 = std::chrono::steady_clock::now();
        frame.dt_infer = std::chrono::duration<double>(t1 - t0).count();

        Observation obs = selectActive(detections, cfg.active_class_id, cfg.min_active_conf);

        //2. 推进轨道拟合和滤波器状态（每帧只调一次）
        if (live && predictor.mode!=RuneMode::STATIC && detections.size()==5) {
            // 五个靶共轨。用图中同一帧的五个框帮助初始拟合，角速度仍只跟踪待激活靶。
            for (const auto& d : detections)
                predictor.orbit.addPoint({d.box.x+d.box.width*0.5f,d.box.y+d.box.height*0.5f},frame.id);
        }
        predictor.step(obs, frame.id, frame.dt_step, frame.image.cols, frame.image.rows);

        //3. 在干净图frame.image上抠4角点并解算当前3D位姿
        PoseInfo pose;
        if (live) {
            Observation full=obs;
            full.box=Rect(2*obs.box.x,2*obs.box.y,2*obs.box.width,2*obs.box.height);
            pose=estimatePose(frame.raw,full,cam,cfg);
            for (auto& corner:pose.corners) corner*=0.5f;
        } else pose=estimatePose(frame.image, obs, cam, cfg);

        //4. 结合t_fly迭代闭环预测未来位置，算最终枪口Yaw/Pitch
        AimResult aim = forecastAim(predictor, pose, cam, frame, cfg, live);

        //5. 视频模式下跑10帧离线回测，统计像素误差
        if (cfg.input_mode == InputMode::VIDEO)
        {
            backtester.step(frame.id, frame.dt_step, obs, predictor);
        }

        //6. 画到副本canvas上显示
        cv::Mat canvas = frame.image.clone();
        drawRuneLabels(canvas, detections);
        drawPose(canvas, pose, cam, cfg.target_w_m * 0.8);

        if (predictor.mode == RuneMode::CONST_VEL || predictor.mode == RuneMode::VAR_VEL)
        {
            predictor.orbit.draw(canvas);
        }
        if (predictor.mode != RuneMode::DETECT_ONLY)
        {
            drawPrediction(canvas, obs, aim, predictor.last_box_w, predictor.last_box_h);
        }
        drawBacktestMarker(canvas, backtester.stats);
        drawHud(canvas, cfg, frame, predictor, pose, cam, aim, backtester.stats);

        if (live) {
            unity.issue(frame,canvas,obs,pose,predictor,aim,cfg);
            continue;
        }
#ifndef ROBOMINI_SIM_ONLY
        cv::imshow("ROBOMINI AutoAim (Clean Rewrite)", canvas);

        //键盘控制：0~3切模式，e切圆/椭圆，+/-改延迟，z清零，r重置，空格暂停，q退出
        int wait_ms = paused ? 0 : (cfg.input_mode == InputMode::CAMERA ? 1 : 30);
        int key = cv::waitKey(wait_ms);
        if (key == 'q' || key == 27) break;
        else if (key == ' ')
        {
            paused = !paused;
            if (!paused) timer.reset();
        }
        else if (key == '0') { predictor.setMode(RuneMode::DETECT_ONLY); backtester.reset(); }
        else if (key == '1') { predictor.setMode(RuneMode::STATIC);      backtester.reset(); }
        else if (key == '2') { predictor.setMode(RuneMode::CONST_VEL);   backtester.reset(); }
        else if (key == '3') { predictor.setMode(RuneMode::VAR_VEL);     backtester.reset(); }
        else if (key == 'e') { predictor.toggleOrbitMode();              backtester.reset(); }
        else if (key == '+' || key == '=')
        {
            if (aim.closed_loop) cfg.system_delay_s = std::min(0.8, cfg.system_delay_s + 0.02);
            else                 cfg.dt_lead        = std::min(1.5, cfg.dt_lead + 0.02);
        }
        else if (key == '-')
        {
            if (aim.closed_loop) cfg.system_delay_s = std::max(0.0, cfg.system_delay_s - 0.02);
            else                 cfg.dt_lead        = std::max(0.0, cfg.dt_lead - 0.02);
        }
        else if (key == 'z')
        {
            if (aim.closed_loop) cfg.system_delay_s = 0.0;
            else                 cfg.dt_lead        = 0.0;
        }
        else if (key == 'r') { predictor.resetAll(); backtester.reset(); }
#endif
    }

    return 0;
}
