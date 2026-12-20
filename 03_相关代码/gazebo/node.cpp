#include <rclcpp/rclcpp.hpp>
#include <robomini_interfaces/msg/gimbal_to_vision.hpp>
#include <robomini_interfaces/msg/vision_to_gimbal.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include "robomini/aim.hpp"
#include "solution.hpp"
#include "robomini/view.hpp"
#include <fstream>
#include <iomanip>

using Feedback = robomini_interfaces::msg::GimbalToVision;
using Command = robomini_interfaces::msg::VisionToGimbal;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
constexpr double rad = CV_PI / 180;
constexpr double homePitch = 0.18;
constexpr double turnTime = 0.34;

class Vision : public rclcpp::Node
{
    Config cfg;
    RunePredictor predictor;
    CameraIntrinsics cam;
    yolos::det::YOLODetector detector;
    rclcpp::Subscription<Info>::SharedPtr intrinsics;
    rclcpp::Subscription<Feedback>::SharedPtr feedback;
    rclcpp::Subscription<Image>::SharedPtr frames;
    rclcpp::Publisher<Command>::SharedPtr controls;
    double yaw = 0, pitch = 0, start = -1, last = 0, lockTime = 0, returnTime = 0;
    bool haveAngles = false;
    int frame = 0, shots = 0;
    enum Phase { RETURN, TRACK, TURN, HOLD } phase = RETURN;
    AimResult aim;
    Mount observed{0,0};
    PoseInfo lockedPose;
    std::ofstream log;
    bool showWindow;

public:
    Vision(const std::string& weights, const std::string& labels, bool show) :
        Node("rune_vision"), detector(weights, labels, false), log("commands.csv"), showWindow(show)
    {
        if (!log) throw std::runtime_error("Cannot open commands.csv");

        cfg.rune_mode = RuneMode::AUTO;
        cfg.orbit_mode = OrbitMode::CIRCLE;
        cfg.target_w_m = cfg.target_h_m = std::sqrt(2.0) * 0.0475;
        cfg.system_delay_s = turnTime + 0.025;
        predictor.configure(cfg);
        predictor.orbit.min_samples = 5;
        predictor.kf_angle_cv.set_noise(1e-6, 1e-3, 4e-5);
        predictor.kf_angle_ca.set_noise(1e-6, 3e-4, 2.0, 4e-5);
        log << "shot,time_s,model,Z_m,reproj_px,yaw_deg,pitch_deg,dyaw_deg,dpitch_deg,t_fly_s,lead_s,omega,alpha,turn_s\n";
        auto qos = rclcpp::SensorDataQoS().keep_last(1);
        controls = create_publisher<Command>("/vision_to_gimbal", 1);
        intrinsics = create_subscription<Info>("/camera/camera_info", qos, [this](Info::ConstSharedPtr m) {
            if (cam.valid || m->k[0] <= 0 || m->k[4] <= 0) return;
            cam.K = cv::Mat(3,3,CV_64F);
            std::copy(m->k.begin(), m->k.end(), cam.K.ptr<double>());
            cam.D = cv::Mat(m->d, true);
            cam.calib_w = m->width;
            cam.calib_h = m->height;
            cam.valid = true;
        });
        feedback = create_subscription<Feedback>("/gimbal_to_vision", qos, [this](Feedback::ConstSharedPtr m) {
            yaw = m->yaw;
            pitch = m->pitch;
            haveAngles = true;
        });
        frames = create_subscription<Image>("/camera/image_raw", qos, [this](Image::ConstSharedPtr m) { process(*m); });
    }

private:
    void process(const Image& m)
    {
        if (!haveAngles || !cam.valid || m.width != unsigned(cam.calib_w) || m.height != unsigned(cam.calib_h)) return;
        if (m.encoding != "rgb8" && m.encoding != "bgr8") return;
        double stamp = rclcpp::Time(m.header.stamp).seconds();
        if (start < 0) start = stamp;
        double t = stamp - start;
        double dt = t - last;
        last = t;
        cv::Mat raw(m.height, m.width, CV_8UC3, const_cast<uint8_t*>(m.data.data()), m.step), image;
        if (m.encoding == "rgb8") cv::cvtColor(raw, image, cv::COLOR_RGB2BGR);
        else image = raw.clone();
        FrameInfo timing;
        auto before = std::chrono::steady_clock::now();
        auto detections = detector.detect(image, 0.55f);
        timing.dt_infer = std::chrono::duration<double>(std::chrono::steady_clock::now()-before).count();
        auto obs = selectActive(detections, 1, 0.70f);
        auto pose = estimatePose(image, obs, cam, cfg);
        obs.valid = pose.valid;
        if (obs.valid)
        {
            obs.center = {};
            for (auto p : pose.corners) obs.center += 0.25f * p;
        }
        ++frame;
        Command cmd;
        cmd.mode = 1;
        cmd.pitch = homePitch;
        if (phase == RETURN && t - returnTime > 0.40 && std::hypot(yaw, pitch-homePitch) < 0.006)
        {
            phase = TRACK;
            predictor.resetAll();
        }
        if (phase == TRACK)
        {
            if (detections.size() == 5)
                for (const auto& d : detections)
                    predictor.orbit.addPoint({d.box.x + 0.5f*d.box.width, d.box.y + 0.5f*d.box.height}, frame);
            predictor.step(obs, frame, dt, image.cols, image.rows);
            observed = Mount(yaw, pitch);
            lockedPose = pose;
            aim = forecastGazebo(predictor, pose, cam, cfg, observed);
            bool stationary = predictor.mode == RuneMode::STATIC;
            if (aim.closed_loop && predictor.stableSeconds() > (stationary ? 0.52 : 0.78) &&
                (stationary || (aim.future.using_orbit && std::abs(predictor.currentOmega()) > 0.12)))
            {
                lockTime = t;
                phase = TURN;
            }
        }
        if (phase == TURN || phase == HOLD)
        {
            const auto& a = aim.future_aim;
            cmd.yaw = a.yaw_deg * rad;
            cmd.pitch = a.bal_pitch_deg * rad;
            if (phase == TURN && t - lockTime >= turnTime)
            {
                double residual = std::hypot(cmd.yaw-yaw, cmd.pitch-pitch);
                if (residual < 0.022 && t-lockTime < turnTime+0.09)
                {
                    cmd.mode = 2;
                    phase = HOLD;
                    ++shots;
                    log << std::fixed << std::setprecision(5) << shots << ',' << t << ','
                        << runeModeName(predictor.mode).substr(2) << ',' << lockedPose.tvec[2] << ','
                        << lockedPose.reproj_error_px << ',' << a.yaw_deg << ',' << a.bal_pitch_deg << ','
                        << (cmd.yaw-yaw)/rad << ',' << (cmd.pitch-pitch)/rad << ',' << a.t_fly << ','
                        << aim.total_lead_s << ',' << predictor.currentOmega() << ',' << predictor.currentAlpha()
                        << ',' << t-lockTime << std::endl;
                }
                else { phase = RETURN; returnTime = t; }
            }
            if (phase == HOLD && t-lockTime > turnTime + 0.27) { phase = RETURN; returnTime = t; }
        }
        controls->publish(cmd);
        if (showWindow)
        {
            cv::Mat canvas = image.clone();
            drawRuneLabels(canvas, detections);
            drawPose(canvas, pose, cam, cfg.target_w_m * 0.8);
            AimResult display = phase == RETURN ? AimResult{} : aim;
            if (phase == TRACK) predictor.orbit.draw(canvas);
            if (display.closed_loop)
            {
                // 云台转动后，同一预测落点要投影回当前相机，角度仍取自下发用的 aim。
                TargetPlane plane(observed, lockedPose);
                Mount now(yaw, pitch);
                auto project = [&](cv::Point2f px) { return now.project(plane.point(px, cam), cam); };
                display.cur_filt.pixel = project(aim.cur_filt.pixel);
                display.future.pixel = project(aim.future.pixel);
                if (display.future.using_orbit)
                {
                    std::vector<cv::Point> arc;
                    for (int i = 0; i <= 24; ++i)
                        arc.push_back(project(predictor.predictAt(aim.total_lead_s * i / 24).pixel));
                    cv::polylines(canvas, arc, false, cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
                }
            }
            drawPrediction(canvas, obs, display, predictor.last_box_w, predictor.last_box_h);
            drawHud(canvas, cfg, timing, predictor, pose, cam, display, {}, &yaw, &pitch);
            cv::imshow("ROBOMINI AutoAim (Clean Rewrite)", canvas);
            int key = cv::waitKey(1);
            if (key == 'q' || key == 27) rclcpp::shutdown();
        }
        if (frame % 30 == 1 || cmd.mode == 2)
            std::cout << t << " phase=" << phase << " n=" << detections.size() << " pose=" << pose.valid
                      << " model=" << runeModeName(predictor.mode) << " w=" << predictor.currentOmega()
                      << " yaw=" << yaw << " pitch=" << pitch << " fired=" << shots << std::endl;
    }
};

int main(int argc, char** argv)
{
    if (argc < 3) { std::cerr << "Usage: rune_gazebo best.onnx classes.txt [--headless]\n"; return 2; }
    cv::setNumThreads(2);
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Vision>(argv[1], argv[2], argc < 4 || std::string(argv[3]) != "--headless"));
    rclcpp::shutdown();
}
