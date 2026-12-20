#pragma once //防止报错"包含了多次头文件"

#include <string>

//选输入模式，支持视频输入和直接调用摄像头
enum class InputMode
{
    VIDEO,
    CAMERA
};

//选轨道模式：拟合为圆形或者椭圆
enum class OrbitMode
{
    CIRCLE,
    ELLIPSE
};

//选能量机关转动模式：静止，匀速，变速，或者用于调试的仅检测模式
enum class RuneMode
{
    DETECT_ONLY = 0,
    STATIC      = 1,
    CONST_VEL   = 2,
    VAR_VEL     = 3,
    AUTO        = 4
};

//返回运行模式的字符串，用于画面左上角显示
inline std::string runeModeName(RuneMode m)
{
    switch (m)
    {
        case RuneMode::AUTO:        return "AUTO";
        case RuneMode::DETECT_ONLY: return "0:DETECT";
        case RuneMode::STATIC:      return "1:STATIC";
        case RuneMode::CONST_VEL:   return "2:SMALL_CV";
        case RuneMode::VAR_VEL:     return "3:BIG_CA";
    }
    return "UNKNOWN";
}

//配置项以及默认值
struct Config
{
    //输入源
    InputMode input_mode = InputMode::VIDEO;
    int camera_index = 0;

    //一些使用的文件的路径（部署时按实际路径修改）
    std::string model_path = "models/best.onnx";
    std::string classes_path = "classes.txt";
    std::string video_path = "videos/demo.mp4";
    //使用显卡推理
    bool use_gpu = true;

    //画面等比缩放后的最大宽度，以及待打靶块的类别id
    int max_width = 640;
    int active_class_id = 1;
    //YOLO画框的最低置信度，以及送进预测器的最低置信度
    float det_conf_thresh = 0.8f;
    float min_active_conf = 0.9f;

    //默认运动模式与轨道形状
    RuneMode rune_mode = RuneMode::CONST_VEL;
    OrbitMode orbit_mode = OrbitMode::ELLIPSE;
    //无PnP测距时手动往前预测的时间（秒）
    double dt_lead = 0.30;
    //最多丢帧，超过这个帧数则认定目标丢失，然后重置滤波器
    int max_lost_frames = 15;
    //2D冷启动时的最大跳动像素，超过则重置滤波器
    double jump_thresh_px = 45.0;
    //单帧角度突变阈值（弧度），超过就进入切叶待确认
    double switch_angle_thresh = 0.55;
    //确认切扇叶所需的连续帧数，防止单帧误检干扰
    int switch_confirm_frames = 2;
    //最大角速度限幅（匀速模式，超过就夹紧不重置）
    double max_omega_cv = 3.5;
    //最大角速度限幅（变速模式）
    double max_omega_ca = 4.0;
    //最大角加速度限幅（变速模式）
    double max_alpha_ca = 5.0;
    //用来检测效果的，把10帧前的预测结果和实际结果对比，算误差
    int backtest_frames = 10;

    //相机内参标定文件，以及yaml里没写宽高时的默认标定分辨率
    std::string calib_yaml = "camera_calib.yaml";
    int default_calib_w = 1440;
    int default_calib_h = 1080;
    //没有标定文件时，是否允许用近似内参先演示3D效果
    bool allow_approx_intrinsics = true;
    //目标的实际大小（米，需按实物核对）
    double target_w_m = 0.16;
    double target_h_m = 0.16;
    //弹丸速度，还没实测
    double bullet_speed_mps = 12.0;
    //除子弹飞行时间外的额外系统延迟（发弹/通信/机械延迟）
    double system_delay_s = 0.08;
};
