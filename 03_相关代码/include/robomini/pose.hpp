#pragma once

#include <opencv2/opencv.hpp>
#if __has_include(<opencv2/geometry.hpp>)
#include <opencv2/geometry.hpp>
#endif
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>
#include "robomini/config.hpp"
#include "robomini/vision.hpp"

//相机内参和畸变系数，以及显示图与标定分辨率之间的坐标换算
struct CameraIntrinsics
{
    bool valid = false;
    bool is_approx = false; //是否用了临时估算的近似内参
    cv::Mat K;              //3x3内参矩阵
    cv::Mat D;              //1x5畸变系数
    int calib_w = 0;
    int calib_h = 0;

    //从yaml读取内参，优先读yaml里的标定宽高，没有就用默认值
    bool loadFromYaml(const std::string& path, int default_w, int default_h)
    {
        valid = false;
        is_approx = false;

        cv::FileStorage fs(path, cv::FileStorage::READ);
        if (!fs.isOpened())
        {
            return false;
        }

        fs["camera_matrix"] >> K;
        fs["dist_coeffs"] >> D;
        if (K.empty() || K.rows != 3 || K.cols != 3)
        {
            return false;
        }
        K.convertTo(K, CV_64F);
        if (D.empty()) D = cv::Mat::zeros(1, 5, CV_64F);
        else           D.convertTo(D, CV_64F);

        int w = 0, h = 0;
        if (!fs["image_width"].empty())  fs["image_width"] >> w;
        else if (!fs["width"].empty())   fs["width"] >> w;
        if (!fs["image_height"].empty()) fs["image_height"] >> h;
        else if (!fs["height"].empty())  fs["height"] >> h;

        calib_w = (w > 0) ? w : default_w;
        calib_h = (h > 0) ? h : default_h;
        if (calib_w <= 0 || calib_h <= 0)
        {
            return false;
        }

        valid = true;
        return true;
    }

    //没标定文件时凑一套近似内参，只拿来调试看效果
    void initApprox(int w, int h)
    {
        calib_w = w;
        calib_h = h;
        double f = 1.2 * std::max(w, h);
        K = cv::Mat::zeros(3, 3, CV_64F);
        K.at<double>(0, 0) = f;
        K.at<double>(1, 1) = f;
        K.at<double>(0, 2) = w * 0.5;
        K.at<double>(1, 2) = h * 0.5;
        K.at<double>(2, 2) = 1.0;
        D = cv::Mat::zeros(1, 5, CV_64F);
        valid = true;
        is_approx = true;
    }

    //缩放图坐标 -> 标定图坐标
    cv::Point2f toCalibPixel(const cv::Point2f& pt, int cur_w, int cur_h) const
    {
        return cv::Point2f(
            pt.x * (static_cast<float>(calib_w) / static_cast<float>(cur_w)),
            pt.y * (static_cast<float>(calib_h) / static_cast<float>(cur_h))
        );
    }

    //标定图坐标 -> 缩放图坐标
    cv::Point2f fromCalibPixel(const cv::Point2f& pt, int cur_w, int cur_h) const
    {
        return cv::Point2f(
            pt.x * (static_cast<float>(cur_w) / static_cast<float>(calib_w)),
            pt.y * (static_cast<float>(cur_h) / static_cast<float>(calib_h))
        );
    }
};

//角点提取质量分级（外接框回退在45°时会明显算近距离，所以单独标出来）
enum class CornerQuality
{
    INVALID,      //无效
    BOX_FALLBACK, //抠轮廓失败，退回了YOLO矩形框（不拿来做PnP测距）
    CONTOUR       //抠出了真实灯条轮廓的4个角点
};

struct CornerResult
{
    CornerQuality quality = CornerQuality::INVALID;
    std::vector<cv::Point2f> corners;
};

//在干净原图的检测框里用红蓝通道差提取四根独立灯条的质心作为4角点
inline CornerResult extractTargetCorners(const cv::Mat& clean_image,
                                         const cv::Rect& box,
                                         double target_w_m,
                                         double target_h_m)
{
    CornerResult res;
    cv::Rect roi_rect = box & cv::Rect(0, 0, clean_image.cols, clean_image.rows);
    if (roi_rect.width < 6 || roi_rect.height < 6)
    {
        return res;
    }

    // 当前仿真中，四根独立灯条的质心组成一个正方形。
    std::vector<cv::Mat> rgb;
    cv::split(clean_image(roi_rect),rgb);
    // 取独立发光区的质心。饱和相减，白色球和灰色支架不会进掩膜。
    cv::Mat blue, red;
    cv::subtract(rgb[0], cv::max(rgb[1], rgb[2]), blue);
    cv::subtract(rgb[2], cv::max(rgb[1], rgb[0]), red);
    cv::Mat mask = (blue > 46) | (red > 46);
    cv::Mat labels, stats, centers;
    int n = cv::connectedComponentsWithStats(mask,labels,stats,centers);
    std::vector<cv::Point2f> pts;
    for (int i = 1; i < n; ++i)
    {
        double fraction = double(stats.at<int>(i,cv::CC_STAT_AREA))/roi_rect.area();
        if (fraction > 0.006 && fraction < 0.05)
            pts.emplace_back(float(centers.at<double>(i,0)+roi_rect.x),
                             float(centers.at<double>(i,1)+roi_rect.y));
    }
    if (pts.size()!=4) return res;
    res.quality=CornerQuality::CONTOUR;

    //按极角顺时针排好序，避免4点交叉
    cv::Point2f center(0.0f, 0.0f);
    for (const auto& p : pts) center += p;
    center *= 0.25f;

    std::sort(pts.begin(), pts.end(), [&center](const cv::Point2f& a, const cv::Point2f& b) {
        return std::atan2(a.y - center.y, a.x - center.x) < std::atan2(b.y - center.y, b.x - center.x);
    });

    //非正方形靶块时，保证0-1边和target_w对应，1-2边和target_h对应
    if (std::abs(target_w_m - target_h_m) > 1e-4)
    {
        double e01 = cv::norm(pts[1] - pts[0]);
        double e12 = cv::norm(pts[2] - pts[1]);
        bool expect_wide = (target_w_m > target_h_m);
        bool actual_wide = (e01 >= e12);
        if (expect_wide != actual_wide)
        {
            std::rotate(pts.begin(), pts.begin() + 1, pts.end());
        }
    }

    for(int i=0; i<4; ++i) {
        double side = cv::norm(pts[i]-pts[(i+1)%4]) / roi_rect.width;
        if(side < 0.245 || side > 0.445) return CornerResult{};
    }
    res.corners = pts;
    return res;
}

//当前帧3D位姿结果
struct PoseInfo
{
    bool valid = false;
    CornerQuality corner_quality = CornerQuality::INVALID;
    std::vector<cv::Point2f> corners;
    cv::Vec3d rvec{};
    cv::Vec3d tvec{}; //相机坐标系 (Xc右, Yc下, Zc前)，单位米
    double distance_m = 0.0;
    double reproj_error_px = 0.0; //重投影平均像素误差
};

//用4角点调solvePnP算当前靶块的3D位姿
inline PoseInfo estimatePose(const cv::Mat& clean_image,
                             const Observation& obs,
                             const CameraIntrinsics& cam,
                             const Config& cfg)
{
    PoseInfo info;
    if (!obs.valid)
    {
        return info;
    }

    CornerResult cr = extractTargetCorners(clean_image, obs.box, cfg.target_w_m, cfg.target_h_m);
    info.corner_quality = cr.quality;
    info.corners = cr.corners;

    //只有内参有效且抠到真实轮廓才做PnP
    if (!cam.valid || cr.quality != CornerQuality::CONTOUR || cr.corners.size() != 4)
    {
        return info;
    }

    std::vector<cv::Point2f> calib_pts(4);
    for (int i = 0; i < 4; ++i)
    {
        calib_pts[i] = cam.toCalibPixel(cr.corners[i], clean_image.cols, clean_image.rows);
    }

    float hw = static_cast<float>(cfg.target_w_m * 0.5);
    float hh = static_cast<float>(cfg.target_h_m * 0.5);
    std::vector<cv::Point3f> obj_pts = {
        cv::Point3f(-hw, -hh, 0.0f),
        cv::Point3f( hw, -hh, 0.0f),
        cv::Point3f( hw,  hh, 0.0f),
        cv::Point3f(-hw,  hh, 0.0f)
    };

    //用普通IPPE，避开OpenCV5下IPPE_SQUARE对起始角点顺序的特殊要求
    cv::Mat rvec, tvec;
    bool ok = cv::solvePnP(obj_pts, calib_pts, cam.K, cam.D, rvec, tvec, false, cv::SOLVEPNP_IPPE);
    if (!ok)
    {
        ok = cv::solvePnP(obj_pts, calib_pts, cam.K, cam.D, rvec, tvec, false, cv::SOLVEPNP_ITERATIVE);
    }
    if (!ok)
    {
        return info;
    }

    double xc = tvec.at<double>(0);
    double yc = tvec.at<double>(1);
    double zc = tvec.at<double>(2);
    if (!cv::checkRange(tvec) || zc <= 0.1)
    {
        return info;
    }

    //重投影校验：把算出来的3D点投回图像，偏差太大就扔掉
    std::vector<cv::Point2f> reproj;
    cv::projectPoints(obj_pts, rvec, tvec, cam.K, cam.D, reproj);
    double err_sum = 0.0;
    for (int i = 0; i < 4; ++i)
    {
        err_sum += cv::norm(reproj[i] - calib_pts[i]);
    }
    double mean_reproj = err_sum * 0.25;
    if (!std::isfinite(mean_reproj) || mean_reproj > 3.0)
    {
        return info;
    }

    info.rvec = cv::Vec3d(rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2));
    info.tvec = cv::Vec3d(xc, yc, zc);
    info.distance_m = std::sqrt(xc * xc + yc * yc + zc * zc);
    info.reproj_error_px = mean_reproj;
    info.valid = true;
    return info;
}
