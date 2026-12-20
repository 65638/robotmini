#pragma once

#include <opencv2/opencv.hpp>
#if __has_include(<opencv2/geometry.hpp>)
#include <opencv2/geometry.hpp>
#endif
#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>
#include "robomini/config.hpp"

//单个轨道采样点，顺便记一下帧号用于超时淘汰
struct OrbitSample
{
    cv::Point2f pt{};
    int frame_id = 0;
};

//2D轨道模型（支持正圆和椭圆，统一用2x2对称矩阵M表示形状）
struct OrbitModel
{
    OrbitMode mode = OrbitMode::ELLIPSE;
    bool ready = false;

    double cx = 0.0;
    double cy = 0.0;
    double avg_radius = 0.0;    //平均半径
    double mean_residual = 0.0; //拟合平均误差（像素）

    //形状矩阵M（把单位圆变成画面圆/椭圆）和它的逆矩阵invM（把画面点还原回单位圆）
    double m00 = 1.0, m01 = 0.0, m11 = 1.0;
    double inv00 = 1.0, inv01 = 0.0, inv11 = 1.0;

    std::deque<OrbitSample> samples; //存最近的历史采样点

    size_t min_samples = 8;  // 同一帧看全五个靶时，正圆可提前初始化
    int max_samples = 50;
    int max_age_frames = 300;    //太旧的点自动扔掉
    double min_point_dist = 8.0; //距离太近的点不重复收

    void reset()
    {
        ready = false;
        cx = 0.0;
        cy = 0.0;
        avg_radius = 0.0;
        mean_residual = 0.0;
        m00 = 1.0; m01 = 0.0; m11 = 1.0;
        inv00 = 1.0; inv01 = 0.0; inv11 = 1.0;
        samples.clear();
    }

    //切换圆/椭圆模式，保留已有采样点只重新拟合
    void setMode(OrbitMode new_mode)
    {
        if (mode == new_mode)
        {
            return;
        }
        mode = new_mode;
        ready = false;
    }

    //清理超过max_age_frames的陈旧点
    void pruneOldSamples(int current_frame_id)
    {
        while (!samples.empty() && (current_frame_id - samples.front().frame_id) > max_age_frames)
        {
            samples.pop_front();
        }
        if (samples.empty())
        {
            ready = false;
        }
    }

    //加入新观测点（空间去重+控制队列长度）
    void addPoint(const cv::Point2f& pt, int frame_id)
    {
        pruneOldSamples(frame_id);

        for (auto& s : samples)
        {
            if (cv::norm(pt - s.pt) < min_point_dist)
            {
                s.frame_id = frame_id;
                return;
            }
        }

        samples.push_back({pt, frame_id});
        if (static_cast<int>(samples.size()) > max_samples)
        {
            samples.pop_front();
        }
    }

    //用当前采样点重新拟合正圆或椭圆
    void updateFit(int frame_w, int frame_h)
    {
        if (samples.size() < min_samples)
        {
            return;
        }

        std::vector<cv::Point2f> pts;
        pts.reserve(samples.size());
        for (const auto& s : samples)
        {
            pts.push_back(s.pt);
        }

        //点还没铺开时不拟合，防止短弧算出离谱大圆
        cv::Rect span = cv::boundingRect(pts);
        if (span.width < 35 || span.height < 35)
        {
            return;
        }

        double new_cx = 0.0, new_cy = 0.0;
        double new_m00 = 0.0, new_m01 = 0.0, new_m11 = 0.0;
        double new_avg_r = 0.0;

        if (mode == OrbitMode::ELLIPSE)
        {
            //椭圆模式：调OpenCV的fitEllipse，再转成对称矩阵M避免角度跳变
            cv::RotatedRect box = cv::fitEllipse(pts);
            double rw = box.size.width * 0.5;
            double rh = box.size.height * 0.5;
            if (rw < 20.0 || rw > 250.0 || rh < 20.0 || rh > 250.0) return;
            if (std::max(rw, rh) / std::min(rw, rh) > 2.5) return;

            new_cx = box.center.x;
            new_cy = box.center.y;
            double phi = box.angle * CV_PI / 180.0;
            double c = std::cos(phi);
            double s = std::sin(phi);
            new_m00 = rw * c * c + rh * s * s;
            new_m01 = (rw - rh) * c * s;
            new_m11 = rw * s * s + rh * c * c;
            new_avg_r = 0.5 * (rw + rh);
        }
        else
        {
            //正圆模式：展开圆方程成线性方程组，用SVD求最小二乘解
            int n = static_cast<int>(pts.size());
            cv::Mat A(n, 3, CV_64F);
            cv::Mat b(n, 1, CV_64F);
            for (int i = 0; i < n; ++i)
            {
                double x = pts[i].x;
                double y = pts[i].y;
                A.at<double>(i, 0) = x;
                A.at<double>(i, 1) = y;
                A.at<double>(i, 2) = 1.0;
                b.at<double>(i, 0) = x * x + y * y;
            }

            cv::Mat u;
            if (!cv::solve(A, b, u, cv::DECOMP_SVD)) return;

            new_cx = u.at<double>(0, 0) * 0.5;
            new_cy = u.at<double>(1, 0) * 0.5;
            double r2 = new_cx * new_cx + new_cy * new_cy + u.at<double>(2, 0);
            if (r2 <= 0.0) return;

            double new_r = std::sqrt(r2);
            if (new_r < 20.0 || new_r > 250.0) return;

            new_m00 = new_r;
            new_m01 = 0.0;
            new_m11 = new_r;
            new_avg_r = new_r;
        }

        if (new_cx < -50.0 || new_cx > frame_w + 50.0 ||
            new_cy < -50.0 || new_cy > frame_h + 50.0)
        {
            return;
        }

        //拟合残差质检：映射回单位圆看平均偏差，差太远就放弃这次拟合
        double new_det = new_m00 * new_m11 - new_m01 * new_m01;
        if (new_det <= 1e-6) return;
        double ni00 = new_m11 / new_det;
        double ni01 = -new_m01 / new_det;
        double ni11 = new_m00 / new_det;

        double err_sum = 0.0;
        for (const auto& p : pts)
        {
            double dx = p.x - new_cx;
            double dy = p.y - new_cy;
            double ux = ni00 * dx + ni01 * dy;
            double uy = ni01 * dx + ni11 * dy;
            err_sum += std::abs(std::hypot(ux, uy) - 1.0) * new_avg_r;
        }
        double residual = err_sum / static_cast<double>(pts.size());
        if (residual > std::max(12.0, 0.20 * new_avg_r))
        {
            return;
        }

        mean_residual = residual;
        if (!ready)
        {
            cx = new_cx; cy = new_cy;
            m00 = new_m00; m01 = new_m01; m11 = new_m11;
            avg_radius = new_avg_r;
            ready = true;
        }
        else
        {
            //已有轨道时用滑动平均慢慢更新，防止画出来的轨道乱抖
            const double alpha = 0.10;
            cx = (1.0 - alpha) * cx + alpha * new_cx;
            cy = (1.0 - alpha) * cy + alpha * new_cy;
            m00 = (1.0 - alpha) * m00 + alpha * new_m00;
            m01 = (1.0 - alpha) * m01 + alpha * new_m01;
            m11 = (1.0 - alpha) * m11 + alpha * new_m11;
            avg_radius = (1.0 - alpha) * avg_radius + alpha * new_avg_r;
        }

        //更新逆矩阵invM，给pointToAngle用
        double det = m00 * m11 - m01 * m01;
        if (det > 1e-6)
        {
            inv00 = m11 / det;
            inv01 = -m01 / det;
            inv11 = m00 / det;
        }
    }

    //画面像素坐标 -> 轨道角度（弧度）
    double pointToAngle(const cv::Point2f& pt) const
    {
        double dx = pt.x - cx;
        double dy = pt.y - cy;
        double ux = inv00 * dx + inv01 * dy;
        double uy = inv01 * dx + inv11 * dy;
        return std::atan2(uy, ux);
    }

    //轨道角度（弧度） -> 画面像素坐标
    cv::Point2f angleToPoint(double theta) const
    {
        double ux = std::cos(theta);
        double uy = std::sin(theta);
        return cv::Point2f(
            static_cast<float>(cx + m00 * ux + m01 * uy),
            static_cast<float>(cy + m01 * ux + m11 * uy)
        );
    }

    //画出历史采样点、拟合轨道和圆心十字
    void draw(cv::Mat& canvas) const
    {
        for (const auto& s : samples)
        {
            cv::circle(canvas, s.pt, 2, cv::Scalar(255, 255, 0), -1);
        }

        if (!ready)
        {
            return;
        }

        for (int i = 0; i < 72; ++i)
        {
            double a1 = 2.0 * CV_PI * i / 72.0;
            double a2 = 2.0 * CV_PI * (i + 1) / 72.0;
            cv::line(canvas, angleToPoint(a1), angleToPoint(a2), cv::Scalar(255, 255, 0), 1);
        }
        cv::drawMarker(canvas, cv::Point(cvRound(cx), cvRound(cy)),
                       cv::Scalar(255, 255, 0), cv::MARKER_CROSS, 12, 1);
    }
};
