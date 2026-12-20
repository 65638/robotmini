#pragma once

#include <opencv2/opencv.hpp>
#include <cmath>
#include "robomini/config.hpp"
#include "robomini/kalman1d.hpp"
#include "robomini/kalman_ca.hpp"
#include "robomini/orbit.hpp"
#include "robomini/vision.hpp"

//静止模式用的一阶低通平滑（单独拆出来，不和卡尔曼混在一起）
struct StaticSmoother
{
    bool inited = false;
    cv::Point2f pos{};
    double alpha = 0.30; //新观测的权重

    void reset()
    {
        inited = false;
    }

    void init(const cv::Point2f& pt)
    {
        pos = pt;
        inited = true;
    }

    void update(const cv::Point2f& pt)
    {
        if (!inited)
        {
            init(pt);
            return;
        }
        pos.x = static_cast<float>((1.0 - alpha) * pos.x + alpha * pt.x);
        pos.y = static_cast<float>((1.0 - alpha) * pos.y + alpha * pt.y);
    }
};

//预测器对外吐出的查询结果
struct Prediction
{
    bool valid = false;
    bool using_orbit = false; //是否已经切到轨道角度预测（false说明还在2D兜底）
    cv::Point2f pixel{};
    int target_id = 0;        //每次切扇叶会加1，用来给回测区分是不是同一片扇叶
};

//多模式预测器：对外只用step()推进状态和predictAt()查询未来位置
struct RunePredictor
{
    RuneMode mode = RuneMode::CONST_VEL;
    OrbitModel orbit;
    bool automatic = false;
    struct Sample { double time; cv::Point2f center; };
    std::deque<Sample> window;
    double elapsed = 0, still_time = 0, uniform_time = 0;
    int moving_votes = 0, varying_votes = 0;
    double stableSeconds() const { return window.empty() ? 0 : elapsed - window.front().time; }

    StaticSmoother static_filter;
    Kalman1D kf_x;
    Kalman1D kf_y;
    Kalman1D kf_angle_cv;
    KalmanCA kf_angle_ca;

    int target_id = 0;
    int lost_frames = 0;
    int last_box_w = 24;
    int last_box_h = 24;

    //切扇叶防抖状态
    bool switch_pending = false;
    int switch_count = 0;
    double candidate_angle = 0.0;

    //从Config同步过来的阈值参数
    int max_lost_frames = 15;
    double jump_thresh_px = 45.0;
    double switch_angle_thresh = 0.55;
    int switch_confirm_frames = 2;
    double max_omega_cv = 3.5;
    double max_omega_ca = 4.0;
    double max_alpha_ca = 5.0;

    //初始化参数和各个滤波器的噪声
    void configure(const Config& cfg)
    {
        automatic = cfg.rune_mode == RuneMode::AUTO;
        mode = automatic ? RuneMode::STATIC : cfg.rune_mode;
        orbit.mode = cfg.orbit_mode;
        max_lost_frames = cfg.max_lost_frames;
        jump_thresh_px = cfg.jump_thresh_px;
        switch_angle_thresh = cfg.switch_angle_thresh;
        switch_confirm_frames = cfg.switch_confirm_frames;
        max_omega_cv = cfg.max_omega_cv;
        max_omega_ca = cfg.max_omega_ca;
        max_alpha_ca = cfg.max_alpha_ca;

        //像素和弧度的量级不一样，分开配噪声
        kf_x.set_noise(1.0, 50.0, 4.0);
        kf_y.set_noise(1.0, 50.0, 4.0);
        kf_angle_cv.set_noise(1e-4, 1e-3, 0.01);
        kf_angle_ca.set_noise(1e-4, 5e-2, 2.0, 0.015);
    }

    //切换模式，保留轨道采样只重置滤波器
    void setMode(RuneMode new_mode)
    {
        if (new_mode == RuneMode::AUTO || automatic)
        {
            automatic = new_mode == RuneMode::AUTO;
            mode = automatic ? RuneMode::STATIC : new_mode;
            resetAll();
            return;
        }
        if (mode == new_mode)
        {
            return;
        }
        mode = new_mode;
        resetFilters();
    }

    void resetFilters()
    {
        static_filter.reset();
        kf_x.reset();
        kf_y.reset();
        kf_angle_cv.reset();
        kf_angle_ca.reset();
        lost_frames = 0;
        switch_pending = false;
        switch_count = 0;
        target_id++;
    }

    void resetAll()
    {
        orbit.reset();
        resetFilters();
        window.clear();
        elapsed = still_time = uniform_time = 0;
        moving_votes = varying_votes = 0;
        if (automatic) mode = RuneMode::STATIC;
    }

    //在正圆和椭圆之间切换
    void toggleOrbitMode()
    {
        OrbitMode next = (orbit.mode == OrbitMode::ELLIPSE)
            ? OrbitMode::CIRCLE
            : OrbitMode::ELLIPSE;
        orbit.setMode(next);
        kf_angle_cv.reset();
        kf_angle_ca.reset();
        switch_pending = false;
        switch_count = 0;
        target_id++;
    }

    bool isSwitchPending() const
    {
        return switch_pending;
    }

    double currentOmega() const
    {
        if (!orbit.ready) return 0.0;
        if (mode == RuneMode::VAR_VEL && kf_angle_ca.inited) return kf_angle_ca.vel();
        if (mode == RuneMode::CONST_VEL && kf_angle_cv.inited) return kf_angle_cv.vel;
        return 0.0;
    }

    double currentAlpha() const
    {
        if (orbit.ready && mode == RuneMode::VAR_VEL && kf_angle_ca.inited)
        {
            return kf_angle_ca.acc();
        }
        return 0.0;
    }

    //每帧只调用一次，推进轨道拟合和当前模式的滤波器
    void step(const Observation& obs, int frame_id, double dt_step, int frame_w, int frame_h)
    {
        if (obs.valid)
        {
            last_box_w = obs.box.width;
            last_box_h = obs.box.height;
        }

        if (automatic || mode == RuneMode::CONST_VEL || mode == RuneMode::VAR_VEL)
        {
            if (obs.valid) orbit.addPoint(obs.center, frame_id);
            else           orbit.pruneOldSamples(frame_id);
            orbit.updateFit(frame_w, frame_h);
            if (automatic) classify(obs, dt_step);
        }

        if (mode == RuneMode::DETECT_ONLY)
        {
            return;
        }
        if (mode == RuneMode::STATIC)
        {
            stepStatic(obs);
            return;
        }

        //轨道拟合好就用角度滤波，没拟合好先用2D兜底
        if (orbit.ready)
        {
            stepAngle(obs, dt_step, mode == RuneMode::VAR_VEL);
        }
        else
        {
            stepFallback2D(obs, dt_step);
        }
    }

    //只读查询未来dt_future秒后的像素坐标，不改内部状态
    Prediction predictAt(double dt_future) const
    {
        Prediction pred;
        pred.target_id = target_id;

        if (mode == RuneMode::DETECT_ONLY)
        {
            return pred;
        }

        if (mode == RuneMode::STATIC)
        {
            if (!static_filter.inited) return pred;
            pred.pixel = static_filter.pos;
            pred.valid = true;
            pred.using_orbit = false;
            return pred;
        }

        if (orbit.ready)
        {
            if (mode == RuneMode::VAR_VEL)
            {
                if (!kf_angle_ca.inited) return pred;
                pred.pixel = orbit.angleToPoint(kf_angle_ca.look_ahead(dt_future));
            }
            else
            {
                if (!kf_angle_cv.inited) return pred;
                pred.pixel = orbit.angleToPoint(kf_angle_cv.look_ahead(dt_future));
            }
            pred.valid = true;
            pred.using_orbit = true;
            return pred;
        }

        if (!kf_x.inited || !kf_y.inited)
        {
            return pred;
        }
        pred.pixel = cv::Point2f(
            static_cast<float>(kf_x.look_ahead(dt_future)),
            static_cast<float>(kf_y.look_ahead(dt_future))
        );
        pred.valid = true;
        pred.using_orbit = false;
        return pred;
    }

private:
    // 只比较同一片叶、同一观察视角的连续样本。切叶的大跳变不参与测速。
    void classify(const Observation& obs, double dt)
    {
        elapsed += dt;
        if (!obs.valid)
        {
            if (lost_frames + 1 >= max_lost_frames) resetAll();
            return;
        }
        if (!window.empty() && (elapsed - window.back().time > 0.15 ||
            cv::norm(obs.center - window.back().center) > jump_thresh_px))
        {
            window.clear();
            moving_votes = varying_votes = 0;
            still_time = uniform_time = 0;
        }
        window.push_back({elapsed, obs.center});
        while (elapsed - window.front().time > 0.95) window.pop_front();
        if (window.size() < 4 || stableSeconds() < 0.12) return;
        auto past = [&](double age) -> const Sample& {
            for (auto it = window.rbegin(); it != window.rend(); ++it)
                if (elapsed - it->time >= age) return *it;
            return window.front();
        };
        const Sample& mid = past(0.12);
        double shift = cv::norm(obs.center - mid.center);
        double scale = orbit.ready ? orbit.avg_radius : last_box_w * 1.8;
        moving_votes = shift > std::max(2.5, scale * 0.018) ? moving_votes + 1 : 0;
        still_time = shift < std::max(1.5, scale * 0.009) ? still_time + dt : 0;
        RuneMode next = mode;
        if (mode == RuneMode::STATIC && moving_votes >= 3) next = RuneMode::CONST_VEL;
        if (mode != RuneMode::STATIC && still_time > 0.24) next = RuneMode::STATIC;
        if (next != RuneMode::STATIC && orbit.ready && stableSeconds() >= 0.32)
        {
            auto speed = [&](const Sample& a, const Sample& b) {
                return std::remainder(orbit.pointToAngle(b.center) - orbit.pointToAngle(a.center),
                                      2 * CV_PI) / (b.time - a.time);
            };
            const Sample& old = past(0.32);
            double change = std::abs(speed(mid, window.back()) - speed(old, mid));
            varying_votes = change > 0.105 ? varying_votes + 1 : 0;
            uniform_time = change < 0.06 ? uniform_time + dt : 0;
            if (varying_votes >= 3) next = RuneMode::VAR_VEL;
            if (uniform_time > 0.55) next = RuneMode::CONST_VEL;
        }
        if (next == mode) return;
        mode = next;
        resetFilters();
        // 切模型后回放短窗，避免 CA 从零速起步。当前样本由 step 再推进一次。
        if (mode != RuneMode::STATIC && orbit.ready)
        {
            for (size_t i = 0; i + 1 < window.size(); ++i)
            {
                Observation sample = obs;
                sample.center = window[i].center;
                stepAngle(sample, i ? window[i].time - window[i-1].time : dt, mode == RuneMode::VAR_VEL);
            }
        }
    }

    //内部函数：静止模式更新
    void stepStatic(const Observation& obs)
    {
        if (obs.valid)
        {
            lost_frames = 0;
            double jump = static_filter.inited
                ? cv::norm(obs.center - static_filter.pos)
                : 0.0;
            if (!static_filter.inited || jump > 35.0)
            {
                static_filter.init(obs.center);
                target_id++;
            }
            else
            {
                static_filter.update(obs.center);
            }
        }
        else if (++lost_frames >= max_lost_frames)
        {
            static_filter.reset();
        }
    }

    //内部函数：轨道角度滤波更新（含跨±pi处理和2帧切叶确认）
    void stepAngle(const Observation& obs, double dt_step, bool use_ca)
    {
        bool inited = use_ca ? kf_angle_ca.inited : kf_angle_cv.inited;
        if (inited)
        {
            if (use_ca) kf_angle_ca.predict(dt_step);
            else        kf_angle_cv.predict(dt_step);
        }

        if (!obs.valid)
        {
            lost_frames++;
            switch_pending = false;
            switch_count = 0;
            if (lost_frames >= max_lost_frames)
            {
                kf_angle_cv.reset();
                kf_angle_ca.reset();
            }
            return;
        }

        lost_frames = 0;
        double theta_raw = orbit.pointToAngle(obs.center);

        if (!inited)
        {
            if (use_ca) kf_angle_ca.init(theta_raw);
            else        kf_angle_cv.init(theta_raw, 0.0, 0.05, 10.0);
            switch_pending = false;
            switch_count = 0;
            target_id++;
            return;
        }

        double cur_pos = use_ca ? kf_angle_ca.pos() : kf_angle_cv.pos;
        //把角度差折进[-pi, pi]，防止转过±180°时算出跳变一圈
        double diff = std::remainder(theta_raw - cur_pos, 2.0 * CV_PI);

        if (std::abs(diff) <= switch_angle_thresh)
        {
            //正常连续转动，直接更新并做速度限幅
            switch_pending = false;
            switch_count = 0;
            if (use_ca)
            {
                kf_angle_ca.update(cur_pos + diff);
                kf_angle_ca.clamp_motion(max_omega_ca, max_alpha_ca);
            }
            else
            {
                kf_angle_cv.update(cur_pos + diff);
                kf_angle_cv.clamp_vel(max_omega_cv);
            }
        }
        else
        {
            //角度突变时先观察不喂给滤波器，连续确认几帧才真切叶
            if (switch_pending &&
                std::abs(std::remainder(theta_raw - candidate_angle, 2.0 * CV_PI)) < 0.35)
            {
                switch_count++;
                candidate_angle = theta_raw;
            }
            else
            {
                switch_pending = true;
                switch_count = 1;
                candidate_angle = theta_raw;
            }

            if (switch_count >= switch_confirm_frames)
            {
                //确认切到新扇叶：重置角度，保留角速度（CA也保留角加速度）
                if (use_ca) kf_angle_ca.reset_pos_keep_motion(theta_raw, 0.05);
                else        kf_angle_cv.reset_pos_keep_vel(theta_raw, 0.05);
                switch_pending = false;
                switch_count = 0;
                target_id++;
            }
        }
    }

    //内部函数：轨道还没拟合出来时的2D像素滤波兜底
    void stepFallback2D(const Observation& obs, double dt_step)
    {
        if (kf_x.inited && kf_y.inited)
        {
            kf_x.predict(dt_step);
            kf_y.predict(dt_step);
        }

        if (obs.valid)
        {
            lost_frames = 0;
            double jump_dist = kf_x.inited
                ? std::hypot(obs.center.x - kf_x.pos, obs.center.y - kf_y.pos)
                : 0.0;

            if (!kf_x.inited || jump_dist > jump_thresh_px)
            {
                kf_x.init(obs.center.x, 0.0);
                kf_y.init(obs.center.y, 0.0);
                target_id++;
            }
            else
            {
                kf_x.update(obs.center.x);
                kf_y.update(obs.center.y);
            }
        }
        else if (++lost_frames >= max_lost_frames)
        {
            kf_x.reset();
            kf_y.reset();
        }
    }
};
