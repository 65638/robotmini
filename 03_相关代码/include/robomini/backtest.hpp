#pragma once

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <deque>
#include <vector>
#include "robomini/predictor.hpp"
#include "robomini/vision.hpp"

//存一条待验证的历史预测记录
struct FutureCheck
{
    int target_frame_id = 0; //到期核对的帧号
    int target_id = 0;       //当时的扇叶编号
    cv::Point2f pred_pt{};   //当时猜的位置
};

//回测统计结果
struct BacktestStats
{
    int count = 0;
    double last_err = -1.0;
    double mean_err = 0.0;
    double median_err = 0.0;
    double p90_err = 0.0;
    bool has_due_pt = false;
    cv::Point2f due_pred_pt{}; //这一帧到期的历史预测点，用来画黄十字
};

//视频离线回测：把K帧前的预测结果留到K帧后和真实观测比误差
struct Backtester
{
    int horizon_frames = 10;
    std::deque<FutureCheck> queue;
    std::vector<double> errors;
    BacktestStats stats;

    void configure(int k_frames)
    {
        horizon_frames = std::max(1, k_frames);
        reset();
    }

    void reset()
    {
        queue.clear();
        errors.clear();
        stats = BacktestStats{};
    }

    void step(int frame_id, double dt_step, const Observation& obs, const RunePredictor& predictor)
    {
        stats.has_due_pt = false;

        if (predictor.mode != RuneMode::CONST_VEL && predictor.mode != RuneMode::VAR_VEL)
        {
            return;
        }

        //清掉已经过期的记录
        while (!queue.empty() && queue.front().target_frame_id < frame_id)
        {
            queue.pop_front();
        }

        //核对刚好到期的历史预测
        if (!queue.empty() && queue.front().target_frame_id == frame_id)
        {
            FutureCheck item = queue.front();
            queue.pop_front();

            //切叶或丢帧时跳过，不把无效样本算进误差
            if (obs.valid &&
                !predictor.isSwitchPending() &&
                item.target_id == predictor.target_id)
            {
                double err = cv::norm(item.pred_pt - obs.center);
                errors.push_back(err);
                stats.last_err = err;
                stats.has_due_pt = true;
                stats.due_pred_pt = item.pred_pt;
                recomputeSummary();
            }
        }

        //新塞一条K帧后的预测进队列
        if (!predictor.isSwitchPending())
        {
            Prediction future = predictor.predictAt(horizon_frames * dt_step);
            if (future.valid)
            {
                queue.push_back({frame_id + horizon_frames, future.target_id, future.pixel});
            }
        }
    }

private:
    //重新计算平均误差、中位数和P90
    void recomputeSummary()
    {
        int n = static_cast<int>(errors.size());
        stats.count = n;
        if (n == 0)
        {
            return;
        }

        double sum = 0.0;
        for (double e : errors)
        {
            sum += e;
        }
        stats.mean_err = sum / n;

        std::vector<double> sorted = errors;
        std::sort(sorted.begin(), sorted.end());
        stats.median_err = sorted[static_cast<size_t>(n / 2)];
        size_t idx90 = static_cast<size_t>(std::min(n - 1, static_cast<int>(0.90 * n)));
        stats.p90_err = sorted[idx90];
    }
};
