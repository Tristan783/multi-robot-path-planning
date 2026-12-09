#pragma once
#include <algorithm>
#include <chrono>
#include <cstddef>

namespace mapf {

struct MetricSample {
    double lastMs = 0.0;
    double emaMs  = 0.0;
    double maxMs  = 0.0;
    std::size_t count = 0;

    void record(double ms, double alpha = 0.2) {
        lastMs = ms;
        if (count == 0) {
            emaMs = ms;
            maxMs = ms;
        } else {
            emaMs = (1.0 - alpha) * emaMs + alpha * ms;
            maxMs = std::max(maxMs, ms);
        }
        ++count;
    }

    void reset() {
        lastMs = 0.0;
        emaMs  = 0.0;
        maxMs  = 0.0;
        count  = 0;
    }
};

struct FrameStats {
    double fps = 0.0;
    MetricSample frame;
    MetricSample simUpdate;
    MetricSample render;
};

struct ReplanStats {
    MetricSample cache;
    MetricSample assign;
    MetricSample plan;
    MetricSample total;

    void reset() {
        cache.reset();
        assign.reset();
        plan.reset();
        total.reset();
    }
};

class ScopedTimer {
public:
    explicit ScopedTimer(MetricSample& target, double alpha = 0.2)
        : target_(target),
          alpha_(alpha),
          start_(std::chrono::steady_clock::now()) {}

    ~ScopedTimer() {
        const auto end = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(end - start_).count();
        target_.record(ms, alpha_);
    }

    ScopedTimer(const ScopedTimer&) = delete;
    ScopedTimer& operator=(const ScopedTimer&) = delete;

private:
    MetricSample& target_;
    double alpha_;
    std::chrono::steady_clock::time_point start_;
};

}  // namespace mapf
