#pragma once

#include <chrono>
#include <cstddef>

struct AvgTimer {
    std::chrono::steady_clock::duration total{};
    std::size_t n = 0;
    std::chrono::steady_clock::time_point start_point{};

    void start();
    void end();
    void add(std::chrono::steady_clock::duration d);
    double average_ms() const;
    double total_ms() const;
};

class ScopedAvgTimer {
public:
    explicit ScopedAvgTimer(AvgTimer* timer) : m_timer(timer) {
        if (m_timer) {
            m_timer->start();
        }
    }

    ScopedAvgTimer(const ScopedAvgTimer&) = delete;
    ScopedAvgTimer& operator=(const ScopedAvgTimer&) = delete;

    ~ScopedAvgTimer() {
        if (m_timer) {
            m_timer->end();
        }
    }

private:
    AvgTimer* m_timer;
};
