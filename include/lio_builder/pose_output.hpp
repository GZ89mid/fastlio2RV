// SPDX-License-Identifier: MIT
#pragma once
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace fastlio {
// Optional, bounded output phase for a continuous sensor clock. Each job
// owns a snapshot. Never create a pose, skip a late pose or delay the mapper
// for a deadline. A lagging publisher applies back pressure after one slot.
class PoseOutput {
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    struct Item {
        std::size_t seq;
        Time target;
        std::function<void()> send;
    };
    std::mutex lock_;
    std::condition_variable event_;
    std::deque<Item> jobs_;
    bool stopping_ = false;
    std::exception_ptr error_;
    std::chrono::milliseconds delay_{0};
    Time first_, previous_;
    double epoch_ = 0.0;
    std::thread worker_;
    static long long ns(Time t) {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
    }
    void pump() {
        try {
            for (;;) {
                std::unique_lock<std::mutex> lk(lock_);
                event_.wait(lk,[&]{return stopping_ || !jobs_.empty();});
                if (jobs_.empty()) return;
                auto item = std::move(jobs_.front());
                jobs_.pop_front();
                event_.notify_one();
                lk.unlock();
                const auto ready = Clock::now();
                std::this_thread::sleep_until(item.target);
                item.send();
                const auto sent = Clock::now();
                std::fprintf(stderr, "K3_OUTPUT synced=%zu ready_ns=%lld target_ns=%lld published_ns=%lld\n",
                             item.seq, ns(ready), ns(item.target), ns(sent));
            }
        } catch (...) {
            std::lock_guard<std::mutex> lk(lock_);
            error_ = std::current_exception();
            event_.notify_all();
        }
    }
public:
    PoseOutput() {
        const char *s = std::getenv("K3_POSE_DELAY_MS");
        if (!s || !*s) return;
        char *end = nullptr;
        long ms = std::strtol(s,&end,10);
        if (*end || ms < 0 || ms >= 100)
            throw std::invalid_argument("K3_POSE_DELAY_MS must be 0..99");
        if (!ms) return;
        delay_ = std::chrono::milliseconds(ms);
        worker_ = std::thread([this]{ pump(); });
    }
    ~PoseOutput() { stop(); }
    void stop() {
        if (!worker_.joinable()) return;
        {
            std::lock_guard<std::mutex> lk(lock_);
            stopping_ = true;
            event_.notify_one();
        }
        worker_.join();
    }
    void finish() { stop(); if (error_) std::rethrow_exception(error_); }
    template<class F>
    void publish(std::size_t seq, double stamp, Time begin, F send) {
        if (!worker_.joinable()) { send(); return; }
        if (first_ == Time{}) { first_ = begin; epoch_ = stamp; }
        auto target = first_ + delay_ + std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(stamp-epoch_));
        // A clock jump, a pause or an accelerated bag must not create
        // unbounded hold times. Dispatch expired jobs immediately.
        if (target > begin + delay_ + std::chrono::milliseconds(4) ||
            target + std::chrono::seconds(1) < begin || target <= previous_) {
            first_ = begin;
            epoch_ = stamp;
            target = begin + delay_;
        }
        previous_ = target;
        std::unique_lock<std::mutex> lk(lock_);
        event_.wait(lk,[&]{return jobs_.empty() || error_;});
        if (error_) std::rethrow_exception(error_);
        jobs_.push_back({seq,target,std::move(send)});
        event_.notify_one();
    }
};
} // namespace fastlio
