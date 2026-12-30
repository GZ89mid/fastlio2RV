// SPDX-License-Identifier: MIT
#pragma once

#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <time.h>

namespace k3trace
{
    inline bool enabled()
    {
        static const bool flag = [] {
            const auto *v = std::getenv("K3_TRACE");
            return v && v[0] == '1' && v[1] == '\0';
        }();
        return flag;
    }

    struct Frame
    {
        long long deskew = 0, match = 0, jacobian = 0;
        long long rebuild = 0;
        int rebuilds = 0, largest = 0;

        void print(std::size_t index, long long imu, long long voxel,
                   long long trim, long long update, long long insert) const
        {
            std::fprintf(stderr, "K3 LIO frame=%zu imu_ns=%lld deskew_ns=%lld voxel_ns=%lld "
                         "trim_ns=%lld update_ns=%lld match_ns=%lld jacobian_ns=%lld "
                         "insert_ns=%lld rebuild_ns=%lld rebuilds=%d largest=%d\n",
                         index, imu, deskew, voxel, trim, update, match, jacobian,
                         insert, rebuild, rebuilds, largest);
        }
    };

    // The serial owner of a frame may change only at a synchronous dispatch.
    // Parallel point loops and subtree builders never write the counters.
    inline thread_local Frame *active = nullptr;
    struct Scope
    {
        Frame *previous;
        explicit Scope(Frame *frame) : previous(active) { active = frame; }
        ~Scope() { active = previous; }
        Scope(const Scope &) = delete;
        Scope &operator=(const Scope &) = delete;
    };

    inline long long now()
    {
        if (!active)
            return 0;
        timespec t{};
        clock_gettime(CLOCK_MONOTONIC, &t);
        return t.tv_sec * 1000000000LL + t.tv_nsec;
    }
}
