// netcode_kit.hpp
// Engine-agnostic client-side prediction, lag-compensation rewind & bit-packing.
// Made by Rishon — free to use with credit.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace nck {

struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }

    float DistanceSq(const Vec3& o) const {
        float dx = x - o.x, dy = y - o.y, dz = z - o.z;
        return dx * dx + dy * dy + dz * dz;
    }
};

struct Quat {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;
};

// Smallest-three quaternion compression: 128 bits -> 32 bits (2-bit index + 3x10-bit signed components).
inline uint32_t PackQuaternion32(Quat q) {
    float len = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (len > 1e-6f) {
        q.x /= len; q.y /= len; q.z /= len; q.w /= len;
    } else {
        q = {0.0f, 0.0f, 0.0f, 1.0f};
    }

    const float c[4] = {q.x, q.y, q.z, q.w};
    uint32_t maxIdx = 0;
    float maxAbs = std::abs(c[0]);
    for (uint32_t i = 1; i < 4; ++i) {
        if (std::abs(c[i]) > maxAbs) {
            maxAbs = std::abs(c[i]);
            maxIdx = i;
        }
    }

    const float sign = (c[maxIdx] < 0.0f) ? -1.0f : 1.0f;
    constexpr float kMaxRange = 0.70710678f; // 1 / sqrt(2)

    uint32_t packed = (maxIdx & 0x3u) << 30;
    int shift = 20;
    for (uint32_t i = 0; i < 4; ++i) {
        if (i == maxIdx) continue;
        float val = std::clamp((c[i] * sign) / kMaxRange, -1.0f, 1.0f);
        uint32_t q10 = static_cast<uint32_t>(std::lround((val * 0.5f + 0.5f) * 1023.0f));
        packed |= (q10 & 0x3FFu) << shift;
        shift -= 10;
    }
    return packed;
}

inline Quat UnpackQuaternion32(uint32_t packed) {
    constexpr float kMaxRange = 0.70710678f;
    uint32_t maxIdx = (packed >> 30) & 0x3u;

    float c[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    int shift = 20;
    float sumSq = 0.0f;
    for (uint32_t i = 0; i < 4; ++i) {
        if (i == maxIdx) continue;
        uint32_t q10 = (packed >> shift) & 0x3FFu;
        float norm = (static_cast<float>(q10) / 1023.0f) * 2.0f - 1.0f;
        c[i] = norm * kMaxRange;
        sumSq += c[i] * c[i];
        shift -= 10;
    }
    c[maxIdx] = std::sqrt(std::max(0.0f, 1.0f - sumSq));
    return {c[0], c[1], c[2], c[3]};
}

// Fixed-capacity client prediction ring buffer.
template <typename TInput, typename TState, size_t Capacity = 128>
class PredictionBuffer {
public:
    struct Entry {
        uint32_t tick = 0;
        TInput   input{};
        TState   state{};
        bool     valid = false;
    };

    void Record(uint32_t tick, const TInput& input, const TState& predictedState) {
        Entry& e = entries_[tick % Capacity];
        e.tick = tick;
        e.input = input;
        e.state = predictedState;
        e.valid = true;
    }

    // Returns true if reconciliation replayed ticks due to misprediction.
    template <typename SimulateFn, typename DistanceFn>
    bool Reconcile(
        uint32_t    serverTick,
        uint32_t    latestLocalTick,
        const TState& serverState,
        float       errorThreshold,
        SimulateFn&& simulateStep,
        DistanceFn&& stateErrorFn,
        TState&     outCorrectedState)
    {
        Entry& ackEntry = entries_[serverTick % Capacity];
        if (!ackEntry.valid || ackEntry.tick != serverTick) {
            return false;
        }

        if (stateErrorFn(ackEntry.state, serverState) <= errorThreshold) {
            return false;
        }

        TState replayed = serverState;
        ackEntry.state = serverState;

        for (uint32_t t = serverTick + 1; t <= latestLocalTick; ++t) {
            Entry& step = entries_[t % Capacity];
            if (!step.valid || step.tick != t) break;
            replayed = simulateStep(replayed, step.input);
            step.state = replayed;
        }

        outCorrectedState = replayed;
        return true;
    }

private:
    std::array<Entry, Capacity> entries_{};
};

// Server-side lag-compensation hitbox rewind buffer.
template <size_t HistoryTicks = 64>
class LagCompHistory {
public:
    struct Snapshot {
        double timestampSec = 0.0;
        Vec3   center{};
        Vec3   halfExtents{0.4f, 0.9f, 0.4f};
        bool   valid = false;
    };

    void Push(double timestampSec, const Vec3& center, const Vec3& halfExtents) {
        Snapshot& s = ring_[writeIdx_ % HistoryTicks];
        s.timestampSec = timestampSec;
        s.center = center;
        s.halfExtents = halfExtents;
        s.valid = true;
        ++writeIdx_;
    }

    bool SampleAtTime(double targetTimeSec, Vec3& outCenter, Vec3& outExtents) const {
        const Snapshot* older = nullptr;
        const Snapshot* newer = nullptr;

        for (const Snapshot& s : ring_) {
            if (!s.valid) continue;
            if (s.timestampSec <= targetTimeSec) {
                if (!older || s.timestampSec > older->timestampSec) older = &s;
            } else {
                if (!newer || s.timestampSec < newer->timestampSec) newer = &s;
            }
        }

        if (older && newer) {
            double span = newer->timestampSec - older->timestampSec;
            float t = (span > 1e-6) ? static_cast<float>((targetTimeSec - older->timestampSec) / span) : 0.0f;
            t = std::clamp(t, 0.0f, 1.0f);
            outCenter  = older->center + (newer->center - older->center) * t;
            outExtents = older->halfExtents + (newer->halfExtents - older->halfExtents) * t;
            return true;
        }
        if (older) {
            outCenter = older->center;
            outExtents = older->halfExtents;
            return true;
        }
        if (newer) {
            outCenter = newer->center;
            outExtents = newer->halfExtents;
            return true;
        }
        return false;
    }

    static bool RayIntersectsAABB(
        const Vec3& rayOrigin,
        const Vec3& rayDirNormalized,
        float       maxDistance,
        const Vec3& boxCenter,
        const Vec3& boxHalfExtents,
        float&      outHitDistance)
    {
        const Vec3 minB = boxCenter - boxHalfExtents;
        const Vec3 maxB = boxCenter + boxHalfExtents;

        float tmin = 0.0f;
        float tmax = maxDistance;

        const float orig[3] = {rayOrigin.x, rayOrigin.y, rayOrigin.z};
        const float dir[3]  = {rayDirNormalized.x, rayDirNormalized.y, rayDirNormalized.z};
        const float bmin[3] = {minB.x, minB.y, minB.z};
        const float bmax[3] = {maxB.x, maxB.y, maxB.z};

        for (int i = 0; i < 3; ++i) {
            if (std::abs(dir[i]) < 1e-6f) {
                if (orig[i] < bmin[i] || orig[i] > bmax[i]) return false;
            } else {
                float invD = 1.0f / dir[i];
                float t1 = (bmin[i] - orig[i]) * invD;
                float t2 = (bmax[i] - orig[i]) * invD;
                if (t1 > t2) std::swap(t1, t2);
                tmin = std::max(tmin, t1);
                tmax = std::min(tmax, t2);
                if (tmin > tmax) return false;
            }
        }
        outHitDistance = tmin;
        return true;
    }

private:
    std::array<Snapshot, HistoryTicks> ring_{};
    size_t writeIdx_ = 0;
};

} // namespace nck
