#include "netcode_kit.hpp"
#include <cstdio>

struct MoveInput { float moveX; };
struct PlayerState { nck::Vec3 pos; };

static PlayerState StepMove(const PlayerState& s, const MoveInput& in) {
    return {{s.pos.x + in.moveX * 0.1f, s.pos.y, s.pos.z}};
}

int main() {
    nck::PredictionBuffer<MoveInput, PlayerState> pred;
    PlayerState clientState{{0.0f, 0.0f, 0.0f}};

    for (uint32_t tick = 1; tick <= 5; ++tick) {
        MoveInput in{1.0f};
        clientState = StepMove(clientState, in);
        pred.Record(tick, in, clientState);
    }

    // Server says at tick 2 the player was nudged back by a collision (x = 0.05 instead of 0.20)
    PlayerState serverAtTick2{{0.05f, 0.0f, 0.0f}};
    PlayerState corrected = clientState;
    bool replayed = pred.Reconcile(
        2, 5, serverAtTick2, 0.01f,
        StepMove,
        [](const PlayerState& a, const PlayerState& b) { return std::sqrt(a.pos.DistanceSq(b.pos)); },
        corrected);

    std::printf("Replayed=%s | Before=%.2f -> After=%.2f\n",
                replayed ? "true" : "false", clientState.pos.x, corrected.pos.x);

    // Quaternion packing roundtrip check
    nck::Quat q{0.182f, 0.365f, 0.548f, 0.730f};
    uint32_t packed = nck::PackQuaternion32(q);
    nck::Quat unpacked = nck::UnpackQuaternion32(packed);
    std::printf("Quat dot=%.6f\n", q.x*unpacked.x + q.y*unpacked.y + q.z*unpacked.z + q.w*unpacked.w);
    return 0;
}
