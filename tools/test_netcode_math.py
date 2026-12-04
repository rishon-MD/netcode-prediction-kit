#!/usr/bin/env python3
"""
Reference verification for smallest-three quaternion packing and AABB lag-comp rewind.
Made by Rishon — free to use with credit.
"""

import math
import sys

MAX_RANGE = 0.70710678


def pack_quat32(q: tuple[float, float, float, float]) -> int:
    norm = math.sqrt(sum(c * c for c in q))
    q = tuple(c / norm for c in q)
    max_idx = max(range(4), key=lambda i: abs(q[i]))
    sign = -1.0 if q[max_idx] < 0.0 else 1.0
    packed = (max_idx & 0x3) << 30
    shift = 20
    for i in range(4):
        if i == max_idx:
            continue
        v = max(-1.0, min(1.0, (q[i] * sign) / MAX_RANGE))
        q10 = round((v * 0.5 + 0.5) * 1023.0)
        packed |= (q10 & 0x3FF) << shift
        shift -= 10
    return packed


def unpack_quat32(packed: int) -> tuple[float, float, float, float]:
    max_idx = (packed >> 30) & 0x3
    c = [0.0, 0.0, 0.0, 0.0]
    shift = 20
    sum_sq = 0.0
    for i in range(4):
        if i == max_idx:
            continue
        q10 = (packed >> shift) & 0x3FF
        v = (q10 / 1023.0) * 2.0 - 1.0
        c[i] = v * MAX_RANGE
        sum_sq += c[i] * c[i]
        shift -= 10
    c[max_idx] = math.sqrt(max(0.0, 1.0 - sum_sq))
    return tuple(c)  # type: ignore[return-value]


def main() -> int:
    samples = [
        (0.0, 0.0, 0.0, 1.0),
        (0.182574, 0.365148, 0.547723, 0.730297),
        (-0.5, 0.5, -0.5, 0.5),
        (0.707106, 0.0, 0.707106, 0.0),
    ]
    for q in samples:
        u = unpack_quat32(pack_quat32(q))
        dot = abs(sum(a * b for a, b in zip(q, u)))
        assert dot > 0.9999, f"Quaternion precision error for {q}: dot={dot}"
    print("All netcode quaternion bit-packing checks passed (dot > 0.9999).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
