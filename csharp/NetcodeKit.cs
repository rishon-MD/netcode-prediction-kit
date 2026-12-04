// NetcodeKit.cs
// Unity / Godot C# deterministic prediction buffer & smallest-three quaternion packing.
// Made by Rishon — free to use with credit.

using System;

namespace NetcodeKit
{
    public struct Quat4
    {
        public float X, Y, Z, W;
        public Quat4(float x, float y, float z, float w) { X = x; Y = y; Z = z; W = w; }
    }

    public static class BitPacking
    {
        private const float MaxComponentRange = 0.70710678f;

        public static uint PackQuaternion32(Quat4 q)
        {
            float len = (float)Math.Sqrt(q.X * q.X + q.Y * q.Y + q.Z * q.Z + q.W * q.W);
            if (len > 1e-6f)
            {
                q.X /= len; q.Y /= len; q.Z /= len; q.W /= len;
            }
            else
            {
                q = new Quat4(0, 0, 0, 1);
            }

            float[] c = { q.X, q.Y, q.Z, q.W };
            uint maxIdx = 0;
            float maxAbs = Math.Abs(c[0]);
            for (uint i = 1; i < 4; i++)
            {
                if (Math.Abs(c[i]) > maxAbs)
                {
                    maxAbs = Math.Abs(c[i]);
                    maxIdx = i;
                }
            }

            float sign = c[maxIdx] < 0f ? -1f : 1f;
            uint packed = (maxIdx & 0x3u) << 30;
            int shift = 20;

            for (uint i = 0; i < 4; i++)
            {
                if (i == maxIdx) continue;
                float norm = Math.Clamp((c[i] * sign) / MaxComponentRange, -1f, 1f);
                uint q10 = (uint)Math.Round((norm * 0.5f + 0.5f) * 1023f);
                packed |= (q10 & 0x3FFu) << shift;
                shift -= 10;
            }

            return packed;
        }

        public static Quat4 UnpackQuaternion32(uint packed)
        {
            uint maxIdx = (packed >> 30) & 0x3u;
            float[] c = new float[4];
            int shift = 20;
            float sumSq = 0f;

            for (uint i = 0; i < 4; i++)
            {
                if (i == maxIdx) continue;
                uint q10 = (packed >> shift) & 0x3FFu;
                float norm = (q10 / 1023f) * 2f - 1f;
                c[i] = norm * MaxComponentRange;
                sumSq += c[i] * c[i];
                shift -= 10;
            }

            c[maxIdx] = (float)Math.Sqrt(Math.Max(0f, 1f - sumSq));
            return new Quat4(c[0], c[1], c[2], c[3]);
        }
    }
}
