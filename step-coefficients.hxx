#pragma once

#include <BSplCLib.hxx>
#include <algorithm>
#include <cfenv>
#include <cstddef>
#include <cstring>

namespace FileBoxStep {
// Resolution 只对候选值取最大值。下标按控制点数量循环，一整圈后的候选已经检查过。
inline int lastPole(int first, int last, int count) {
    return first + std::min(last - first, count - 1);
}

// 只取总阶不超过 Order 的导数。保留 RationalDerivative 逐项相减、最后乘倒数的顺序。
// 行列对应两个参数方向。输入为齐次向量，输出为三维向量。每行预留 Order + 1 个向量。
template<int Order>
inline void surfaceDerivatives(const double *source, double *result) {
    static_assert(Order == 1 || Order == 2);
    constexpr int width = Order + 1;
    const double inv = 1. / source[3];
    const double *du = source + 4, *dv = source + 4 * width;
    for (int d = 0; d < 3; ++d) {
        const double point = source[d] * inv;
        const double u = (du[d] - du[3] * point) * inv;
        const double v = (dv[d] - dv[3] * point) * inv;
        result[d] = point;
        result[3 + d] = u;
        result[3 * width + d] = v;
        if constexpr (Order == 2) {
            const double *duu = du + 4, *duv = dv + 4, *dvv = dv + 4 * width;
            result[6 + d] = (duu[d] - duu[3] * point - (2. * du[3]) * u) * inv;
            result[12 + d] = (duv[d] - duv[3] * point - dv[3] * u - du[3] * v) * inv;
            result[18 + d] = (dvv[d] - dvv[3] * point - (2. * dv[3]) * v) * inv;
        }
    }
}

// PrepareEval 已按次数排序，poles 为该区间独占的工作区，齐次坐标包含权重。
struct SurfaceSpan {
    int low, high, dimension;
    double parameters[4]; // 两个方向的区间中心和两个半长
    double *lowKnots, *highKnots, *poles;

    // 局部等权但仍需补写权重的曲面，保留 OCCT 原来的布局转换。
    static bool supports(int low, int high, int dimension, int stride) {
        return high >= 4 && high <= 25 && low >= 1 && low <= high && dimension == stride;
    }

    void evaluate(double *values) const {
        const int stride = (low + 1) * dimension;
        BSplCLib::Bohm(parameters[0], low, low, *lowKnots, (high + 1) * dimension, *poles);
        // 直接转置到目标矩阵，第二个方向的所有列共用一次 Bohm 计算的节点差。
        for (int c = 0; c <= low; ++c) {
            for (int r = 0; r <= high; ++r) {
                const auto *src = poles + (c * (high + 1) + r) * dimension;
                auto *dst = values + r * stride + c * dimension;
                for (int k = 0; k < dimension; ++k) dst[k] = src[k];
            }
        }
        BSplCLib::Bohm(parameters[1], high, high, *highKnots, stride, *values);

        double factors[26] = {1.};
        for (int c = 1; c <= low; ++c) factors[c] = factors[c - 1] * (parameters[2] / c);
        double scale = 1.;
        for (int r = 0; r <= high; ++r) {
            for (int c = 0; c <= low; ++c) {
                const double factor = factors[c] * scale;
                for (int k = 0; k < dimension; ++k) *values++ *= factor;
            }
            scale *= parameters[3] / (r + 1);
        }
    }

    // 返回是否复用了完整系数。每个线程最多保留约 76 KiB，不持有任何曲面指针。
    bool build(unsigned uIndex, unsigned vIndex, double *values) const {
        constexpr int capacity = 320;
        const int count = (low + 1) * (high + 1) * dimension;
        if (count > capacity || std::fegetround() != FE_TONEAREST) {
            evaluate(values);
            return false;
        }

        struct Entry {
            int low, high, dimension;
            double parameters[4], lowKnots[50], highKnots[50], poles[capacity], values[capacity];
        };
        constexpr int slots = 13;
        static thread_local Entry table[slots]{};
        // 区间编号只用于选槽。曲面编辑、地址复用或编号碰撞都需要完整比对。
        Entry &e = table[(uIndex * 31u + vIndex) % slots];
        const std::size_t bytes = count * sizeof(double);
        const std::size_t lowBytes = 2 * low * sizeof(double), highBytes = 2 * high * sizeof(double);
        if (e.dimension == dimension && e.low == low && e.high == high &&
            std::memcmp(e.parameters, parameters, sizeof(parameters)) == 0 &&
            std::memcmp(e.lowKnots, lowKnots, lowBytes) == 0 &&
            std::memcmp(e.highKnots, highKnots, highBytes) == 0 &&
            std::memcmp(e.poles, poles, bytes) == 0) {
            std::memcpy(values, e.values, bytes);
            return true;
        }

        // Bohm 会覆盖工作区。求值前保存输入，成功拷回结果后才将此槽标为可用。
        e.dimension = 0;
        e.low = low;
        e.high = high;
        std::memcpy(e.parameters, parameters, sizeof(parameters));
        std::memcpy(e.lowKnots, lowKnots, lowBytes);
        std::memcpy(e.highKnots, highKnots, highBytes);
        std::memcpy(e.poles, poles, bytes);
        evaluate(values);
        std::memcpy(e.values, values, bytes);
        e.dimension = dimension;
        return false;
    }
};
} // namespace FileBoxStep
