// 每张参数网格单独保存节点坐标和边长。每次投影都重新计算距离、边的选择和求解起点。
// 使用与 OCCT 相同的平方距离、容差和遍历顺序，不跨曲面或线程缓存结果。
#pragma once
#include <Extrema_Array2OfPOnSurfParams.hxx>
#include <Standard_OutOfMemory.hxx>
#include <cmath>
#include <cstddef>
#include <vector>

namespace FileBoxStep {
class ProjectionGrid {
    using Points = Extrema_Array2OfPOnSurfParams;
    using Point = Extrema_POnSurfParams;

    // 单元内的位置由两个方向各自的低端、高端或内部（0）组成。
    // 例如 U0|V1 表示左上角，V1 单独出现表示上边内部。
    enum : size_t { U0 = 1, U1 = 2, V0 = 4, V1 = 8, Precise = 16 };
    int rows = 0, cols = 0;
    size_t count = 0;
    std::vector<double> values;
    std::vector<size_t> sides;
    std::vector<unsigned char> chosen;
    std::vector<Point> exact, seeds;

    size_t index(int u, int v) const { return size_t(u - 1) * cols + (v - 1); }

    // 内部节点必须是四个相邻单元共同的选择，边上的点只需相邻两格。
    // 到最后一个相邻单元时再登记，边界之外没有邻居。翻转方向位就得到邻居内的同一点。
    bool minimum(int u, int v, size_t code) {
        const size_t k = index(u, v);
        chosen[k] = static_cast<unsigned char>(code);
        if (((code & U1) && u + 1 != rows) || ((code & V1) && v + 1 != cols)) return false;
        const bool left = (code & U0) && u > 1;
        const bool below = (code & V0) && v > 1;
        if (left && chosen[k - cols] != (code ^ (U0 | U1))) return false;
        if (below && chosen[k - 1] != (code ^ (V0 | V1))) return false;
        return !left || !below || chosen[k - cols - 1] == (code ^ (U0 | U1 | V0 | V1));
    }

    Point &node(Points &points, int u, int v) const {
        auto &p = points.ChangeValue(u, v);
        p.SetSqrDistance(values[5 * count + index(u, v)]);
        return p;
    }

public:
    void reset(const Points &points, int nu, int nv, double tolerance) {
        rows = nu;
        cols = nv;
        count = size_t(nu) * nv;
        if (count > values.max_size() / 6) throw Standard_OutOfMemory();
        values.assign(6 * count, 0.);
        sides.assign(2 * count, 0);
        chosen.resize(count);
        auto threshold = [tolerance](double d) { return d > tolerance ? d - tolerance : 0.; };
        for (int i = 1; i <= rows; ++i) {
            for (int j = 1; j <= cols; ++j) {
                const size_t k = index(i, j);
                const auto &p = points.Value(i, j).Value();
                values[k] = p.X();
                values[count + k] = p.Y();
                values[2 * count + k] = p.Z();
                if (i < rows)
                    values[3 * count + k] = threshold(p.SquareDistance(points.Value(i + 1, j).Value()));
                if (j < cols)
                    values[4 * count + k] = threshold(p.SquareDistance(points.Value(i, j + 1).Value()));
            }
        }
    }

    template<class Compute>
    void measure(Points &points, const gp_Pnt &query, Compute compute) {
        exact.clear();
        seeds.clear();
        const auto *x = values.data(), *y = x + count, *z = y + count;
        double *dist = values.data() + 5 * count;
        for (size_t k = 0; k < count; ++k)
            dist[k] = query.SquareDistance(gp_Pnt(x[k], y[k], z[k]));

        auto *u = sides.data(), *v = u + count;
        auto classify = [&](size_t step, size_t *side, const double *cut, size_t low, size_t high) {
            for (size_t k = 0; k < count - step; ++k) {
                const double d = dist[k] - dist[k + step];
                side[k] = cut[k] > 0. && std::abs(d) >= cut[k] && std::isfinite(d) ? (d > 0. ? high : low) : 0;
            }
        };
        classify(cols, u, x + 3 * count, U0, U1);
        classify(1, v, x + 4 * count, V0, V1);

        // 边内部的投影、重合端点和不确定值都由原算法求解。只保存这些边的完整结果。
        for (int i = 1; i <= rows; ++i) {
            for (int j = 1; j <= cols; ++j) {
                const size_t k = index(i, j);
                if (u[k] && v[k]) continue;
                auto solve = [&](bool alongU, size_t &side) {
                    const auto &a = node(points, i, j);
                    const auto &b = node(points, i + alongU, j + !alongU);
                    side = Precise + exact.size();
                    exact.push_back(compute(alongU, a, b));
                };
                if (!u[k] && i < rows) solve(true, u[k]);
                if (!v[k] && j < cols) solve(false, v[k]);
            }
        }
    }

    // 两组对边各自严格选择同一侧时，两条 U 边的解恰是同一条 V 边的两端。
    // 这条 V 边已通过距离差判定，故面外判定必定成立，四条边共同指向唯一最近角点。
    bool corner(Points &points, int u, int v) {
        const size_t k = index(u, v);
        const auto a = sides[k], b = sides[count + k];
        if ((a | b) >= Precise || a != sides[k + 1] || b != sides[count + k + cols]) return false;
        if (minimum(u, v, a | b)) seeds.push_back(node(points, u + (a == U1), v + (b == V1)));
        return true;
    }

    const Point &edge(Points &points, int u, int v, bool alongU) const {
        const size_t code = sides[index(u, v) + (alongU ? 0 : count)];
        if (code >= Precise) return exact[code - Precise];
        return node(points, u + (code == U1), v + (code == V1));
    }

    void select(int u, int v, const Point &point) {
        if (point.GetElementType() == Extrema_Face) {
            chosen[index(u, v)] = 0;
            seeds.push_back(point);
            return;
        }
        int i, j;
        point.GetIndices(i, j);
        const size_t du = point.GetElementType() == Extrema_UIsoEdge ? 0 : (i == u ? U0 : U1);
        const size_t dv = point.GetElementType() == Extrema_VIsoEdge ? 0 : (j == v ? V0 : V1);
        if (minimum(u, v, du | dv)) seeds.push_back(point);
    }

    const auto &starts() const { return seeds; }
};
} // namespace FileBoxStep
