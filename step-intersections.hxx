// 仅用于独立预览内核。沿用 OCCT 的包围盒、容差和精确求交，只复用内层折线的线段。
#pragma once
#include <Intf_Polygon2d.hxx>
#include <gp_Pnt2d.hxx>
#include <algorithm>
#include <cmath>
#include <vector>

namespace FileBoxStep {
template<class Intersect>
bool intersections(const Intf_Polygon2d &a, const Intf_Polygon2d &b, int n, int m,
                   bool self, Intersect intersect) {
    // 短折线直接遍历。限制额外内存，超长输入仍走原实现。
    constexpr int block = 16;
    if (n < 3 || m < block || m > 4096) return false;
    const double da = a.DeflectionOverEstimation(), db = b.DeflectionOverEstimation();
    if (!std::isfinite(da) || !std::isfinite(db)) return false;

    struct Segment {
        gp_Pnt2d start, end;
        Bnd_Box2d box;

        void load(const Intf_Polygon2d &poly, int index, double tolerance) {
            poly.Segment(index, start, end);
            box.Add(start);
            box.Add(end);
            box.Enlarge(tolerance);
        }
    };
    std::vector<Segment> segments(m);
    std::vector<Bnd_Box2d> bounds((m + block - 1) / block);
    for (int j = 0; j < m; ++j) {
        auto &s = segments[j];
        s.load(b, j + 1, db);
        if (!std::isfinite(s.start.X()) || !std::isfinite(s.start.Y()) ||
            !std::isfinite(s.end.X()) || !std::isfinite(s.end.Y())) return false;
        bounds[j / block].Add(s.box);
    }

    for (int i = 1; i <= n; ++i) {
        Segment current;
        if (!self) current.load(a, i, da);
        const auto &p = self ? segments[i - 1] : current;
        if (b.Bounding().IsOut(p.box)) continue;

        // 自交从下一段开始。仅跳过整块包围盒都不重叠的段，命中时仍按原顺序逐对判定。
        const int first = self ? i : 0;
        for (int base = first / block * block; base < m; base += block) {
            if (p.box.IsOut(bounds[base / block])) continue;
            const int end = std::min(m, base + block);
            for (int j = std::max(first, base); j < end; ++j) {
                const auto &q = segments[j];
                if (!p.box.IsOut(q.box)) intersect(i, j + 1, p.start, p.end, q.start, q.end);
            }
        }
    }
    return true;
}
} // namespace FileBoxStep
