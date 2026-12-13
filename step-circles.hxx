#pragma once

#include <BRepMesh_CircleInspector.hxx>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace FileBoxStep {
// 复用 OCCT 的 Cell 坐标转换和 Inspect 判定，只改变候选编号的存放方式。
class CircleGrid : private IMeshData::CircleCellFilter {
    using Base = IMeshData::CircleCellFilter;
    struct Entry {
        int id;
        std::uint32_t order;
    };
    struct Span {
        Entry entry;
        int x0, y0, x1, y1;
    };
    std::unordered_map<std::uint64_t, std::vector<Entry>> cells;
    std::vector<Span> spans;
    std::uint32_t order = 0;
    bool appendOnly = false;

    static std::uint64_t key(int x, int y) {
        return (std::uint64_t(std::uint32_t(x)) << 32) | std::uint32_t(y);
    }

public:
    using Base::Base;

    template<class Size>
    void Reset(Size &size, const Handle(NCollection_IncAllocator) &arena, bool mesh = false) {
        Base::Reset(size, arena);
        cells.clear();
        spans.clear();
        order = 0;
        appendOnly = mesh;
    }

    void Add(int id, const gp_XY &lo, const gp_XY &hi) {
        if (!appendOnly) return Base::Add(id, lo, hi);
        Cell first(lo, myCellSize), last(hi, myCellSize);
        const int x0 = first.index[0], y0 = first.index[1], x1 = last.index[0], y1 = last.index[1];
        if (x1 < x0 || y1 < y0) return;

        const Entry entry{id, ++order};
        // 大圆只记一次覆盖范围。每个索引最多检查 512 条共享记录，满后仍按原格存放。
        const auto width = std::int64_t(x1) - x0 + 1, height = std::int64_t(y1) - y0 + 1;
        if (width > 16 / height && spans.size() < 512) {
            spans.push_back({entry, x0, y0, x1, y1});
            return;
        }
        for (std::int64_t y = y0; y <= y1; ++y)
            for (std::int64_t x = x0; x <= x1; ++x)
                cells[key(x, y)].push_back(entry);
    }

    void Inspect(const gp_XY &point, BRepMesh_CircleInspector &selector) {
        if (!appendOnly) return Base::Inspect(point, selector);
        Cell cell(point, myCellSize);
        const int x = cell.index[0], y = cell.index[1];

        // 旧链表按插入倒序遍历。初始三角形来自集合，不能用编号推断先后。
        // AddElement 只追加，已删编号不会复活，可以从所有格共享的列表中剔除。
        auto i = spans.size(), end = i;
        auto visitSpans = [&](std::uint32_t after) {
            while (i && spans[i - 1].entry.order > after) {
                const Span &s = spans[--i];
                if (selector.Circle(s.entry.id).Radius() < 0.) continue;
                if (s.x0 <= x && x <= s.x1 && s.y0 <= y && y <= s.y1)
                    selector.Inspect(s.entry.id);
                --end;
                if (end != i) spans[end] = s;
            }
        };
        auto found = cells.find(key(x, y));
        if (found != cells.end()) {
            auto &list = found->second;
            auto pos = list.size();
            for (auto j = pos; j-- > 0;) {
                const Entry entry = list[j];
                visitSpans(entry.order);
                if (selector.Inspect(entry.id) == CellFilter_Purge) continue;
                --pos;
                if (pos != j) list[pos] = entry;
            }
            if (pos) list.erase(list.begin(), list.begin() + pos);
        }
        visitSpans(0);
        if (end) spans.erase(spans.begin(), spans.begin() + end);
    }
};
}
