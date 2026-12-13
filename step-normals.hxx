#pragma once

#include <Geom_Surface.hxx>
#include <GeomLib.hxx>
#include <Precision.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt2d.hxx>
#include <algorithm>
#include <cstddef>
#include <cstring>
#include <vector>

namespace FileBoxStep {
// 仅在同一面的细分检查内共享法线。插点后编号可能重用，仍按原始参数逐位核对。
class MeshNormals {
    struct Entry {
        int id = 0;
        double uv[2];
        gp_Dir normal;
    };
    Handle(Geom_Surface) surface;
    std::vector<Entry> entries;

public:
    MeshNormals(const Handle(Geom_Surface) &s, int count)
        : surface(s), entries(std::clamp(count, 0, 2048)) {}

    bool get(int id, const gp_XY &point, gp_Dir &normal) {
        auto estimate = [&] { return GeomLib::NormEstim(surface, point, Precision::Confusion(), normal) == 0; };
        if (entries.empty()) return estimate();
        Entry &e = entries[static_cast<std::size_t>(id) % entries.size()];
        const double uv[] = {point.X(), point.Y()};
        if (id > 0 && e.id == id && std::memcmp(e.uv, uv, sizeof(uv)) == 0) {
            normal = e.normal;
            return true;
        }
        if (!estimate()) return false;
        e.id = id;
        std::memcpy(e.uv, uv, sizeof(uv));
        e.normal = normal;
        return true;
    }
};
} // namespace FileBoxStep
