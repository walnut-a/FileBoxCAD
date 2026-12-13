#include "step-preview.hxx"
#include <BRepMesh_Triangulator.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Line.hxx>
#include <Geom_Plane.hxx>
#include <Precision.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Wire.hxx>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <unordered_set>
#include <vector>

namespace FileBoxStep {
bool enabled = false;
bool singleRoot = false;
std::streambuf *input = nullptr;
static FILE *output = nullptr;
static size_t remaining = 0;
static std::unordered_set<const TopoDS_TShape *> labeled;

void begin(FILE *stream, std::streambuf &source, uint32_t size) {
    input = &source;
    enabled = size != 0;
    output = stream;
    remaining = 0;
    if (enabled) progress(Stage::Read, 0, size);
}

size_t remainingTriangles() { return remaining; }

void emitSurface(const std::vector<float> &vertices) {
    if (vertices.empty() || vertices.size() % 9 || vertices.size() > surfaceBlock || vertices.size() / 9 > remaining ||
        !std::all_of(vertices.begin(), vertices.end(), [](float x) { return std::isfinite(x); })) return;
    remaining -= vertices.size() / 9;
    const uint32_t bytes = uint32_t(vertices.size() * sizeof(float));
    fwrite("FBS1", 1, 4, output);
    fwrite(&bytes, sizeof(bytes), 1, output);
    fwrite(vertices.data(), 1, bytes, output);
    fflush(output);
}

void progress(Stage stage, uint32_t completed, uint32_t total) {
    if (!output) return;
    const uint32_t payload[] = {uint32_t(stage), completed, total};
    fwrite("FBP1", 1, 4, output);
    fwrite(payload, sizeof(payload), 1, output);
    fflush(output);
}

void indexLabel(const TopoDS_Shape &shape) {
    if (!shape.IsNull()) labeled.insert(shape.TShape().get());
}

bool hasLabel(const TopoDS_Shape &shape) {
    return labeled.count(shape.TShape().get()) != 0;
}

// 复用线框里已采样的边界。只取平面，保留内环，绝不把临时三角形写回 OCCT。
struct OutlineEdges {
    const TopTools_IndexedMapOfShape &edges;
    const std::vector<float> &lines;
    const std::vector<int> &offsets;

    gp_XYZ point(int i) const { return {lines[i], lines[i + 1], lines[i + 2]}; }

    double span(const TopoDS_Shape &face) const {
        Bnd_Box box;
        int count = 0;
        for (TopExp_Explorer it(face, TopAbs_EDGE); it.More(); it.Next()) {
            const int k = edges.FindIndex(it.Current());
            if (!k || offsets[k] == offsets[k + 1]) return 0.;
            count += (offsets[k + 1] - offsets[k]) / 6;
            if (count > 1024) return 0.;
            for (int i = offsets[k]; i < offsets[k + 1]; i += 3) box.Add(gp_Pnt(point(i)));
        }
        if (count < 3 || box.IsOpen()) return 0.;
        const auto d = box.CornerMax().XYZ() - box.CornerMin().XYZ();
        return d.X() * d.Y() + d.Y() * d.Z() + d.Z() * d.X();
    }

    void fill(const TopoDS_Face &face, std::vector<float> &result) const {
        NCollection_Vector<gp_XYZ> points;
        NCollection_List<TColStd_SequenceOfInteger> loops;
        const auto plane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(face))->Pln();
        double area = 0;
        gp_XYZ normal;
        for (TopoDS_Iterator it(face); it.More(); it.Next()) {
            const auto &wire = TopoDS::Wire(it.Value());
            auto &ids = loops.Append(TColStd_SequenceOfInteger());
            gp_XYZ start, previous, cross;
            int count = 0;
            // 线框按曲线参数递增存储，遍历环时还原各条边的方向。
            for (BRepTools_WireExplorer edge(wire); edge.More(); edge.Next()) {
                const int k = edges.FindIndex(edge.Current());
                if (!k) return;
                const int d = edge.Current().Orientation() == TopAbs_REVERSED ? -3 : 3;
                int i = d > 0 ? offsets[k] : offsets[k + 1] - 3;
                for (int n = (offsets[k + 1] - offsets[k]) / 6; n; --n, i += d * 2) {
                    const auto p = point(i);
                    if (ids.IsEmpty()) start = p;
                    else if ((previous - p).SquareModulus() > 1e-6) return;
                    if (plane.Distance(gp_Pnt(p)) > 0.001) return;
                    previous = point(i + d);
                    cross += (p - start).Crossed(previous - start);
                    ids.Append(points.Length());
                    points.Append(p);
                }
                ++count;
            }
            if (count != wire.NbChildren() || ids.Length() < 3 || (previous - start).SquareModulus() > 1e-6) return;
            if (loops.Size() == 1) {
                normal = cross;
                area = normal.Modulus();
            } else {
                if (normal.Dot(cross) >= 0.) return;
                area -= cross.Modulus();
            }
        }
        // 验证有孔多边形的三角形数量和投影面积。不确定的面仍然只显示线框。
        const int expected = points.Length() + 2 * loops.Size() - 4;
        if (!(area > 1e-10) || expected <= 0 || result.size() + 9 * expected > surfaceBlock) return;
        BRepMesh_Triangulator builder(points, loops, gp_Dir(normal));
        NCollection_List<Poly_Triangle> triangles;
        if (!builder.Perform(triangles) || triangles.Size() != expected) return;
        double measured = 0;
        for (const auto &tri : triangles) {
            const auto &a = points(tri(1) - 1), &b = points(tri(2) - 1), &c = points(tri(3) - 1);
            measured += (b - a).Crossed(c - a).Modulus();
        }
        if (std::abs(area - measured) > area * 1e-4) return;
        for (const auto &tri : triangles) {
            for (int i = 1; i <= 3; ++i) {
                const auto &p = points(tri(i) - 1);
                result.insert(result.end(), {float(p.X()), float(p.Y()), float(p.Z())});
            }
        }
    }

    void showPlanes(const TopoDS_Shape &root) const {
        struct Panel { TopoDS_Face face; double size; };
        std::vector<Panel> panels;
        for (TopExp_Explorer it(root, TopAbs_FACE); it.More(); it.Next()) {
            const auto &face = TopoDS::Face(it.Current());
            TopLoc_Location loc;
            const auto &surface = BRep_Tool::Surface(face, loc);
            if (surface.IsNull() || !surface->IsKind(STANDARD_TYPE(Geom_Plane))) continue;
            if (double size = span(face); size > 0.) panels.push_back({face, size});
        }
        // 限制首批工作量。按包围盒投影面积之和排序，让外壳先于螺钉出现。
        std::stable_sort(panels.begin(), panels.end(), [](const Panel &a, const Panel &b) { return a.size > b.size; });
        std::vector<float> vertices;
        for (size_t i = 0; i < panels.size() && i < 128 && vertices.size() < surfaceBlock; ++i) {
            if (panels[i].size < panels.front().size * 0.002) break;
            try {
                fill(panels[i].face, vertices);
            } catch (const Standard_Failure &) {
                // 尚未修复的边界可能不闭合，跳过这一面。
            }
        }
        emitSurface(vertices);
    }
};

void outline(const TopoDS_Shape &root) {
    if (!output || root.IsNull()) return;
    try {
        // 只取实体/曲面的实际边界。按位置去重，保留同一零件的不同实例，不画构造线。
        constexpr size_t limit = 24 * 1024 * 1024 / (6 * sizeof(float));
        TopTools_IndexedMapOfShape edges;
        for (TopExp_Explorer it(root, TopAbs_FACE); it.More(); it.Next()) {
            TopExp::MapShapes(it.Current(), TopAbs_EDGE, edges);
            if (edges.Extent() > int(limit)) return;
        }
        std::vector<float> lines;
        const char *mode = std::getenv("FILEBOX_CAD_SURFACES");
        const bool shade = enabled && mode && !std::strcmp(mode, "1");
        std::vector<int> offsets(shade ? edges.Extent() + 2 : 0);
        lines.reserve(std::min<size_t>(edges.Extent() * 3, limit) * 6);
        for (int k = 1; k <= edges.Extent(); ++k) {
            if (shade) offsets[k] = int(lines.size());
            const auto &edge = TopoDS::Edge(edges(k));
            if (BRep_Tool::Degenerated(edge)) continue;
            double first, last;
            TopLoc_Location location;
            const auto &curve = BRep_Tool::Curve(edge, location, first, last);
            if (curve.IsNull() || !std::isfinite(last - first) || last <= first ||
                Precision::IsInfinite(first) || Precision::IsInfinite(last)) continue;
            int steps = 8;
            if (curve->IsKind(STANDARD_TYPE(Geom_Line))) steps = 1;
            else if (curve->IsKind(STANDARD_TYPE(Geom_Circle))) {
                steps = int(std::clamp(std::ceil((last - first) * 6), 2., 64.));
            } else if (auto spline = Handle(Geom_BSplineCurve)::DownCast(curve)) {
                steps = spline->Degree() == 1 && spline->NbPoles() == 2 ? 1 : std::clamp(spline->NbPoles(), 6, 48);
            }
            if (lines.size() / 6 + steps > limit) return;
            const auto &transform = location.Transformation();
            auto a = curve->Value(first).Transformed(transform);
            for (int i = 1; i <= steps; ++i) {
                const auto b = curve->Value(first + (last - first) * i / steps).Transformed(transform);
                if (!a.IsEqual(b, Precision::Confusion())) {
                    lines.insert(lines.end(), {float(a.X()), float(a.Y()), float(a.Z()), float(b.X()), float(b.Y()), float(b.Z())});
                }
                a = b;
            }
        }
        if (lines.empty() || !std::all_of(lines.begin(), lines.end(), [](float x) { return std::isfinite(x); })) return;
        const uint32_t length = uint32_t(lines.size() * sizeof(float));
        fwrite("FBW1", 1, 4, output);
        fwrite(&length, 4, 1, output);
        fwrite(lines.data(), 1, length, output);
        fflush(output);
        if (shade) {
            remaining = 8 * 1024 * 1024 / (9 * sizeof(float));
            offsets.back() = int(lines.size());
            OutlineEdges{edges, lines, offsets}.showPlanes(root);
        }
    } catch (const Standard_Failure &) {
        // 个别边尚无可求值的三维曲线。继续走完整的 ShapeFix 和曲面细分。
    }
}
} // namespace FileBoxStep
