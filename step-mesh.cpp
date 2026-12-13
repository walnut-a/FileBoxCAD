#include "step-preview.hxx"
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepMesh_Triangulator.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <unordered_set>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Line.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Wire.hxx>
#include <algorithm>
#include <cmath>

namespace FileBoxStep {
// 每个进程只解析一个模型。将已完成的批次投到线框坐标系，不能触发补面或改写法线。
// 单块最多 8192 个三角形，预算耗尽时保留其余线框，完整网格不受限制。
class SurfacePreview {
    std::vector<float> vertices;
    std::unordered_multimap<const TopoDS_TShape *, TopoDS_Shape> instances;

    void flush() {
        emitSurface(vertices);
        vertices.clear();
    }

    void append(const TopoDS_Face &face) {
        TopLoc_Location location;
        const auto &mesh = BRep_Tool::Triangulation(face, location);
        if (mesh.IsNull() || size_t(mesh->NbTriangles()) + vertices.size() / 9 > remainingTriangles()) return;
        const auto &transform = location.Transformation();
        for (int i = 1; i <= mesh->NbTriangles(); ++i) {
            int a, b, c;
            mesh->Triangle(i).Get(a, b, c);
            if (face.Orientation() == TopAbs_REVERSED) std::swap(b, c);
            for (int n : {a, b, c}) {
                auto p = mesh->Node(n).Transformed(transform);
                vertices.insert(vertices.end(), {float(p.X()), float(p.Y()), float(p.Z())});
            }
            if (vertices.size() == surfaceBlock) flush();
        }
    }

public:
    void instance(const TopoDS_Shape &face) {
        if (instances.size() < remainingTriangles()) instances.emplace(face.TShape().get(), face);
    }

    void completed(const TopoDS_Shape &batch) {
        if (!remainingTriangles()) return;
        try {
            for (TopoDS_Iterator face(batch); face.More() && remainingTriangles(); face.Next()) {
                append(TopoDS::Face(face.Value()));
                const auto copies = instances.equal_range(face.Value().TShape().get());
                for (auto it = copies.first; it != copies.second && remainingTriangles(); ++it)
                    append(TopoDS::Face(it->second));
            }
            flush();
        } catch (const Standard_Failure &) {
            // 临时显示失败不能中断最终网格的补面和校验。
            vertices.clear();
        }
    }
};

// 控制点和构造几何可能远离实体。用实际面上的顶点限制误差，只允许提高精度。
static double deflection(const TopoDS_Shape &shape, double original, double ratio) {
    Bnd_Box bounds;
    for (TopExp_Explorer face(shape, TopAbs_FACE); face.More(); face.Next()) {
        for (TopExp_Explorer v(face.Current(), TopAbs_VERTEX); v.More(); v.Next()) {
            bounds.Add(BRep_Tool::Pnt(TopoDS::Vertex(v.Current())));
        }
    }
    if (bounds.IsVoid() || bounds.IsOpen()) return original;
    const auto span = bounds.CornerMax().XYZ() - bounds.CornerMin().XYZ();
    const double cap = (span.X() + span.Y() + span.Z()) * ratio / 3;
    return cap > Precision::Confusion() ? std::min(original, cap) : original;
}

// 原内核会在整个装配细分结束时统一释放工作内存。只拆互不共享边的面组，
// 保留同一套全局精度。单个连通件可以超过批次目标，不能强行切断共享边界。
void mesh(const TopoDS_Shape &shape, double original, double angle, double ratio) {
    constexpr size_t batchSize = 768;
    const double distance = deflection(shape, original, ratio);
    std::vector<TopoDS_Shape> faces;
    SurfacePreview preview;
    std::unordered_set<const TopoDS_TShape *> seen;
    for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next()) {
        const auto &face = it.Current();
        if (seen.insert(face.TShape().get()).second) faces.push_back(face);
        else preview.instance(face);
    }
    const uint32_t total = uint32_t(faces.size());
    if (!total) return;
    progress(Stage::Mesh, 0, total);
    Components connected(total);
    for (size_t i = 0; i < faces.size(); ++i) {
        for (TopExp_Explorer edge(faces[i], TopAbs_EDGE); edge.More(); edge.Next()) {
            connected.include(i, edge.Current());
        }
    }
    std::vector<std::vector<size_t>> groups(total);
    for (size_t i = 0; i < faces.size(); ++i) groups[connected.root(i)].push_back(i);

    BRep_Builder builder;
    TopoDS_Compound batch;
    builder.MakeCompound(batch);
    uint32_t pending = 0, completed = 0;
    auto flush = [&] {
        if (!pending) return;
        BRepMesh_IncrementalMesh mesher(batch, distance, false, angle, true);
        completed += pending;
        pending = 0;
        progress(Stage::Mesh, completed, total);
        preview.completed(batch);
        builder.MakeCompound(batch);
    };
    for (const auto &group : groups) {
        if (group.empty()) continue;
        if (pending + group.size() > batchSize) flush();
        for (size_t i : group) builder.Add(batch, faces[i]);
        pending += uint32_t(group.size());
    }
    flush();
}

static double area(const TopoDS_Face &face) {
    GProp_GProps properties;
    BRepGProp::SurfaceProperties(face, properties);
    return std::abs(properties.Mass());
}

static bool lineEnds(const TopoDS_Edge &edge, const TopoDS_Face &face, gp_Pnt2d &start, gp_Pnt2d &end) {
    double first, last;
    const auto curve = BRep_Tool::CurveOnSurface(edge, face, first, last);
    if (curve.IsNull()) return false;
    if (!curve->IsKind(STANDARD_TYPE(Geom2d_Line))) {
        auto spline = Handle(Geom2d_BSplineCurve)::DownCast(curve);
        if (spline.IsNull() || spline->Degree() != 1 || spline->NbPoles() != 2) return false;
    }
    start = curve->Value(first);
    end = curve->Value(last);
    return true;
}

bool collapsed(const TopoDS_Face &face) {
    // 必须同时有拓扑和面积证据。不能因为漏面很少或很小就交付残缺实体。
    TopExp_Explorer wires(face, TopAbs_WIRE);
    if (face.NbChildren() != 1 || !wires.More() || wires.Current().NbChildren() != 2 ||
        !(area(face) <= 1e-12)) return false;
    double u0, u1, v0, v1;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    if (!std::isfinite(u1 - u0) || !std::isfinite(v1 - v0) || u1 < u0 || v1 < v0) return false;
    if (std::min(u1 - u0, v1 - v0) <= 1e-10) return true;
    if (BRepAdaptor_Surface(face).GetType() != GeomAbs_Plane) return false;
    TopExp_Explorer edge(face, TopAbs_EDGE);
    gp_Pnt2d a, b, c, d;
    if (!edge.More() || !lineEnds(TopoDS::Edge(edge.Current()), face, a, b)) return false;
    edge.Next();
    if (!edge.More() || !lineEnds(TopoDS::Edge(edge.Current()), face, c, d)) return false;
    return (a.IsEqual(c, 1e-10) && b.IsEqual(d, 1e-10)) || (a.IsEqual(d, 1e-10) && b.IsEqual(c, 1e-10));
}

// 极窄的平面有时比边界顶点的容差还窄。沿实际曲线采样，不用顶点替代两条弧的端点。
// 只在闭合单环、没有孔、三角形数量与绕序均正确且面积相符时采用这个结果。
static Handle(Poly_Triangulation) planar(TopoDS_Face face, double size) {
    face.Orientation(TopAbs_FORWARD);
    TopExp_Explorer wires(face, TopAbs_WIRE);
    if (!wires.More() || face.NbChildren() != 1) return {};
    const auto wire = TopoDS::Wire(wires.Current());
    const auto plane = BRepAdaptor_Surface(face).Plane();
    const auto normal = plane.XAxis().Direction().Crossed(plane.YAxis().Direction());
    const auto expected = area(face);
    if (!(expected > 1e-12) || !std::isfinite(expected)) return {};
    NCollection_Vector<gp_XYZ> points;
    NCollection_List<TColStd_SequenceOfInteger> loops;
    auto &ids = loops.Append(TColStd_SequenceOfInteger());
    int seen = 0;
    gp_Pnt previous;
    double closure = 0;
    for (BRepTools_WireExplorer it(wire, face); it.More(); it.Next()) {
        const auto &edge = it.Current();
        const double tolerance = BRep_Tool::Tolerance(it.CurrentVertex()) + Precision::Confusion();
        BRepAdaptor_Curve curve(edge);
        GCPnts_QuasiUniformDeflection line(curve, std::max(Precision::Confusion(), size * 1e-6));
        if (!line.IsDone() || line.NbPoints() < 2 || points.Length() + line.NbPoints() > 4096) return {};
        for (int i = 1; i <= line.NbPoints(); ++i) {
            const auto p = line.Value(edge.Orientation() == TopAbs_REVERSED ? line.NbPoints() - i + 1 : i);
            if (plane.Distance(p) > BRep_Tool::Tolerance(edge) + Precision::Confusion()) return {};
            if (points.IsEmpty()) closure = tolerance;
            else if (i == 1 && previous.Distance(p) > tolerance) return {};
            previous = p;
            if (!points.IsEmpty() && (gp_Pnt(points.First()).IsEqual(p, Precision::Confusion()) ||
                                      gp_Pnt(points.Last()).IsEqual(p, Precision::Confusion()))) continue;
            ids.Append(points.Length());
            points.Append(p.XYZ());
        }
        ++seen;
    }
    if (seen != wire.NbChildren() || points.Length() < 3 || previous.Distance(points.First()) > closure) return {};
    BRepMesh_Triangulator builder(points, loops, normal);
    NCollection_List<Poly_Triangle> triangles;
    if (!builder.Perform(triangles) || triangles.Size() != points.Length() - 2) return {};
    Handle(Poly_Triangulation) mesh = new Poly_Triangulation(points.Length(), triangles.Size(), false);
    for (int i = 0; i < points.Length(); ++i) mesh->SetNode(i + 1, points.Value(i));
    int index = 0;
    double measured = 0;
    for (NCollection_List<Poly_Triangle>::Iterator it(triangles); it.More(); it.Next()) {
        const auto &t = it.Value();
        for (int j = 1; j <= 3; ++j) if (t(j) < 1 || t(j) > points.Length()) return {};
        const auto &p = points.Value(t(1) - 1);
        const auto cross = (points.Value(t(2) - 1) - p).Crossed(points.Value(t(3) - 1) - p);
        const double signedArea = cross.Dot(normal.XYZ()) / 2;
        if (!(signedArea > 0)) return {};
        measured += signedArea;
        mesh->SetTriangle(++index, t);
    }
    if (std::abs(measured - expected) > expected * 0.01) return {};
    return mesh;
}

Handle(Poly_Triangulation) retry(const TopoDS_Face &face, TopLoc_Location &location) {
    static int attempts = 0;
    if (attempts == 0) progress(Stage::Refine);
    if (++attempts > 1024 || collapsed(face)) return {};
    Bnd_Box bounds;
    BRepBndLib::Add(face, bounds, false);
    if (bounds.IsVoid() || bounds.IsOpen()) return {};
    const double size = std::sqrt(bounds.SquareExtent());
    if (!std::isfinite(size) || size <= Precision::Confusion()) return {};
    if (BRepAdaptor_Surface(face).GetType() == GeomAbs_Plane) {
        location = TopLoc_Location(); // BRepAdaptor_Curve 已应用了装配变换。
        return planar(face, size);
    }
    // 复制拓扑后局部细分。不要清除相邻面已经生成的共享边界或改变原始面色键。
    for (double factor : {0.002, 0.00025}) {
        BRepBuilderAPI_Copy copy(face, false, false);
        const auto local = TopoDS::Face(copy.Shape());
        BRepTools::Clean(local, true);
        BRepMesh_IncrementalMesh mesher(local, std::max(1e-6, size * factor), false, 0.35, false);
        const auto mesh = BRep_Tool::Triangulation(local, location);
        if (!mesh.IsNull() && mesh->NbNodes() && mesh->NbTriangles()) return mesh;
    }
    return {};
}
} // namespace FileBoxStep
