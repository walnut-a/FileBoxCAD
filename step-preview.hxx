// 仅链接到独立版 FileBoxCAD。一个进程只导入一份文件，退出时释放整个 OCCT 文档。
#pragma once
#include <Poly_Triangulation.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS_Face.hxx>
#include <cstdint>
#include <cstdio>
#include <numeric>
#include <streambuf>
#include <unordered_map>
#include <vector>

namespace FileBoxStep {
enum class Stage : uint32_t { Read = 1, Structure, Repair, Assembly, Mesh, Pack, Refine };
extern bool enabled;
extern bool singleRoot;
extern std::streambuf *input;
void begin(FILE *stream, std::streambuf &source, uint32_t size);
void progress(Stage stage, uint32_t completed = 0, uint32_t total = 0);
void outline(const TopoDS_Shape &root);
constexpr size_t surfaceBlock = 8192 * 9; // 一批最多 8192 个三角形，288 KiB。
size_t remainingTriangles();
void emitSurface(const std::vector<float> &vertices);
void indexLabel(const TopoDS_Shape &shape);
bool hasLabel(const TopoDS_Shape &shape);
void mesh(const TopoDS_Shape &shape, double original, double angle, double ratio);
Handle(Poly_Triangulation) retry(const TopoDS_Face &face, TopLoc_Location &location);
bool collapsed(const TopoDS_Face &face);

// 只在共享同一底层拓扑时合并任务。位置不同的实例也可能写入同一个 TShape。
class Components {
    std::vector<size_t> parent;
    std::unordered_map<const TopoDS_TShape *, size_t> owners;

public:
    explicit Components(size_t count) : parent(count) {
        std::iota(parent.begin(), parent.end(), 0);
    }

    size_t root(size_t i) {
        while (parent[i] != i) i = parent[i] = parent[parent[i]];
        return i;
    }

    void include(size_t i, const TopoDS_Shape &shape) {
        auto entry = owners.emplace(shape.TShape().get(), i);
        if (!entry.second) parent[root(i)] = root(entry.first->second);
    }
};
} // namespace FileBoxStep
