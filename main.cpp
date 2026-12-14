// FileBoxCAD 独立解析器。使用 occt-import-js 导入器，输出 FBM2 网格。
#ifdef OCCT_STATIC_BUILD
#include "step-preview.hxx"
#endif
#include "importer-brep.hpp"
#include "importer-step.hpp"
#include "importer-utils.hpp"
#include "mesh-part.hxx"
#include <NCollection_DataMap.hxx>
#include <OSD_Parallel.hxx>
#include <OSD_ThreadPool.hxx>
#include <Quantity_Color.hxx>
#include <Standard_Version.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TDF_ChildIterator.hxx>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <sys/stat.h>
#include <unistd.h>

static_assert(OCC_VERSION_MAJOR == 7 && OCC_VERSION_MINOR == 9, "Check mesh cache version before changing OCCT");
constexpr size_t MiB = 1024 * 1024;
constexpr size_t outputLimit = 150 * MiB;

// 与 Resources/Preview3D/worker.js 中的 resolveAdaptiveParams 保持一致，单位为毫米。
static ImportParams parameters(size_t size) {
    ImportParams p;
    p.linearDeflection = size > 25 * MiB ? 0.0045 : size > 8 * MiB ? 0.0032 : size > 2 * MiB ? 0.0022 : 0.0015;
    p.angularDeflection = size > 25 * MiB ? 0.72 : size > 8 * MiB ? 0.65 : size > 2 * MiB ? 0.55 : 0.5;
    return p;
}

struct Colors {
    bool enabled = false;
    NCollection_DataMap<TopoDS_Shape, Color, TopTools_ShapeMapHasher> faces;

    const Color *find(const Face &face) const {
        if (faces.IsEmpty()) return nullptr;
        const auto &shape = static_cast<const OcctFace &>(face).Topology();
        if (const auto *color = faces.Seek(shape)) return color;
        // 装配实例带有位移，面色可能只标在未移动的零件定义上。
        if (!shape.Location().IsIdentity()) return faces.Seek(shape.Located(TopLoc_Location()));
        return nullptr;
    }
};

#ifdef OCCT_STATIC_BUILD
// 大 STEP 只保留一个可复用的输入块。读到最初 fstat 的长度即停止，
// 避免并发追加绕过大小上限。首块已经读入并检查过压缩文件标记。
class StepInput final : public std::streambuf {
    std::vector<uint8_t> &buffer;
    const size_t total;
    size_t loaded;

    int_type underflow() override {
        if (loaded == total) return traits_type::eof();
        const size_t count = std::min(total - loaded, buffer.size());
        if (fread(buffer.data(), 1, count, stdin) != count) {
            failed = true;
            return traits_type::eof();
        }
        loaded += count;
        // 每 4 MiB 最多一次通知，最后一块读完马上切到实体解析。
        if (loaded == total || (loaded % (4 * MiB) == 0 && total - loaded >= buffer.size())) {
            FileBoxStep::progress(FileBoxStep::Stage::Read, uint32_t(loaded), uint32_t(total));
        }
        setg(eback(), eback(), eback() + count);
        return traits_type::to_int_type(*gptr());
    }

public:
    bool failed = false;

    StepInput(std::vector<uint8_t> &bytes, size_t size) : buffer(bytes), total(size), loaded(bytes.size()) {
        char *first = reinterpret_cast<char *>(bytes.data());
        setg(first, first, first + bytes.size());
    }
};
#endif

class StepReader : public ImporterStep {
public:
    void indexColors(Colors &index) const {
        TDF_LabelSequence colors;
        colorTool->GetColors(colors);
        index.enabled = !colors.IsEmpty();
#ifdef OCCT_STATIC_BUILD
        if (!index.enabled && !FileBoxStep::enabled) return;
#else
        if (!index.enabled) return;
#endif
        // 顺序与导入器的 GetLabelColorNoRef 保持一致。
        for (TDF_ChildIterator it(shapeTool->Label(), true); it.More(); it.Next()) {
            TopoDS_Shape shape;
            if (!shapeTool->GetShape(it.Value(), shape) || shape.IsNull()) continue;
#ifdef OCCT_STATIC_BUILD
            // 无标签的嵌套壳体不需要逐个遍历整份装配来查找名称与颜色。
            if (FileBoxStep::enabled) FileBoxStep::indexLabel(shape);
#endif
            if (!index.enabled || shape.ShapeType() != TopAbs_FACE) continue;
            Quantity_Color color;
            for (auto type : {XCAFDoc_ColorSurf, XCAFDoc_ColorCurv, XCAFDoc_ColorGen}) {
                if (colorTool->GetColor(it.Value(), type, color)) {
                    index.faces.Bind(shape, Color(color.Red(), color.Green(), color.Blue()));
                    break;
                }
            }
        }
    }
};

// 只编码 FBM2 包头需要的 UTF-8 名称、颜色和整数。
static std::string quotedName(const std::string &name) {
    std::string encoded = "\"";
    encoded.reserve(name.size() + 2);
    constexpr char hex[] = "0123456789abcdef";
    for (size_t i = 0; i < name.size();) {
        const auto c = static_cast<unsigned char>(name[i++]);
        if (c < 0x20) {
            encoded += "\\u00";
            encoded += hex[c >> 4];
            encoded += hex[c & 15];
        } else if (c < 0x80) {
            if (c == '\\' || c == '"') encoded += '\\';
            encoded += char(c);
        } else {
            // 拒绝截断、过长编码、代理项及 Unicode 范围以外的码点。
            const size_t n = c < 0xe0 ? 1 : c < 0xf0 ? 2 : 3;
            if (c < 0xc2 || c > 0xf4 || n > name.size() - i) throw std::runtime_error("Invalid UTF-8");
            const auto next = static_cast<unsigned char>(name[i]);
            if ((c == 0xe0 && next < 0xa0) || (c == 0xed && next >= 0xa0) ||
                (c == 0xf0 && next < 0x90) || (c == 0xf4 && next > 0x8f)) throw std::runtime_error("Invalid UTF-8");
            for (size_t j = 0; j < n; ++j) {
                if ((name[i + j] & 0xc0) != 0x80) throw std::runtime_error("Invalid UTF-8");
            }
            encoded.append(name, i - 1, n + 1);
            i += n;
        }
    }
    encoded += '"';
    return encoded;
}

static std::string rgb(const Color &c) {
    std::string s = "[";
    for (double x : {c.r, c.g, c.b}) {
        char buf[64];
        const auto result = std::to_chars(buf, buf + sizeof(buf), x);
        if (!std::isfinite(x) || result.ec != std::errc{}) throw std::runtime_error("Invalid color");
        if (s.size() > 1) s += ',';
        s.append(buf, result.ptr);
    }
    s += ']';
    return s;
}

using FileBoxMesh::Part;

class Scene {
    std::vector<Part> parts;
    std::string metadata = "{\"unit\":\"mm\",\"meshes\":[";
    size_t bytes = 0;
    const Colors &colors;

    void append(const Mesh &mesh) {
        Part part;
        std::string faces = "[";
        // 当前零件只计实际保留的数组。遇到坏法线后，清空的整组法线不再占用输出预算。
        auto exceedsLimit = [&](size_t extra) {
            return bytes + part.byteSize() + extra + faces.size() + metadata.size() > outputLimit;
        };
        auto add = [&](auto &values, auto x, auto y, auto z) {
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) throw std::runtime_error("Invalid mesh");
            if (exceedsLimit(3 * sizeof(x))) throw std::runtime_error("Invalid mesh size");
            values.insert(values.end(), {x, y, z});
        };
        mesh.EnumerateFaces([&](const Face &face) {
            const auto first = part.indices.size() / 3;
            const auto base = uint32_t(part.positions.size() / 3);
            face.EnumerateVertices([&](float x, float y, float z) { add(part.positions, x, y, z); });
            face.EnumerateNormals([&](float x, float y, float z) {
                part.addNormal(x, y, z);
                if (exceedsLimit(0)) throw std::runtime_error("Invalid mesh size");
            });
            face.EnumerateTriangles([&](uint32_t a, uint32_t b, uint32_t c) {
                add(part.indices, base + a, base + b, base + c);
            });

            // OCCT 可能只漏掉一个面。整次交回 Web，避免预览和缓存残缺的实体。
            if (first == part.indices.size() / 3) {
#ifdef OCCT_STATIC_BUILD
                if (FileBoxStep::enabled && FileBoxStep::collapsed(static_cast<const OcctFace &>(face).Topology())) return;
#endif
                throw std::runtime_error("Unmeshed CAD face");
            }
            if (const auto *color = colors.find(face)) {
                if (faces.size() > 1) faces += ',';
                faces += "{\"first\":" + std::to_string(first) + ",\"last\":" + std::to_string(part.indices.size() / 3 - 1)
                    + ",\"color\":" + rgb(*color) + "}";
            }
        });
        if (part.positions.empty() || part.indices.empty()) return;
        part.finishNormals();
        bytes += part.byteSize();
        Color color;
        const auto tint = colors.enabled && mesh.GetColor(color) ? rgb(color) : "null";
        if (!parts.empty()) metadata += ',';
        metadata += "{\"name\":" + quotedName(mesh.GetName()) + ",\"color\":" + tint
            + ",\"posLen\":" + std::to_string(part.positions.size()) + ",\"normLen\":" + std::to_string(part.normals.size())
            + ",\"idxLen\":" + std::to_string(part.indices.size()) + ",\"colLen\":0,\"brep_faces\":";
        metadata += faces;
        metadata += "]}";
        if (metadata.size() + bytes + 13 > outputLimit) throw std::runtime_error("Invalid mesh size");
        parts.push_back(std::move(part));
    }

public:
    explicit Scene(const Colors &index) : colors(index) {}

    void visit(const NodePtr &node) {
        if (node->IsMeshNode()) node->EnumerateMeshes([&](const Mesh &mesh) { append(mesh); });
        for (const auto &child : node->GetChildren()) visit(child);
    }

    bool write(FILE *out) {
        metadata += "]}";
        if (parts.empty() || metadata.size() + bytes + 11 > outputLimit) return false;
        const uint32_t length = uint32_t(metadata.size());
        fwrite("FBM2", 1, 4, out);
        fwrite(&length, 4, 1, out);
        fwrite(metadata.data(), 1, length, out);
        fwrite("\0\0\0", 1, (4 - length % 4) % 4, out);
        for (const auto &part : parts) {
            fwrite(part.positions.data(), 4, part.positions.size(), out);
            fwrite(part.normals.data(), 4, part.normals.size(), out);
            fwrite(part.indices.data(), 4, part.indices.size(), out);
        }
        return fflush(out) == 0 && !ferror(out);
    }
};

int main(int argc, char **argv) {
    try {
        struct stat st;
        bool stream = false;
#ifdef OCCT_STATIC_BUILD
        stream = argc == 3 && !strcmp(argv[2], "--progress") && !strcmp(argv[1], "step");
#endif
        if ((!stream && argc != 2) || fstat(STDIN_FILENO, &st) || !S_ISREG(st.st_mode) ||
            st.st_size < 4 || st.st_size > 256 * MiB) return 1;
        // OCCT 的诊断信息不能混入二进制输出。
        FILE *out = fdopen(dup(STDOUT_FILENO), "wb");
        if (!out || dup2(STDERR_FILENO, STDOUT_FILENO) == -1) return 1;
        const size_t size = st.st_size;
        size_t initial = size;
#ifdef OCCT_STATIC_BUILD
        const bool largeStep = !strcmp(argv[1], "step") && size > 8 * MiB;
        if (largeStep) initial = 64 * 1024;
#endif
        std::vector<uint8_t> bytes(initial);
#ifdef OCCT_STATIC_BUILD
        StepInput input(bytes, size);
        // 中等单件只借用分批修复前的线框。保留原有的文档导入和细分方式。
        if (largeStep || (stream && size > 512 * 1024))
            FileBoxStep::begin(stream ? out : nullptr, input, largeStep ? uint32_t(size) : 0);
#endif
        if (fread(bytes.data(), 1, bytes.size(), stdin) != bytes.size()) return 1;
        if (bytes[0] == 0x1f || (bytes[0] == 'P' && bytes[1] == 'K')) return 1;

        // 小文件的并行细分很短，唤醒所有核心开销更大。大件保留 OCCT 的默认并行度。
        if (size <= 128 * 1024) {
            OSD_ThreadPool::DefaultPool(std::min(4, OSD_Parallel::NbLogicalProcessors()));
        }
        std::unique_ptr<Importer> importer;
        if (!strcmp(argv[1], "step")) importer = std::make_unique<StepReader>();
        else if (!strcmp(argv[1], "brep")) importer = std::make_unique<ImporterBrep>();
        else return 1;

        // 导入器在遍历根节点时才读取细分参数，需保留到遍历结束。
        const auto params = parameters(size);
        if (importer->LoadFile(bytes, params) != Importer::Result::Success) return 1;
#ifdef OCCT_STATIC_BUILD
        if (input.failed) return 1;
#endif
        Colors colors;
        if (const auto *step = dynamic_cast<StepReader *>(importer.get())) step->indexColors(colors);
        Scene scene(colors);
        scene.visit(importer->GetRootNode());
#ifdef OCCT_STATIC_BUILD
        FileBoxStep::progress(FileBoxStep::Stage::Pack);
#endif
        return scene.write(out) ? 0 : 1;
    } catch (...) {
        return 1;
    }
}
