// OCCT 7.9.1 的 StepFile 专用。只识别当前 Flex 页内、空名称的二维或三维点和方向。
// 输入以 Flex 的两个 NUL 结束。确认整条语句后才调用 step.yacc 的原有动作。
#pragma once

#include "step-tokens.hxx"
#include <StepData_StepReaderTool.hxx>
#include <StepFile_ReadData.hxx>
#include <StepGeom_CartesianPoint.hxx>
#include <TCollection_HAsciiString.hxx>
#include <cmath>
#include <cstring>
#include <memory>
#include <vector>

// 与普通 ReadReal 共用同一个十进制转换，保留长数字、符号和科学计数法的舍入。
double fileboxStepReal(const char *text);

namespace FileBoxStep {
// 只对当前 AP214 文件生效。按解析器的记录序号分块，STEP 的 #编号仍由 OCCT 解析。
class CartesianPoints {
    using Point = Handle(StepGeom_CartesianPoint);
    static constexpr size_t block = 1024;
    std::vector<std::unique_ptr<Point[]>> pages;

public:
    void add(size_t index, const double xyz[3]) {
        if (pages.size() <= index / block) pages.resize(index / block + 1);
        auto &page = pages[index / block];
        if (!page) page = std::make_unique<Point[]>(block);
        auto &point = page[index % block];
        point = new StepGeom_CartesianPoint;
        point->Init3D(new TCollection_HAsciiString, xyz[0], xyz[1], xyz[2]);
    }

    const Point &get(size_t index) const {
        static const Point empty;
        if (index / block >= pages.size() || !pages[index / block]) return empty;
        return pages[index / block][index % block];
    }
};

class PointReader final : public StepData_StepReaderTool {
    const CartesianPoints &points;

public:
    PointReader(const Handle(StepData_StepReaderData) &data, const Handle(StepData_Protocol) &protocol,
                const CartesianPoints &source) : StepData_StepReaderTool(data, protocol), points(source) {}

    bool Recognize(int i, Handle(Interface_Check) &check, Handle(Standard_Transient) &entity) override {
        const auto &point = points.get(i);
        if (point.IsNull()) return StepData_StepReaderTool::Recognize(i, check, entity);
        entity = point;
        return true;
    }

    bool AnalyseRecord(int i, const Handle(Standard_Transient) &entity, Handle(Interface_Check) &check) override {
        if (!entity.IsNull() && points.get(i) == entity) return true;
        return StepData_StepReaderTool::AnalyseRecord(i, entity, check);
    }
};

inline char *coordinate(char *start, StepFile_ReadData &data, CartesianPoints *points = nullptr, int *line = nullptr) {
    char *p = start;
    if (*p != '#' || tokenRule(p) != entity) return nullptr;
    const int idLength = int(p - start);
    int breaks = 0;
    auto skipSpace = [&] {
        while (space(*p)) {
            breaks += *p == '\n';
            ++p;
        }
    };
    skipSpace();
    if (*p != '=') return nullptr;
    ++p;
    skipSpace();
    const char *name = p;
    constexpr char point[] = "CARTESIAN_POINT";
    constexpr char direction[] = "DIRECTION";
    if (std::strncmp(p, point, sizeof(point) - 1) == 0) p += sizeof(point) - 1;
    else if (std::strncmp(p, direction, sizeof(direction) - 1) == 0) p += sizeof(direction) - 1;
    else return nullptr;
    const char *list = p;
    if (std::strncmp(p, "('',(", 5) != 0) return nullptr;
    p += 5;

    struct Value { const char *text; int length; Interface_ParamType type; };
    Value values[3];
    int count = 0;
    while (true) {
        skipSpace();
        const char *text = p;
        Rule rule = tokenRule(p, true);
        if (rule != integer && rule != real && rule != exponent) return nullptr;
        values[count++] = {text, int(p - text), rule == integer ? Interface_ParamInteger : Interface_ParamReal};
        skipSpace();
        if (*p == ')') break;
        if (count == 3 || *p != ',') return nullptr;
        ++p;
    }
    ++p;
    skipSpace();
    if (count < 2 || *p != ')' || p[1] != ';') return nullptr;

    // OCCT 导出的坐标常在逗号或右括号处换行。只在分号也在本页时提交行号和记录。
    if (line) *line += breaks;
    data.CreateNewText(start, idLength);
    data.RecordIdent();
    data.CreateNewText(name, int(list - name));
    data.RecordType();
    data.RecordListStart();
    // 三个数和空名称已完整识别，直接构造与 RWStepGeom_RWCartesianPoint 一样的实体。
    // 仍然登记原编号和类型，省去五个参数及中间子表。非普通编号和其他形式沿用原记录。
    if (points && list - name == sizeof(point) - 1 && count == 3 && start[1] != '0' && idLength <= 10 &&
        values[0].length < 32 && values[1].length < 32 && values[2].length < 32) {
        double xyz[3];
        for (int i = 0; i < 3; ++i) {
            char text[32];
            std::memcpy(text, values[i].text, values[i].length);
            text[values[i].length] = 0;
            xyz[i] = fileboxStepReal(text);
        }
        if (std::isfinite(xyz[0]) && std::isfinite(xyz[1]) && std::isfinite(xyz[2])) {
            data.RecordNewEntity();
            points->add(data.GetNbRecord(), xyz);
            return p + 2;
        }
    }
    data.CreateNewText(list + 1, 2);
    data.SetTypeArg(Interface_ParamText);
    data.CreateNewArg();
    data.PrepareNewArg();
    data.RecordListStart();
    for (int i = 0; i < count; ++i) {
        if (i) data.PrepareNewArg();
        data.CreateNewText(values[i].text, values[i].length);
        data.SetTypeArg(values[i].type);
        data.CreateNewArg();
    }
    data.RecordNewEntity();
    data.CreateNewArg();
    data.RecordNewEntity();
    return p + 2;
}
} // namespace FileBoxStep
