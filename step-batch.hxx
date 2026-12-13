#pragma once
#include "step-preview.hxx"
#include <BRepTools_ReShape.hxx>
#include <OSD_ThreadPool.hxx>
#include <ShapeFix.hxx>
#include <ShapeProcess_ShapeContext.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <TopoDS_Iterator.hxx>
#include <TransferBRep.hxx>
#include <TransferBRep_ShapeBinder.hxx>
#include <Transfer_TransientProcess.hxx>
#include <XSAlgo_ShapeProcessor.hxx>
#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

namespace FileBoxStep {
// 与 BRepLib::EncodeRegularity 一样，去掉实例位置后只处理首次出现的零件。
// 连续性写回边的 TShape，两个零件只要共享一条边就必须在同一组按原顺序处理。
inline std::vector<std::vector<TopoDS_Shape>> regularityGroups(const TopoDS_Shape &root) {
    TopTools_MapOfShape seen;
    std::vector<TopoDS_Shape> parts;
    auto collect = [&](auto &visit, TopoDS_Shape shape) -> void {
        shape.Location(TopLoc_Location());
        if (!seen.Add(shape)) return;
        if (shape.ShapeType() == TopAbs_COMPOUND || shape.ShapeType() == TopAbs_COMPSOLID) {
            for (TopoDS_Iterator it(shape); it.More(); it.Next()) visit(visit, it.Value());
        } else {
            parts.push_back(shape);
        }
    };
    collect(collect, root);
    if (parts.size() < 2) return {}; // 单件不需要遍历所有边，直接交给原入口。
    Components connected(parts.size());
    for (size_t i = 0; i < parts.size(); ++i) {
        for (TopExp_Explorer edge(parts[i], TopAbs_EDGE); edge.More(); edge.Next())
            connected.include(i, edge.Current());
    }
    std::vector<std::vector<TopoDS_Shape>> groups(parts.size());
    for (size_t i = 0; i < parts.size(); ++i) groups[connected.root(i)].push_back(parts[i]);
    groups.erase(std::remove_if(groups.begin(), groups.end(), [](const auto &g) {
        return g.empty();
    }), groups.end());
    return groups;
}

inline void encodeRegularity(const TopoDS_Shape &shape, double angle) {
    if (!enabled || (shape.ShapeType() != TopAbs_COMPOUND && shape.ShapeType() != TopAbs_COMPSOLID))
        return ShapeFix::EncodeRegularity(shape, angle);
    const auto groups = regularityGroups(shape);
    if (groups.size() < 2) return ShapeFix::EncodeRegularity(shape, angle);
    OSD_ThreadPool::Launcher pool(*OSD_ThreadPool::DefaultPool(), std::min<int>(6, groups.size()));
    pool.Perform(0, int(groups.size()), [&](int, int i) {
        for (const auto &part : groups[i]) ShapeFix::EncodeRegularity(part, angle);
    });
}

// 在 STEP 实体转成拓扑之后、XCAF 绑定名称与颜色之前，批量执行原有的 ShapeFix。
// 只处理单根装配。共享拓扑的形状同组串行，所有 STEP 映射都在导入线程更新。
using RepairParameters = XSAlgo_ShapeProcessor::ParameterMap;
using SharedParameters = std::shared_ptr<const RepairParameters>;

// 各个零件的容差可能不同。保留不可变的快照，只复用键和值都相同的上一份参数。
inline SharedParameters repairParameters(const RepairParameters &input, const SharedParameters &previous) {
    if (previous && previous->Size() == input.Size()) {
        RepairParameters::Iterator it(input);
        for (; it.More(); it.Next()) {
            const auto *value = previous->Seek(it.Key());
            if (!value || *value != it.Value()) break;
        }
        if (!it.More()) return previous;
    }
    return std::make_shared<const RepairParameters>(input);
}

class Batch {
    struct Task {
        TopoDS_Shape before, after;
        SharedParameters parameters;
        ShapeProcess::OperationsFlags flags;
        uint32_t faces = 0;
        std::vector<std::pair<TopoDS_Shape, TopoDS_Shape>> changes;

        Task(const TopoDS_Shape &shape, SharedParameters params, ShapeProcess::OperationsFlags ops)
            : before(shape), parameters(std::move(params)), flags(ops) {}
    };
    struct Worker {
        const RepairParameters *parameters = nullptr;
        std::optional<XSAlgo_ShapeProcessor> processor;

        void run(Task &task) {
            if (parameters != task.parameters.get()) {
                parameters = task.parameters.get();
                processor.emplace(*parameters);
            }
            // ProcessShape 为每个零件新建上下文。趁它仍有效，按原遍历顺序保留组装所需的替换。
            task.after = processor->ProcessShape(task.before, task.flags, Message_ProgressRange());
            if (task.after.IsNull()) throw Standard_Failure("Shape repair failed");
            const auto &map = processor->GetContext()->Map();
            task.changes.reserve(map.Size());
            for (TopTools_DataMapIteratorOfDataMapOfShapeShape it(map); it.More(); it.Next()) {
                if (!it.Value().IsNull()) task.changes.emplace_back(it.Key(), it.Value());
            }
        }
    };
    struct Group {
        std::vector<Task *> tasks;
        uint32_t faces = 0;
    };
    std::vector<std::unique_ptr<Task>> tasks;
    static inline thread_local Batch *current = nullptr;

    // 同一条边或顶点即使实例变换不同，也不能在两个线程里同时修改。
    std::vector<Group> grouped() {
        Components connected(tasks.size());
        for (size_t i = 0; i < tasks.size(); ++i) {
            TopTools_IndexedMapOfShape shapes;
            TopExp::MapShapes(tasks[i]->before, shapes);
            for (int k = 1; k <= shapes.Extent(); ++k) {
                const auto &shape = shapes(k);
                if (shape.ShapeType() == TopAbs_FACE) ++tasks[i]->faces;
                connected.include(i, shape);
            }
        }
        std::vector<Group> groups(tasks.size());
        for (size_t i = 0; i < tasks.size(); ++i) {
            auto &group = groups[connected.root(i)];
            group.tasks.push_back(tasks[i].get());
            group.faces += tasks[i]->faces;
        }
        groups.erase(std::remove_if(groups.begin(), groups.end(), [](const Group &g) {
            return g.tasks.empty();
        }), groups.end());
        std::sort(groups.begin(), groups.end(), [](const Group &a, const Group &b) { return a.faces > b.faces; });
        return groups;
    }

    void repair() {
        auto groups = grouped();
        uint32_t completed = 0, total = 0;
        for (const auto &group : groups) total += group.faces;
        progress(Stage::Repair, 0, total);
        std::mutex counter;
        auto last = std::chrono::steady_clock::now();
        OSD_ThreadPool::Launcher pool(*OSD_ThreadPool::DefaultPool(), std::min<int>(6, groups.size()));
        // 每个工作线程独占处理器，只保留最近一次修复的上下文。
        std::vector<Worker> workers(pool.NbThreads());
        pool.Perform(0, int(groups.size()), [&](int thread, int index) {
            for (auto *task : groups[index].tasks) workers[thread].run(*task);
            std::lock_guard<std::mutex> lock(counter);
            completed += groups[index].faces;
            const auto now = std::chrono::steady_clock::now();
            if (completed == total || now - last >= std::chrono::milliseconds(100)) {
                progress(Stage::Repair, completed, total);
                last = now;
            }
        });
    }

    void bind(const Handle(Transfer_Binder) &result, const Handle(Transfer_TransientProcess) &process) {
        BRepTools_ReShape assemblies;
        assemblies.ModeConsiderLocation() = true;
        TopTools_DataMapOfShapeShape changes;
        for (const auto &task : tasks) {
            if (!task->after.IsSame(task->before)) assemblies.Replace(task->before, task->after);
            for (const auto &[key, value] : task->changes) changes.Bind(key, value);
        }
        // 变换保留在实例上。曲面样式引用的 STEP 原始实体也必须指向修复后的面。
        auto apply = [&](const Handle(Transfer_Binder) &item) {
            auto binder = Handle(TransferBRep_ShapeBinder)::DownCast(item);
            if (binder.IsNull() || binder->Result().IsNull()) return;
            const auto shape = binder->Result();
            if (shape.ShapeType() < TopAbs_FACE) {
                auto updated = assemblies.Apply(shape, TopAbs_FACE);
                if (!updated.IsSame(shape)) binder->SetResult(updated);
            } else if (const auto *updated = changes.Seek(shape)) {
                binder->SetResult(*updated);
            } else if (!shape.Location().IsIdentity()) {
                if (const auto *updated = changes.Seek(shape.Located(TopLoc_Location()))) {
                    binder->SetResult(updated->Moved(shape.Location()));
                }
            }
        };
        apply(result);
        for (int i = 1; i <= process->NbMapped(); ++i) apply(process->MapItem(i));
    }

public:
    Batch() {
        if (singleRoot && !current) current = this;
    }
    ~Batch() {
        if (current == this) current = nullptr;
    }
    static bool defer(const TopoDS_Shape &shape, const XSAlgo_ShapeProcessor::ParameterMap &params,
                      ShapeProcess::OperationsFlags flags) {
        if (!current || shape.IsNull() || shape.ShapeType() > TopAbs_FACE) return false;
        auto &queue = current->tasks;
        auto shared = repairParameters(params, queue.empty() ? nullptr : queue.back()->parameters);
        queue.push_back(std::make_unique<Task>(shape, std::move(shared), flags));
        return true;
    }
    void finish(const Handle(Transfer_Binder) &result, const Handle(Transfer_TransientProcess) &process) {
        if (tasks.empty()) return;
        current = nullptr;
        singleRoot = false;
        outline(TransferBRep::ShapeResult(result));
        repair();
        progress(Stage::Assembly);
        bind(result, process);
    }
};
} // namespace FileBoxStep
