#pragma once

#include <Standard_Transient.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_HArray1OfListOfInteger.hxx>
#include <TColStd_ListIteratorOfListOfInteger.hxx>
#include <atomic>
#include <mutex>
#include <vector>

namespace FileBoxStep {
// STEP 反向引用。0 表示未被引用，正数直接保存唯一的来源编号，负数指向多来源列表。
// 图由读取线程一次建好。复制图时共享这份索引，引用的出现次序和重复项都要保留。
class Links final : public Standard_Transient {
    TColStd_Array1OfInteger rows;
    std::vector<std::vector<int>> lists;
    std::once_flag expand;
    std::atomic<bool> expanded{false};
    Handle(TColStd_HArray1OfListOfInteger) full;

public:
    explicit Links(int count) : rows(1, count) { rows.Init(0); }
    int size() const { return rows.Length(); }

    void append(int row, int source) {
        int &value = rows[row];
        if (value == 0) {
            value = source;
        } else if (value > 0) {
            lists.push_back({value, source});
            value = -int(lists.size());
        } else {
            lists[-value - 1].push_back(source);
        }
    }

    bool empty(int row) const {
        return expanded.load(std::memory_order_acquire) ? full->Value(row).IsEmpty() : rows[row] == 0;
    }

    template<class Visit>
    void each(int row, Visit visit) const {
        if (expanded.load(std::memory_order_acquire)) {
            for (TColStd_ListIteratorOfListOfInteger it(full->Value(row)); it.More(); it.Next()) {
                visit(it.Value());
            }
            return;
        }
        const int value = rows[row];
        if (value > 0) visit(value);
        else if (value < 0) {
            for (int source : lists[-value - 1]) visit(source);
        }
    }

    // 保留 OCCT 的可写 SharingTable 接口。只有显式请求整张表时才展开，
    // 此后所有副本通过同一张表查询，避免读到旧的索引。
    const Handle(TColStd_HArray1OfListOfInteger) &table() {
        std::call_once(expand, [&] {
            Handle(TColStd_HArray1OfListOfInteger) result = new TColStd_HArray1OfListOfInteger(1, size());
            for (int i = 1; i <= size(); ++i) {
                each(i, [&](int source) { result->ChangeValue(i).Append(source); });
            }
            full = result;
            expanded.store(true, std::memory_order_release);
        });
        return full;
    }
};
} // namespace FileBoxStep
