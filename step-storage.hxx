// 独立 STEP 读取器的临时存储。记录、字符和参数表各有自己的生命周期。
// 沿用 OCCT 增量分配器的约定，地址保持不变，整组释放时将匿名映射直接归还系统。
#pragma once
#include <NCollection_BaseAllocator.hxx>
#include <Standard_OutOfMemory.hxx>
#include <sys/mman.h>
#include <algorithm>
#include <cstdint>
#include <new>

namespace FileBoxStep {
template<size_t alignment>
class Storage final : public NCollection_BaseAllocator {
    struct Block {
        Block *previous;
        size_t length;
    };
    static_assert(alignment == 1 || alignment == alignof(void *));
    Block *head = nullptr;
    char *cursor = nullptr;
    size_t remaining = 0;

public:
    Storage() = default;
    Storage(const Storage &) = delete;
    Storage &operator=(const Storage &) = delete;
    ~Storage() override { clear(); }

    void *AllocateOptimal(size_t size) override {
        if (size > SIZE_MAX - sizeof(Block) - (alignment - 1)) throw Standard_OutOfMemory();
        const size_t bytes = (std::max<size_t>(1, size) + alignment - 1) & ~(alignment - 1);
        if (remaining < bytes) {
            // 未写入的页不占用物理内存。超长字符串必须在同一个块里连续存放。
            const size_t length = std::max<size_t>(2 * 1024 * 1024, sizeof(Block) + bytes);
            void *base = mmap(nullptr, length, PROT_READ | PROT_WRITE, MAP_ANON | MAP_PRIVATE, -1, 0);
            if (base == MAP_FAILED) throw Standard_OutOfMemory();
            head = new (base) Block{head, length};
            cursor = static_cast<char *>(base) + sizeof(Block);
            remaining = length - sizeof(Block);
        }
        char *result = cursor;
        cursor += bytes;
        remaining -= bytes;
        return result;
    }

    void *Allocate(size_t size) override { return AllocateOptimal(size); }
    void Free(void *) override {}

    void clear() {
        while (head) {
            Block *block = head;
            head = block->previous;
            munmap(block, block->length);
        }
        cursor = nullptr;
        remaining = 0;
    }
};
} // namespace FileBoxStep
