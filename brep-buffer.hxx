// 仅用于独立 BREP 解析器的只读内存输入。普通流和不能完整识别的记号沿用 OCCT。
#pragma once
#include <Standard_CString.hxx>
#include <cstdint>
#include <cstring>
#include <istream>
#include <locale>
#include <vector>

namespace FileBoxBrep {
class Buffer final : public std::streambuf {
    static bool space(char c) { return c == ' ' || (c >= '\t' && c <= '\r'); }

    static Buffer *source(std::istream &in) {
        if (!in.good() || in.tie() || !(in.flags() & std::ios::skipws) || in.width() != 0 ||
            in.getloc() != std::locale::classic()) return nullptr;
        return dynamic_cast<Buffer *>(in.rdbuf());
    }

    const char *first() const {
        auto *p = gptr();
        while (p != egptr() && space(*p)) ++p;
        return p;
    }

public:
    explicit Buffer(const std::vector<std::uint8_t> &bytes) {
        // setg 要求可写指针。仅安装读区，不设置写区，调用方在整个读取期间保有原数组。
        if (bytes.empty()) return;
        char *start = reinterpret_cast<char *>(const_cast<std::uint8_t *>(bytes.data()));
        setg(start, start, start + bytes.size());
    }

    // 与 GeomTools::GetReal 共用 Strtod。到达文件末尾、超过原流的读取宽度时，
    // 不消费任何字节，让原提取运算符设置 eofbit、failbit 和下一个读取位置。
    static bool real(std::istream &in, double &value) {
        auto *buffer = source(in);
        if (!buffer) return false;
        const char *start = buffer->first(), *p = start;
        while (p != buffer->egptr() && !space(*p)) {
            if (p - start == 29) return false;
            ++p;
        }
        if (p == buffer->egptr()) return false;
        char text[32];
        std::memcpy(text, start, size_t(p - start));
        text[p - start] = '\0';
        value = Strtod(text, nullptr);
        buffer->gbump(int(p - buffer->gptr()));
        return true;
    }

    static bool index(std::istream &in, int &value) {
        auto *buffer = source(in);
        if (!buffer || (in.flags() & std::ios::basefield) != std::ios::dec) return false;
        const char *start = buffer->first(), *p = start;
        int n = 0;
        while (p != buffer->egptr() && unsigned(*p - '0') < 10) {
            if (p - start == 9) return false;
            n = n * 10 + (*p++ - '0');
        }
        if (p == start || p == buffer->egptr() || !space(*p)) return false;
        value = n;
        buffer->gbump(int(p - buffer->gptr()));
        return true;
    }
};

inline void readIndex(std::istream &in, int &value) {
    if (!Buffer::index(in, value)) in >> value;
}
} // namespace FileBoxBrep
