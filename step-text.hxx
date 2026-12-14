#pragma once

#include <CoreFoundation/CFString.h>
#include <CoreFoundation/CFStringEncodingExt.h>
#include <string>

// OCCT 对不合法的 UTF-8 可能逐字节读取或截断。此时 XCAF 拿到的名称已经无法还原。
// 只在读入原始字符串时识别旧编码。STEP 控制序列和声明的其他码页仍由 OCCT 处理。
namespace FileBoxStep {
inline std::string legacyUTF8(const char *text, int size) {
    if (size <= 0) return {};
    const auto *bytes = reinterpret_cast<const UInt8 *>(text);
    int i = 0;
    while (i < size && bytes[i] < 0x80) ++i;
    if (i == size) return {};

    auto read = [&](CFStringEncoding encoding) {
        return CFStringCreateWithBytes(nullptr, bytes, size, encoding, false);
    };
    if (CFStringRef valid = read(kCFStringEncodingUTF8)) {
        CFRelease(valid);
        return {};
    }
    CFStringRef value = read(kCFStringEncodingGB_18030_2000);
    if (!value) value = read(kCFStringEncodingISOLatin1);
    if (!value) return {};
    std::string result(CFStringGetMaximumSizeForEncoding(CFStringGetLength(value), kCFStringEncodingUTF8) + 1, '\0');
    const bool converted = CFStringGetCString(value, result.data(), result.size(), kCFStringEncodingUTF8);
    CFRelease(value);
    if (!converted) return {};
    result.resize(std::char_traits<char>::length(result.c_str()));
    return result;
}
} // namespace FileBoxStep
