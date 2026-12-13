// 仅用于锁定源码摘要的 OCCT 7.9.1。规则编号对应 StepFile/step.lex 生成的
// lex.step.cxx，沿用其动作（含 yytext、参数类型和逗号的处理）。升级时需一起核对。
#pragma once

namespace FileBoxStep {
enum Rule {
    fallback = 0, entity = 16, reference = 17, integer = 18, real = 19, exponent = 20,
    enumeration = 22, open = 23, close = 24, comma = 25, omitted = 26, equal = 27,
    semicolon = 28, typeName = 40
};

inline bool space(char ch) { return ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r'; }

// 只消费分隔符已在本页的完整记号。Flex 的缓冲区末尾有两个 NUL，遇到 NUL、
// 不能确定最长匹配或特殊语法时由调用方恢复起点，交给原状态机（包括换页）。
inline Rule tokenRule(char *&p, bool allowSpace = false) {
    auto digit = [](char ch) { return unsigned(ch - '0') < 10; };
    auto delimiter = [allowSpace](char ch) { return ch == ',' || ch == ')' || (allowSpace && space(ch)); };
    const char c = *p;
    switch (c) {
        case '(': ++p; return open;
        case ')': ++p; return close;
        case ',': ++p; return comma;
        case '$': ++p; return omitted;
        case '=': ++p; return equal;
        case ';': ++p; return semicolon;
        case '#': {
            if (!digit(*++p)) return fallback;
            do { ++p; } while (digit(*p));
            const char *next = p;
            while (*next == ' ' || *next == '\t') ++next;
            // 规则 15 会把 '=' 退回一个字符。这里没有吞掉 '='，直接使用规则 16。
            if (*next == '=') return entity;
            return delimiter(*next) ? reference : fallback;
        }
        case '.':
            if ((p[1] != 'T' && p[1] != 'F') || p[2] != '.') return fallback;
            p += 3;
            return delimiter(*p) ? enumeration : fallback;
    }
    if (digit(c) || ((c == '-' || c == '+') && digit(p[1]))) {
        do { ++p; } while (digit(*p));
        if (delimiter(*p)) return integer;
        if (*p != '.') return fallback;
        do { ++p; } while (digit(*p));
        if (delimiter(*p)) return real;
        if (*p != 'E') return fallback;
        ++p;
        if (*p == '-' || *p == '+') ++p;
        if (!digit(*p)) return fallback;
        do { ++p; } while (digit(*p));
        return delimiter(*p) ? exponent : fallback;
    }
    // ENDSCOPE 有独立规则，保留所有 E 开头名称的原判定。
    if (c >= 'A' && c <= 'Z' && c != 'E') {
        do { ++p; } while ((*p >= 'A' && *p <= 'Z') || digit(*p) || *p == '_');
        if (*p == '(') return typeName;
    }
    return fallback;
}
} // namespace FileBoxStep
