#pragma once

#include <string>
#include <string_view>

// Appends byte `c` as it is written inside a quoted Luau string. Besides `\`,
// the bytes in `quoted` (the delimiter, for example) get a backslash.
// Control bytes use fixed-width decimal escapes, so a following digit can
// never extend them.
inline void appendEscaped(std::string& out, unsigned char c, std::string_view quoted)
{
    switch (c)
    {
    case '\\': out += "\\\\"; return;
    case '\n': out += "\\n"; return;
    case '\r': out += "\\r"; return;
    case '\t': out += "\\t"; return;
    }
    if (quoted.find(char(c)) != std::string_view::npos)
    {
        out += '\\';
        out += char(c);
    }
    else if (c < 32 || c == 127)
    {
        const char escape[] = {'\\', char('0' + c / 100), char('0' + c / 10 % 10), char('0' + c % 10)};
        out.append(escape, sizeof(escape));
    }
    else out += char(c);
}

// Formats bytes as a double-quoted Luau string literal.
inline std::string quote(std::string_view value)
{
    std::string out;
    out.reserve(value.size() + 2);
    out += '"';
    for (unsigned char c : value) appendEscaped(out, c, "\"");
    out += '"';
    return out;
}

inline bool isIdentifierStart(unsigned char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_'; }
inline bool isIdentifierChar(unsigned char c) { return isIdentifierStart(c) || (c >= '0' && c <= '9'); }
