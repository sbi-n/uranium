#pragma once

#include <string>
#include <string_view>

// Formats bytes as a double-quoted Luau string literal. Control bytes use
// fixed-width decimal escapes, so a following digit can never extend them.
inline std::string quote(std::string_view value)
{
    std::string out;
    out.reserve(value.size() + 2);
    out += '"';
    for (unsigned char c : value)
        switch (c)
        {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (c < 32 || c == 127)
            {
                const char escape[] = {'\\', char('0' + c / 100), char('0' + c / 10 % 10), char('0' + c % 10)};
                out.append(escape, sizeof(escape));
            }
            else out += char(c);
        }
    out += '"';
    return out;
}

inline bool isIdentifierStart(unsigned char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_'; }
inline bool isIdentifierChar(unsigned char c) { return isIdentifierStart(c) || (c >= '0' && c <= '9'); }
