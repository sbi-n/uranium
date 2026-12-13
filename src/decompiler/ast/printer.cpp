// Prints an ASTContext as Luau source, choosing variable names as it goes.

#include "nodes.h"
#include "text.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace ast_detail
{
namespace
{
std::string number(double value)
{
    if (std::isnan(value)) return "(0 / 0)";
    if (std::isinf(value)) return value < 0 ? "(-1 / 0)" : "(1 / 0)";
    if (value == 0 && std::signbit(value)) return "-0.0";
    char text[64];
    auto result = std::to_chars(text, text + sizeof(text), value);
    return {text, result.ptr};
}

struct BinaryOperator
{
    const char* text;
    int precedence;
    bool compound = false; // Has a compound assignment form (`+=`).
    bool rightAssociative = false;
};

const BinaryOperator& binaryOperator(BinaryOp op)
{
    static constexpr BinaryOperator operators[] = {
        {"+", 5, true}, {"-", 5, true}, {"*", 6, true}, {"/", 6, true}, {"//", 6, true}, {"%", 6, true},
        {"^", 8, true, true}, {"and", 2}, {"or", 1}, {"..", 4, true, true},
        {"==", 3}, {"~=", 3}, {"<", 3}, {"<=", 3},
    };
    return operators[size_t(op)];
}

bool negativeLiteral(const ASTExpr& e)
{
    auto value = literalValue<double>(e);
    return value && std::isfinite(*value) && std::signbit(*value);
}

// The operator of an assignment printable as `target op= value`. A compound
// assignment evaluates its target once and reads it before the value, which
// matches `target = target op value` exactly when evaluating the target has
// no effects: a local, a global, or a local table indexed by a constant/local.
const char* compoundOperator(const ASTStatement& s)
{
    if (s.kind != SK::ASSIGN || s.lhs.size() != 1 || s.rhs.size() != 1) return nullptr;
    const auto& target = s.lhs[0];
    const auto& value = s.rhs[0];
    if (value->kind != EK::BINARY || !equalExpr(value->children[0], target)) return nullptr;
    bool simple = target->kind == EK::SYMBOL || (target->kind == EK::GLOBAL && identifier(target->name)) ||
        (target->kind == EK::INDEX && target->children[0]->kind == EK::SYMBOL &&
            (!target->name.empty() || target->children[1]->kind == EK::LITERAL || target->children[1]->kind == EK::SYMBOL));
    const auto& op = binaryOperator(value->binaryOp);
    return simple && op.compound ? op.text : nullptr;
}

bool containsFunction(const ASTExpr& e)
{
    if (!e) return false;
    if (e->kind == EK::FUNCTION) return true;
    for (const auto& child : e->children)
        if (containsFunction(child)) return true;
    for (const auto& field : e->fields)
        if (containsFunction(field.key) || containsFunction(field.value)) return true;
    return false;
}

// An interpolated string compiles to `("a%*b%%"):format(x)` with one result.
// Returns the text around each argument when `e` has exactly that shape.
std::optional<std::vector<std::string>> interpolation(const ASTExpr& e)
{
    if (e->kind != EK::METHOD_CALL || e->name != "format" || e->multret) return std::nullopt;
    auto format = literalValue<std::string>(e->children[0]);
    if (!format) return std::nullopt;
    std::vector<std::string> pieces(1);
    for (size_t i = 0; i < format->size(); ++i)
    {
        char c = (*format)[i];
        if (c != '%')
        {
            pieces.back() += c;
            continue;
        }
        if (++i == format->size()) return std::nullopt;
        if ((*format)[i] == '%') pieces.back() += '%';
        else if ((*format)[i] == '*') pieces.emplace_back();
        else return std::nullopt;
    }
    // Without an argument the compiler emits a constant, not a format call.
    if (pieces.size() < 2 || pieces.size() != e->children.size()) return std::nullopt;
    for (size_t i = 1; i < e->children.size(); ++i)
        if (e->children[i]->multret || containsFunction(e->children[i])) return std::nullopt;
    return pieces;
}

std::string interpolationText(std::string_view value)
{
    std::string out;
    for (unsigned char c : value) appendEscaped(out, c, "`{");
    return out;
}

// A call or `...` that yields all of its values at the end of a list unless
// parenthesized: `(f())` keeps only the first.
bool needsTruncation(const ASTExpr& e)
{
    return !e->multret && (isCall(e) || e->kind == EK::VARARGS) && !interpolation(e);
}

// Expressions that can be called or indexed without parentheses.
bool isPrefixExpression(const ASTExpr& e)
{
    return e->kind == EK::SYMBOL || e->kind == EK::GLOBAL || e->kind == EK::INDEX || isCall(e);
}

struct Printer
{
    explicit Printer(const ASTContext& ast) : ast(ast), writes(usage(ast).writes)
    {
        reserveNames(ast.entry->body);
        for (ASTSymbolId id = 0; id < ast.symbols.size(); ++id)
            if (auto preferred = preferredName(id); !preferred.empty()) preferredNames.insert(safeName(std::move(preferred), id));
    }

    const ASTContext& ast;
    std::ostringstream out;
    std::vector<ASTPrintedFunction>* printed = nullptr;
    std::vector<unsigned> writes;

    // ---- Names ----
    //
    // Bindings get value-based names (`player`, `ok, result`); otherwise
    // loop indices get `i`, `j`, ... and the rest numbered generic names.

    std::map<std::string, ASTSymbolId> classNames; // UINT32_MAX for names shared by several classes.
    std::map<ASTSymbolId, std::string> names;
    // The value a symbol is first assigned: the `index`th of `count` values of `expression`.
    struct Value
    {
        ASTExpr expression;
        size_t index, count;
    };
    std::map<ASTSymbolId, Value> values;
    std::set<ASTSymbolId> numericIndices;
    std::unordered_set<std::string> preferredNames;
    std::unordered_set<std::string> globalNames{"getfenv"};
    // Local names visible at the current point. Lexical scopes restore it by
    // undoing their own declarations (`scopeLog`) rather than copying it.
    // Counts, because a declaration can shadow a visible local of its name.
    std::unordered_map<std::string, unsigned> usedNames;
    std::vector<std::string> scopeLog;
    // The statement being printed: a new local's scope is the rest of its
    // block (and, in a repeat body, the until condition).
    const ASTBlock* currentBlock = nullptr;
    size_t currentIndex = 0;
    ASTExpr currentTrailing, pendingTrailing;
    uint32_t variables = 0, parameters = 0, tables = 0, numbers = 0; // Generic name counters.

    bool taken(const std::string& text) const { return usedNames.count(text) || globalNames.count(text) || classNames.count(text); }
    size_t openScope() const { return scopeLog.size(); }
    void closeScope(size_t mark)
    {
        for (; scopeLog.size() > mark; scopeLog.pop_back())
            if (auto it = usedNames.find(scopeLog.back()); it != usedNames.end() && --it->second == 0) usedNames.erase(it);
    }

    std::string stringName(const ASTExpr& e)
    {
        auto text = literalValue<std::string>(e);
        return text && identifier(*text) ? *text : std::string{};
    }

    // A name suggested by what an expression computes, or "".
    std::string valueName(const ASTExpr& e, unsigned depth = 0)
    {
        if (depth > 100) return {};
        if (e->kind == EK::GLOBAL) return identifier(e->name) ? e->name : std::string{};
        if (e->kind == EK::INDEX) return e->name.empty() ? stringName(e->children[1]) : e->name;
        if (e->kind == EK::SYMBOL)
        {
            const auto& info = ast.symbols[e->symbol];
            if (!info.parameter && info.debugname && identifier(*info.debugname)) return *info.debugname;
            auto found = values.find(e->symbol);
            return found == values.end() ? std::string{} : valueName(found->second.expression, depth + 1);
        }
        // `a and b` is named after b, `a or b` after a. Following one operand
        // keeps this linear in deep and/or chains.
        if (isLogical(e)) return valueName(e->children[e->binaryOp == BinaryOp::AND ? 1 : 0], depth + 1);
        if (!isCall(e)) return {};
        for (size_t i = e->children.size(); i-- > 1;)
            if (auto text = stringName(e->children[i]); !text.empty()) return text;
        if (e->kind == EK::CALL && e->children[0]->kind == EK::GLOBAL && e->children[0]->name == "require" &&
            e->children.size() == 2)
            return valueName(e->children[1], depth + 1);
        if (e->kind == EK::METHOD_CALL)
        {
            if (e->name == "Clone") return "clone";
            if (e->name.starts_with("Get") && identifier(std::string_view(e->name).substr(3))) return e->name.substr(3);
        }
        return {};
    }

    std::string preferredName(ASTSymbolId id)
    {
        const auto& info = ast.symbols[id];
        if (info.parameter || numericIndices.count(id)) return {};
        auto found = values.find(id);
        if (found != values.end() && found->second.expression->kind == EK::TABLE) return {};
        if (info.debugname && identifier(*info.debugname)) return *info.debugname;
        if (found == values.end()) return {};
        const auto& value = found->second;
        const auto& e = value.expression;
        if (e->kind == EK::CALL && e->children[0]->kind == EK::GLOBAL && e->children[0]->name == "pcall" && value.count == 2)
            return value.index ? "result" : "ok";
        return valueName(e);
    }

    // Avoids globals and other classes' names by prefixing underscores.
    std::string safeName(std::string text, ASTSymbolId id)
    {
        while (globalNames.count(text) || (classNames.count(text) && classNames.at(text) != id)) text.insert(text.begin(), '_');
        return text;
    }

    // Collects, before printing, the names that locals must avoid and the
    // values that suggest names.
    void reserveNames(const ASTExpr& e)
    {
        if (!e) return;
        if (e->kind == EK::GLOBAL) globalNames.insert(e->name);
        for (const auto& child : e->children) reserveNames(child);
        for (const auto& field : e->fields)
        {
            reserveNames(field.key);
            reserveNames(field.value);
        }
        if (e->function) reserveNames(e->function->body);
    }

    void reserveNames(const ASTBlock& body)
    {
        for (const auto& s : body)
        {
            if (s.kind == SK::CLASS)
            {
                auto [it, unique] = classNames.emplace(s.classInfo->shape.name, s.classInfo->owner);
                if (!unique) it->second = UINT32_MAX;
            }
            if (s.kind == SK::NUMERIC_FOR) numericIndices.insert(s.names[0]);
            if ((s.kind == SK::LOCAL || s.kind == SK::ASSIGN) && !s.rhs.empty())
                for (size_t i = 0; i < s.lhs.size(); ++i)
                {
                    size_t r = std::min(i, s.rhs.size() - 1);
                    if (i > r && !s.rhs[r]->multret) break;
                    if (s.lhs[i]->kind == EK::SYMBOL)
                        values.try_emplace(s.lhs[i]->symbol, Value{s.rhs[r], i - r, r + 1 == s.rhs.size() ? s.lhs.size() - r : 1});
                }
            for (const auto& e : s.lhs) reserveNames(e);
            for (const auto& e : s.rhs) reserveNames(e);
            reserveNames(s.condition);
            reserveNames(s.body);
            reserveNames(s.alternative);
        }
    }

    // The symbol's name; a declaration chooses it.
    const std::string& name(ASTSymbolId id, bool declaration = false)
    {
        auto it = names.find(id);
        if (it != names.end()) return it->second;
        if (!declaration) throw std::runtime_error("AST printer: symbol used before its declaration");
        std::string text = chooseName(id);
        ++usedNames[text];
        scopeLog.push_back(text);
        return names.emplace(id, std::move(text)).first->second;
    }

    // A `local function` keeps its name (and so the function's) by shadowing a
    // visible local of that name, when the rest of its scope doesn't use that
    // local, as repeated `local function f` declarations do.
    bool canShadow(ASTSymbolId id, const std::string& text) const
    {
        if (!ast.functionNames || !currentBlock || currentIndex >= currentBlock->size()) return false;
        const auto& s = (*currentBlock)[currentIndex];
        if (s.kind != SK::LOCAL || s.lhs.size() != 1 || !isSymbol(s.lhs[0], id) || s.rhs.size() != 1 ||
            s.rhs[0]->kind != EK::FUNCTION || s.rhs[0]->function->debugname != text || globalNames.count(text) ||
            classNames.count(text))
            return false;
        for (const auto& [other, otherName] : names)
        {
            if (other == id || otherName != text) continue;
            for (size_t i = currentIndex; i < currentBlock->size(); ++i)
                if (refersTo((*currentBlock)[i], other)) return false;
            if (refersTo(currentTrailing, other)) return false;
        }
        return true;
    }

    std::string chooseName(ASTSymbolId id)
    {
        const auto& info = ast.symbols.at(id);
        std::string text = preferredName(id);
        if (!text.empty())
        {
            std::string base = safeName(std::move(text), id);
            text = base;
            if (usedNames.count(text) && canShadow(id, text)) return text;
            std::string separator = base.back() >= '0' && base.back() <= '9' ? "_" : "";
            for (unsigned suffix = 2; usedNames.count(text) || globalNames.count(text) ||
                 (text != base && (preferredNames.count(text) || classNames.count(text)));
                 ++suffix)
                text = base + separator + std::to_string(suffix);
            return text;
        }
        if (numericIndices.count(id))
            for (char c : std::string_view("ijklmnopqrstuvwxyz"))
                if (std::string candidate(1, c); !taken(candidate) && !preferredNames.count(candidate)) return candidate;
        auto found = values.find(id);
        auto e = found == values.end() ? nullptr : found->second.expression;
        bool table = e && e->kind == EK::TABLE;
        auto numeric = literalValue<double>(e);
        bool number = numeric && std::isfinite(*numeric);
        auto& counter = info.parameter ? parameters : table ? tables : number ? numbers : variables;
        std::string prefix = info.parameter ? "p" : table ? "t" : number ? "n" : "v";
        do
            text = prefix + std::to_string(++counter);
        while (taken(text) || preferredNames.count(text));
        return text;
    }

    // ---- Expressions ----

    void indent(unsigned depth) { out << std::string(depth * 4, ' '); }

    int precedence(const ASTExpr& e)
    {
        if (e->kind == EK::CONDITIONAL) return 0;
        if (e->kind == EK::UNARY || negativeLiteral(e)) return 7;
        return e->kind == EK::BINARY ? binaryOperator(e->binaryOp).precedence : 10;
    }

    // An expression being called or indexed.
    void prefix(const ASTExpr& e, unsigned depth)
    {
        bool parens = !isPrefixExpression(e) || interpolation(e);
        if (parens) out << '(';
        expression(e, depth);
        if (parens) out << ')';
    }

    // Whether the printed expression starts with `(`: a statement starting
    // with one could continue the previous statement as a call.
    bool startsWithParen(const ASTExpr& e)
    {
        if (!isCall(e) && e->kind != EK::INDEX) return false;
        auto& base = e->children[0];
        return !isPrefixExpression(base) || startsWithParen(base);
    }

    // `expands`: the list's last value expands to all of its values.
    void list(const std::vector<ASTExpr>& values, unsigned depth, bool expands = true, size_t start = 0)
    {
        for (size_t i = start; i < values.size(); ++i)
        {
            if (i != start) out << ", ";
            auto& e = values[i];
            bool single = expands && i + 1 == values.size() && needsTruncation(e);
            if (single) out << '(';
            expression(e, depth);
            if (single) out << ')';
        }
    }

    void expression(const ASTExpr& e, unsigned depth, int parent = 0)
    {
        int p = precedence(e);
        bool parens = p < parent;
        if (parens) out << '(';
        switch (e->kind)
        {
        case EK::LITERAL:
            if (auto value = literalValue<bool>(e)) out << (*value ? "true" : "false");
            else if (auto value = literalValue<double>(e)) out << number(*value);
            else if (auto value = literalValue<std::string>(e)) out << quote(*value);
            else out << "nil";
            break;
        case EK::SYMBOL: out << name(e->symbol); break;
        case EK::GLOBAL:
            if (identifier(e->name)) out << e->name;
            else out << "getfenv()[" << quote(e->name) << ']';
            break;
        case EK::UNARY:
        {
            out << (e->unaryOp == UnaryOp::NOT ? "not " : e->unaryOp == UnaryOp::NEGATE ? "-" : "#");
            const auto& operand = e->children[0];
            // Avoid emitting -- (a comment) for nested negation.
            if (e->unaryOp == UnaryOp::NEGATE &&
                ((operand->kind == EK::UNARY && operand->unaryOp == UnaryOp::NEGATE) || negativeLiteral(operand)))
            {
                out << '(';
                expression(operand, depth);
                out << ')';
            }
            else expression(operand, depth, p);
            break;
        }
        case EK::BINARY:
        {
            const auto& op = binaryOperator(e->binaryOp);
            bool right = op.rightAssociative;
            expression(e->children[0], depth, p + (right ? 1 : 0));
            out << ' ' << op.text << ' ';
            expression(e->children[1], depth, p + (right ? 0 : 1));
            break;
        }
        case EK::INDEX:
            prefix(e->children[0], depth);
            if (!e->name.empty()) out << '.' << e->name;
            else
            {
                out << '[';
                expression(e->children[1], depth);
                out << ']';
            }
            break;
        case EK::CALL: case EK::METHOD_CALL:
            if (auto pieces = interpolation(e)) interpolated(*e, *pieces, depth);
            else call(*e, depth);
            break;
        case EK::VARARGS: out << "..."; break;
        case EK::CONDITIONAL:
            out << "if ";
            expression(e->children[0], depth, 1);
            out << " then ";
            expression(e->children[1], depth);
            out << " else ";
            expression(e->children[2], depth);
            break;
        case EK::FUNCTION:
        {
            // Here the syntax doesn't name the function; a one-field
            // constructor keeps its name: `({name = function() end}).name`.
            const auto& fn = *e->function;
            const bool named = ast.functionNames && fn.debugname && identifier(*fn.debugname);
            if (named) out << "({" << *fn.debugname << " = ";
            anonymousFunction(fn, depth);
            if (named) out << "})." << *fn.debugname;
            break;
        }
        case EK::TABLE: table(*e, depth); break;
        }
        if (parens) out << ')';
    }

    void anonymousFunction(const ASTFunction& fn, unsigned depth)
    {
        if (fn.native) out << "@native ";
        out << "function";
        functionBody(fn, depth);
    }

    void table(const ASTExpression& e, unsigned depth)
    {
        bool multiline = e.fields.size() > 3 || std::any_of(e.fields.begin(), e.fields.end(), [](const ASTTableField& field) {
            return field.value->kind == EK::FUNCTION || (field.value->kind == EK::TABLE && !field.value->fields.empty());
        });
        unsigned fieldDepth = depth + (multiline ? 1 : 0);
        out << '{';
        if (multiline) out << '\n';
        for (size_t i = 0; i < e.fields.size(); ++i)
        {
            if (multiline) indent(fieldDepth);
            else if (i) out << ", ";
            const auto& field = e.fields[i];
            if (field.key)
            {
                // `name = function` names the function `name`.
                auto key = literalValue<std::string>(field.key);
                if (key && identifier(*key) && field.value->kind == EK::FUNCTION && keepsFunctionName(ast, field.value, *key))
                {
                    out << *key << " = ";
                    anonymousFunction(*field.value->function, fieldDepth);
                    if (multiline) out << ",\n";
                    continue;
                }
                if (key && identifier(*key) && field.value->kind != EK::FUNCTION) out << *key;
                else
                {
                    out << '[';
                    expression(field.key, fieldDepth);
                    out << ']';
                }
                out << " = ";
            }
            bool single = !field.key && i + 1 == e.fields.size() && needsTruncation(field.value);
            if (single) out << '(';
            expression(field.value, fieldDepth);
            if (single) out << ')';
            if (multiline) out << ",\n";
        }
        if (multiline) indent(depth);
        out << '}';
    }

    void call(const ASTExpression& e, unsigned depth)
    {
        prefix(e.children[0], depth);
        if (e.kind == EK::METHOD_CALL) out << ':' << e.name;
        if (e.tableCall && e.children.size() == 2 && e.children[1]->kind == EK::TABLE)
        {
            out << ' ';
            expression(e.children[1], depth);
        }
        else
        {
            out << '(';
            list(e.children, depth, true, 1);
            out << ')';
        }
    }

    void interpolated(const ASTExpression& e, const std::vector<std::string>& pieces, unsigned depth)
    {
        // `{{` is not allowed inside an interpolated string; parenthesize a
        // table constructor (or an operator expression starting with one).
        auto startsWithBrace = [](ASTExpr value) {
            while (value->kind == EK::BINARY) value = value->children[0];
            return value->kind == EK::TABLE;
        };
        out << '`';
        for (size_t i = 0; i < pieces.size(); ++i)
        {
            out << interpolationText(pieces[i]);
            if (i + 1 == pieces.size()) break;
            const auto& argument = e.children[i + 1];
            bool parens = startsWithBrace(argument);
            out << (parens ? "{(" : "{");
            expression(argument, depth);
            out << (parens ? ")}" : "}");
        }
        out << '`';
    }

    // ---- Functions ----

    // `first`: parameters before it are implicit (a method's `self`).
    void parameterList(const ASTFunction& fn, size_t first = 0)
    {
        out << '(';
        for (size_t i = first; i < fn.parameters.size(); ++i) out << (i > first ? ", " : "") << name(fn.parameters[i], true);
        if (fn.isVararg) out << (fn.parameters.size() == first ? "..." : ", ...");
        out << ')';
    }

    // Says why a function is a state machine (one line; reasons have no newlines).
    void note(const ASTFunction& fn, unsigned depth)
    {
        if (fn.recovery != ASTFunction::Recovery::STATE_MACHINE) return;
        std::string_view reason = fn.recoveryNote;
        if (reason.starts_with("AST: ")) reason.remove_prefix(5);
        indent(depth);
        out << "-- uranium: control flow recovered as a state machine (" << reason << ")\n";
    }

    // `member`: the body of a function statement `function t.member`, which
    // is printed `function t:member` when its first parameter is named self.
    void functionBody(const ASTFunction& fn, unsigned depth, const std::string* member = nullptr)
    {
        size_t begin = size_t(out.tellp());
        // A function body starts a fresh scope that only avoids the outer names it uses.
        auto outer = std::exchange(usedNames, {});
        auto outerLog = std::exchange(scopeLog, {});
        std::function<void(const ASTExpr&)> captures;
        std::function<void(const ASTBlock&)> scan;
        captures = [&](const ASTExpr& e) {
            if (!e) return;
            if (e->kind == EK::SYMBOL && ast.symbols[e->symbol].owner != fn.id)
                if (auto it = names.find(e->symbol); it != names.end()) usedNames.try_emplace(it->second, 1);
            for (const auto& child : e->children) captures(child);
            for (const auto& field : e->fields)
            {
                captures(field.key);
                captures(field.value);
            }
            if (e->function) scan(e->function->body);
        };
        scan = [&](const ASTBlock& body) {
            for (const auto& s : body)
            {
                for (const auto& e : s.lhs) captures(e);
                for (const auto& e : s.rhs) captures(e);
                captures(s.condition);
                scan(s.body);
                scan(s.alternative);
            }
        };
        scan(fn.body);
        size_t first = 0;
        if (member)
        {
            first = !fn.parameters.empty() && name(fn.parameters[0], true) == "self" ? 1 : 0;
            out << (first ? ':' : '.') << *member;
        }
        parameterList(fn, first);
        out << '\n';
        note(fn, depth + 1);
        block(fn.body, depth + 1);
        indent(depth);
        out << "end";
        usedNames = std::move(outer);
        scopeLog = std::move(outerLog);
        if (printed) printed->push_back({fn.proto, begin, size_t(out.tellp())});
    }

    // ---- Statements ----

    static bool refersTo(const ASTExpr& e, ASTSymbolId id)
    {
        if (!e) return false;
        if (e->kind == EK::SYMBOL && e->symbol == id) return true;
        for (const auto& child : e->children)
            if (refersTo(child, id)) return true;
        for (const auto& field : e->fields)
            if (refersTo(field.key, id) || refersTo(field.value, id)) return true;
        return e->function && refersTo(e->function->body, id);
    }

    static bool refersTo(const ASTStatement& s, ASTSymbolId id)
    {
        if (std::find(s.names.begin(), s.names.end(), id) != s.names.end()) return true;
        for (const auto& e : s.lhs)
            if (refersTo(e, id)) return true;
        for (const auto& e : s.rhs)
            if (refersTo(e, id)) return true;
        return refersTo(s.condition, id) || refersTo(s.body, id) || refersTo(s.alternative, id);
    }

    static bool refersTo(const ASTBlock& body, ASTSymbolId id)
    {
        for (const auto& s : body)
            if (refersTo(s, id)) return true;
        return false;
    }

    void branch(const ASTStatement& s, unsigned depth, bool elseif = false)
    {
        out << (elseif ? "elseif " : "if ");
        expression(s.condition, depth);
        out << " then\n";
        auto scope = openScope();
        block(s.body, depth + 1);
        closeScope(scope);
        if (s.alternative.size() == 1 && s.alternative[0].kind == SK::IF)
        {
            indent(depth);
            branch(s.alternative[0], depth, true);
            return;
        }
        if (!s.alternative.empty())
        {
            indent(depth);
            out << "else\n";
            block(s.alternative, depth + 1);
            closeScope(scope);
        }
        indent(depth);
        out << "end\n";
    }

    void classStatement(const ASTStatement& s, unsigned depth)
    {
        const auto& cls = *s.classInfo;
        const auto& shape = cls.shape;
        const auto& lhs = s.lhs[0];
        bool local = lhs->kind == EK::SYMBOL;
        // A class bound to a differently named local is declared in its own
        // scope, then assigned: `do const class C ... end x = C end`.
        bool alias = local && name(lhs->symbol, cls.declaration) != shape.name;
        if (alias)
        {
            if (cls.declaration)
            {
                out << "local " << name(lhs->symbol) << '\n';
                indent(depth);
            }
            out << "do\n";
            indent(++depth);
            out << "const ";
        }
        else if (cls.declaration) out << (writes[lhs->symbol] == 1 ? "const " : "local ");
        if (shape.open) out << "open ";
        out << "class " << shape.name;
        if (s.condition)
        {
            out << " extends ";
            expression(s.condition, depth);
        }
        out << '\n';
        for (const auto& field : shape.publicFields)
        {
            indent(depth + 1);
            out << "public " << field << '\n';
        }
        for (uint32_t i = 0; i < shape.privateFields; ++i)
        {
            indent(depth + 1);
            out << "private " << privateName(cls.owner, {uint8_t(i), false}) << '\n';
        }
        for (size_t i = 0; i < cls.methodNames.size(); ++i)
        {
            const auto& method = cls.methodNames[i];
            indent(depth + 1);
            if (method.starts_with('_') && !method.starts_with("__")) out << "private ";
            out << "function " << method;
            functionBody(*s.rhs[i]->function, depth + 1);
            out << '\n';
        }
        indent(depth);
        out << "end\n";
        if (alias)
        {
            indent(depth);
            out << name(lhs->symbol) << " = " << shape.name << '\n';
            indent(depth - 1);
            out << "end\n";
        }
    }

    // `local`, `const` and ordinary assignments. `separate`: another statement
    // precedes this one in the block.
    void assignment(const ASTStatement& s, unsigned depth, bool separate)
    {
        const bool constant = s.kind == SK::LOCAL && !s.rhs.empty() &&
            std::all_of(s.lhs.begin(), s.lhs.end(), [&](const ASTExpr& lhs) { return writes[lhs->symbol] == 1; });
        if (s.kind == SK::LOCAL)
            for (auto& lhs : s.lhs) name(lhs->symbol, true);
        if (s.kind == SK::LOCAL && s.lhs.size() == 1 && s.rhs.size() == 1 && s.rhs[0]->kind == EK::FUNCTION)
        {
            const auto& local = name(s.lhs[0]->symbol);
            if (keepsFunctionName(ast, s.rhs[0], local))
            {
                if (s.rhs[0]->function->native) out << "@native ";
                out << (constant ? "const function " : "local function ") << local;
                functionBody(*s.rhs[0]->function, depth);
                out << '\n';
                return;
            }
            // `local function` would name the function. A body that uses the
            // local needs it declared first, as the function did.
            if (refersTo(s.rhs[0]->function->body, s.lhs[0]->symbol))
            {
                out << "local " << local << '\n';
                indent(depth);
                out << local << " = ";
                expression(s.rhs[0], depth);
                out << '\n';
                return;
            }
        }
        // `function x()` also assigns a local x in scope.
        if (s.kind == SK::ASSIGN && s.lhs.size() == 1 && s.rhs.size() == 1 && s.rhs[0]->kind == EK::FUNCTION &&
            s.lhs[0]->kind == EK::SYMBOL && ast.functionNames && keepsFunctionName(ast, s.rhs[0], name(s.lhs[0]->symbol)))
        {
            const auto& fn = *s.rhs[0]->function;
            if (fn.native) out << "@native ";
            out << "function " << name(s.lhs[0]->symbol);
            functionBody(fn, depth);
            out << '\n';
            return;
        }
        if (s.kind == SK::ASSIGN && s.lhs.size() == 1 && s.rhs.size() == 1 && s.rhs[0]->kind == EK::FUNCTION)
            if (auto statementName = functionStatementName(s.lhs[0]); statementName && keepsFunctionName(ast, s.rhs[0], statementName))
            {
                const auto& fn = *s.rhs[0]->function;
                if (fn.native) out << "@native ";
                out << "function ";
                if (s.lhs[0]->kind == EK::GLOBAL)
                {
                    out << s.lhs[0]->name;
                    functionBody(fn, depth);
                }
                else
                {
                    expression(s.lhs[0]->children[0], depth);
                    functionBody(fn, depth, &s.lhs[0]->name);
                }
                out << '\n';
                return;
            }
        if (s.kind == SK::LOCAL) out << (constant ? "const " : "local ");
        else if (separate && !s.lhs.empty() && startsWithParen(s.lhs[0])) out << ';';
        if (auto op = compoundOperator(s))
        {
            expression(s.lhs[0], depth);
            out << ' ' << op << "= ";
            expression(s.rhs[0]->children[1], depth);
            out << '\n';
            return;
        }
        list(s.lhs, depth, false);
        if (!s.rhs.empty())
        {
            out << " = ";
            list(s.rhs, depth, s.lhs.size() > s.rhs.size());
        }
        out << '\n';
    }

    // A nested block's statements, then the indentation of the line closing it.
    void body(const ASTBlock& statements, unsigned depth)
    {
        block(statements, depth + 1);
        indent(depth);
    }

    void block(const ASTBlock& statements, unsigned depth)
    {
        bool first = true, previousFunction = false;
        const auto trailing = std::exchange(pendingTrailing, nullptr);
        for (size_t index = 0; index < statements.size(); ++index)
        {
            const auto& s = statements[index];
            currentBlock = &statements;
            currentIndex = index;
            currentTrailing = trailing;
            // Function definitions are set apart by blank lines.
            bool function = (s.kind == SK::LOCAL || s.kind == SK::ASSIGN) && s.lhs.size() == 1 && s.rhs.size() == 1 &&
                s.rhs[0]->kind == EK::FUNCTION;
            if (!first && (function || previousFunction)) out << '\n';
            // `a = b` followed by `(f)()` would parse as `a = b(f)()`. A block's
            // first statement needs no separator (and `;` alone isn't one).
            bool separate = !first;
            first = false;
            previousFunction = function;
            indent(depth);
            switch (s.kind)
            {
            case SK::CLASS: classStatement(s, depth); break;
            case SK::LOCAL: case SK::ASSIGN: assignment(s, depth, separate); break;
            case SK::EXPRESSION:
                if (separate && !s.rhs.empty() && startsWithParen(s.rhs[0])) out << ';';
                // Only a call can be a statement, even when it reads like a value.
                if (s.rhs.size() == 1 && isCall(s.rhs[0])) call(*s.rhs[0], depth);
                else list(s.rhs, depth, false);
                out << '\n';
                break;
            case SK::RETURN:
                out << "return";
                if (!s.rhs.empty())
                {
                    out << ' ';
                    list(s.rhs, depth);
                }
                out << '\n';
                break;
            case SK::IF: branch(s, depth); break;
            case SK::WHILE:
            {
                auto scope = openScope();
                out << "while ";
                expression(s.condition, depth);
                out << " do\n";
                body(s.body, depth);
                out << "end\n";
                closeScope(scope);
                break;
            }
            case SK::REPEAT:
            {
                auto scope = openScope();
                out << "repeat\n";
                pendingTrailing = s.condition;
                body(s.body, depth);
                out << "until ";
                expression(s.condition, depth);
                out << '\n';
                closeScope(scope);
                break;
            }
            case SK::NUMERIC_FOR: case SK::GENERIC_FOR:
            {
                auto scope = openScope();
                out << "for ";
                for (size_t i = 0; i < s.names.size(); ++i) out << (i ? ", " : "") << name(s.names[i], true);
                out << (s.kind == SK::NUMERIC_FOR ? " = " : " in ");
                list(s.rhs, depth, s.kind == SK::GENERIC_FOR);
                out << " do\n";
                body(s.body, depth);
                out << "end\n";
                closeScope(scope);
                break;
            }
            case SK::DO:
            {
                auto scope = openScope();
                out << "do\n";
                body(s.body, depth);
                out << "end\n";
                closeScope(scope);
                break;
            }
            case SK::BREAK: out << "break\n"; break;
            case SK::CONTINUE: out << "continue\n"; break;
            case SK::SETLIST:
                for (size_t i = 0; i < s.rhs.size(); ++i)
                {
                    if (s.rhs[i]->multret) throw std::runtime_error("AST: open SETLIST could not be reconstructed as a table constructor");
                    if (i) indent(depth);
                    expression(s.lhs[0], depth);
                    out << '[' << s.firstIndex + int64_t(i) << "] = ";
                    expression(s.rhs[i], depth);
                    out << '\n';
                }
                break;
            }
        }
    }
};
} // namespace
} // namespace ast_detail

std::string printAST(const ASTContext& ast, std::vector<ASTPrintedFunction>* functions)
{
    if (!ast.entry) throw std::runtime_error("AST: missing entry function");
    ast_detail::Printer printer{ast};
    printer.printed = functions;
    if (ast.nativeModule) printer.out << "--!native\n";
    printer.note(*ast.entry, 0);
    for (auto id : ast.entry->parameters) printer.name(id, true);
    printer.block(ast.entry->body, 0);
    auto text = printer.out.str();
    if (functions) functions->push_back({ast.entry->proto, 0, text.size()});
    return text;
}
