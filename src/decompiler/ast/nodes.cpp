#include "nodes.h"
#include "text.h"

#include <cmath>
#include <set>

namespace ast_detail
{
ASTExpr expr(EK kind, std::string name, std::vector<ASTExpr> children)
{
    auto e = std::make_shared<ASTExpression>();
    e->kind = kind;
    e->name = std::move(name);
    e->children = std::move(children);
    return e;
}

ASTExpr symbol(ASTSymbolId id)
{
    auto e = expr(EK::SYMBOL);
    e->symbol = id;
    return e;
}

ASTExpr literal(ASTLiteral value)
{
    auto e = expr(EK::LITERAL);
    e->literal = std::move(value);
    return e;
}

ASTExpr unary(UnaryOp op, ASTExpr operand)
{
    auto e = expr(EK::UNARY, {}, {std::move(operand)});
    e->unaryOp = op;
    return e;
}

ASTExpr binary(BinaryOp op, ASTExpr lhs, ASTExpr rhs)
{
    auto e = expr(EK::BINARY, {}, {std::move(lhs), std::move(rhs)});
    e->binaryOp = op;
    return e;
}

ASTStatement assign(std::vector<ASTExpr> lhs, std::vector<ASTExpr> rhs)
{
    ASTStatement s{SK::ASSIGN};
    s.lhs = std::move(lhs);
    s.rhs = std::move(rhs);
    return s;
}

bool booleanValued(const ASTExpr& e)
{
    if (e->kind == EK::UNARY) return e->unaryOp == UnaryOp::NOT;
    if (e->kind == EK::LITERAL) return std::holds_alternative<bool>(e->literal);
    return e->kind == EK::BINARY && (e->binaryOp == BinaryOp::EQ || e->binaryOp == BinaryOp::NOT_EQ ||
        e->binaryOp == BinaryOp::LT || e->binaryOp == BinaryOp::LE);
}

ASTExpr negate(ASTExpr e, bool conditionOnly)
{
    // As a value, `not not x` is `x` only when x is already a boolean.
    if (isNot(e) && (conditionOnly || booleanValued(e->children[0]))) return e->children[0];
    if (auto value = literalValue<bool>(e)) return literal(!*value);
    if (e->kind == EK::BINARY && (e->binaryOp == BinaryOp::EQ || e->binaryOp == BinaryOp::NOT_EQ))
        return binary(e->binaryOp == BinaryOp::EQ ? BinaryOp::NOT_EQ : BinaryOp::EQ, e->children[0], e->children[1]);
    // !(a <= b) is not a > b for NaN or arbitrary comparison metamethods.
    return unary(UnaryOp::NOT, e);
}

bool identifier(std::string_view name)
{
    if (name.empty() || !isIdentifierStart(name[0])) return false;
    for (unsigned char c : name)
        if (!isIdentifierChar(c)) return false;
    static const std::set<std::string_view> keywords = {"and", "break", "do", "else", "elseif", "end", "false", "for",
        "function", "if", "in", "local", "nil", "not", "or", "repeat", "return", "then", "true", "until", "while"};
    return !keywords.count(name);
}

std::string privateName(ASTSymbolId owner, IRPrivateMember member)
{
    return std::string(member.method ? "_method" : "_field") + std::to_string(owner + 1) + "_" +
        std::to_string(member.offset + 1);
}

bool isNameChain(const ASTExpr& e)
{
    if (e->kind == EK::SYMBOL) return true;
    if (e->kind == EK::GLOBAL) return identifier(e->name);
    return e->kind == EK::INDEX && !e->name.empty() && isNameChain(e->children[0]);
}

std::optional<std::string> functionStatementName(const ASTExpr& target)
{
    if (target->kind == EK::GLOBAL && identifier(target->name)) return target->name;
    if (target->kind == EK::INDEX && !target->name.empty() && isNameChain(target->children[0])) return target->name;
    return std::nullopt;
}

bool keepsFunctionName(const ASTContext& ast, const ASTExpr& e, const std::optional<std::string>& name)
{
    return !ast.functionNames || e->function->debugname == name;
}

namespace
{
// Numbers compare by value and sign; all NaNs are equal.
bool equalLiteral(const ASTLiteral& a, const ASTLiteral& b)
{
    auto lhs = std::get_if<double>(&a), rhs = std::get_if<double>(&b);
    if (lhs && rhs)
        return (*lhs == *rhs && std::signbit(*lhs) == std::signbit(*rhs)) || (std::isnan(*lhs) && std::isnan(*rhs));
    return a == b;
}
} // namespace

bool equalExpr(const ASTExpr& a, const ASTExpr& b)
{
    if (!a || !b) return a == b;
    if (a->kind != b->kind || a->name != b->name || a->symbol != b->symbol || a->children.size() != b->children.size() ||
        a->multret != b->multret || a->tableCall != b->tableCall || a->argumentsBeforeCallee != b->argumentsBeforeCallee ||
        a->function || b->function || !a->fields.empty() || !b->fields.empty())
        return false;
    if (a->kind == EK::LITERAL) return equalLiteral(a->literal, b->literal);
    if (a->kind == EK::UNARY && a->unaryOp != b->unaryOp) return false;
    if (a->kind == EK::BINARY && a->binaryOp != b->binaryOp) return false;
    for (size_t i = 0; i < a->children.size(); ++i)
        if (!equalExpr(a->children[i], b->children[i])) return false;
    return true;
}

void eachBlock(ASTBlock& block, const std::function<void(ASTExpr&)>& visit, bool closures)
{
    for (auto& s : block)
    {
        for (auto& e : s.lhs) eachExpr(e, visit, closures);
        for (auto& e : s.rhs) eachExpr(e, visit, closures);
        eachExpr(s.condition, visit, closures);
        eachBlock(s.body, visit, closures);
        eachBlock(s.alternative, visit, closures);
    }
}

void eachExpr(ASTExpr& e, const std::function<void(ASTExpr&)>& visit, bool closures)
{
    if (!e) return;
    visit(e);
    for (auto& child : e->children) eachExpr(child, visit, closures);
    for (auto& field : e->fields)
    {
        eachExpr(field.key, visit, closures);
        eachExpr(field.value, visit, closures);
    }
    if (closures && e->function) eachBlock(e->function->body, visit, closures);
}

unsigned occurrences(const ASTExpr& e, ASTSymbolId id)
{
    if (!e) return 0;
    unsigned result = e->kind == EK::SYMBOL && e->symbol == id;
    for (auto& child : e->children) result += occurrences(child, id);
    for (auto& field : e->fields) result += occurrences(field.key, id) + occurrences(field.value, id);
    return result;
}

void substitute(ASTExpr& e, ASTSymbolId id, const ASTExpr& value)
{
    if (!e) return;
    if (e->kind == EK::SYMBOL && e->symbol == id)
    {
        e = value;
        return;
    }
    for (auto& child : e->children) substitute(child, id, value);
    for (auto& field : e->fields)
    {
        substitute(field.key, id, value);
        substitute(field.value, id, value);
    }
}

void substitute(ASTStatement& s, ASTSymbolId id, const ASTExpr& value)
{
    for (auto& e : s.lhs)
        if (e->kind != EK::SYMBOL) substitute(e, id, value);
    for (auto& e : s.rhs) substitute(e, id, value);
    substitute(s.condition, id, value);
}

Usage usage(const ASTContext& ast, bool releases)
{
    Usage result{std::vector<unsigned>(ast.symbols.size()), std::vector<unsigned>(ast.symbols.size())};
    std::function<void(const ASTExpr&)> read;
    std::function<void(const ASTBlock&)> block;
    read = [&](const ASTExpr& e) {
        if (!e) return;
        if (e->kind == EK::SYMBOL) ++result.reads[e->symbol];
        for (auto& c : e->children) read(c);
        for (auto& f : e->fields)
        {
            read(f.key);
            read(f.value);
        }
        if (e->function) block(e->function->body);
    };
    block = [&](const ASTBlock& body) {
        for (const auto& s : body)
        {
            if (s.release && !releases) continue;
            // A SETLIST's target is the table it stores into: a read.
            for (const auto& e : s.lhs)
                if (e->kind == EK::SYMBOL && s.kind != SK::SETLIST) ++result.writes[e->symbol];
                else read(e);
            for (auto id : s.names) ++result.writes[id];
            for (const auto& e : s.rhs) read(e);
            read(s.condition);
            block(s.body);
            block(s.alternative);
        }
    };
    block(ast.entry->body);
    return result;
}
} // namespace ast_detail
