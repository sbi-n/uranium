#pragma once

// Helpers shared by the AST stages: building nodes, simple questions about a
// node, and walking expression trees.

#include "ast.h"

#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace ast_detail
{
using EK = ASTExpression::Kind;
using SK = ASTStatement::Kind;
using UnaryOp = ASTUnaryOp;
using BinaryOp = ASTBinaryOp;

// ---- Building nodes ----

ASTExpr expr(EK kind, std::string name = {}, std::vector<ASTExpr> children = {});
ASTExpr symbol(ASTSymbolId id);
ASTExpr literal(ASTLiteral value = {});
ASTExpr unary(UnaryOp op, ASTExpr operand);
ASTExpr binary(BinaryOp op, ASTExpr lhs, ASTExpr rhs);
ASTStatement assign(std::vector<ASTExpr> lhs, std::vector<ASTExpr> rhs);

// `not e`, simplified where that keeps its meaning. A condition only observes
// truthiness (`conditionOnly`); a value must stay exactly the same value.
ASTExpr negate(ASTExpr e, bool conditionOnly = true);

// ---- Questions about a node ----

template<typename T>
const T* literalValue(const ASTExpr& e)
{
    return e && e->kind == EK::LITERAL ? std::get_if<T>(&e->literal) : nullptr;
}

inline bool booleanLiteral(const ASTExpr& e, bool value)
{
    auto constant = literalValue<bool>(e);
    return constant && *constant == value;
}

inline bool isSymbol(const ASTExpr& e, ASTSymbolId id) { return e && e->kind == EK::SYMBOL && e->symbol == id; }
inline bool isCall(const ASTExpr& e) { return e->kind == EK::CALL || e->kind == EK::METHOD_CALL; }
inline bool isNot(const ASTExpr& e) { return e->kind == EK::UNARY && e->unaryOp == UnaryOp::NOT; }
inline bool isLogical(const ASTExpr& e)
{
    return e->kind == EK::BINARY && (e->binaryOp == BinaryOp::AND || e->binaryOp == BinaryOp::OR);
}

// `x = value`: a single local target and a single value.
inline bool isSymbolAssignment(const ASTStatement& s)
{
    return s.kind == SK::ASSIGN && s.lhs.size() == 1 && s.lhs[0]->kind == EK::SYMBOL && s.rhs.size() == 1;
}

// Comparisons, `not`, and boolean literals always produce booleans.
bool booleanValued(const ASTExpr& e);

// Whether `name` can be written as a Luau name (not a keyword).
bool identifier(std::string_view name);

// The bytecode stores private member offsets, but erases their names. The
// generated name includes the declaring binding, so nested classes can still
// access outer private slots.
std::string privateName(ASTSymbolId owner, IRPrivateMember member);

// Structural equality of expressions without functions or table constructors.
bool equalExpr(const ASTExpr& a, const ASTExpr& b);

// ---- Walking expression trees ----

// Visits every expression in preorder; with `closures`, also nested function bodies.
void eachExpr(ASTExpr& e, const std::function<void(ASTExpr&)>& visit, bool closures = true);
void eachBlock(ASTBlock& block, const std::function<void(ASTExpr&)>& visit, bool closures = true);

// How often `id` occurs in `e`, not counting nested function bodies.
unsigned occurrences(const ASTExpr& e, ASTSymbolId id);

// Replaces each occurrence of `id` with `value`. Doesn't descend into the
// substituted value: it can read `id` itself, as in folding `x = x + 1;
// x = f(x)` into `x = f(x + 1)`. A statement's own symbol targets are kept.
void substitute(ASTExpr& e, ASTSymbolId id, const ASTExpr& value);
void substitute(ASTStatement& s, ASTSymbolId id, const ASTExpr& value);

// Reads and writes of each symbol across the whole chunk, closures included.
struct Usage
{
    std::vector<unsigned> reads, writes;
};
Usage usage(const ASTContext& ast);
} // namespace ast_detail
