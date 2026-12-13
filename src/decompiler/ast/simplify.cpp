// Simplification of recovered statements: folding temporaries into the
// expressions that use them, rebuilding table constructors, and restoring
// source-level conditions and loops.
//
// These rewrites are kept separate from control-flow recovery. In particular,
// moving a load or call across another effect can change metamethods and
// captures, so every move below checks what it crosses.

#include "passes.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <unordered_set>

namespace ast_detail
{
namespace
{
// ---- What a moved value may cross ----

// Uses of `id` in the statement's own expressions: not its nested blocks, and
// not its local targets.
unsigned directUses(const ASTStatement& s, ASTSymbolId id)
{
    unsigned result = occurrences(s.condition, id);
    for (const auto& e : s.rhs) result += occurrences(e, id);
    for (const auto& e : s.lhs)
        if (e->kind != EK::SYMBOL) result += occurrences(e, id);
    return result;
}

// The direct uses (see directUses) of each statement receiving values during
// one inlining pass, with where each use sits. Indexing a statement once, then
// updating it per substitution, keeps a long run of temporaries flowing into
// one large table constructor linear. Only SYMBOL slots are ever replaced, so
// recorded slots and their parents stay valid for the pass.
struct DirectUses
{
    enum class Context : uint8_t { OTHER, ARGUMENT, FIELD_VALUE };
    struct Use
    {
        ASTExpr* slot;
        Context context;
        unsigned depth;        // Nesting depth of the slot.
        const ASTExpr* key;    // FIELD_VALUE: the field's key (null for a list field).
    };
    using Uses = std::unordered_map<ASTSymbolId, std::vector<Use>>;
    std::unordered_map<const ASTStatement*, Uses> statements;

    static void collect(ASTExpr& e, Context context, Uses& uses, unsigned depth = 0, const ASTExpr* key = nullptr)
    {
        if (!e) return;
        if (e->kind == EK::SYMBOL) uses[e->symbol].push_back({&e, context, depth, key});
        bool call = isCall(e);
        for (size_t i = 0; i < e->children.size(); ++i)
            collect(e->children[i], call && i ? Context::ARGUMENT : Context::OTHER, uses, depth + 1);
        for (auto& field : e->fields)
        {
            collect(field.key, Context::OTHER, uses, depth + 1);
            collect(field.value, Context::FIELD_VALUE, uses, depth + 1, &field.key);
        }
    }

    Uses& of(ASTStatement& s)
    {
        auto [it, inserted] = statements.try_emplace(&s);
        if (inserted)
        {
            for (auto& e : s.lhs)
                if (e->kind != EK::SYMBOL) collect(e, Context::OTHER, it->second);
            for (auto& e : s.rhs) collect(e, Context::OTHER, it->second);
            collect(s.condition, Context::OTHER, it->second);
        }
        return it->second;
    }
};

// The value is the same wherever it is evaluated: literals, locals written
// at most once (parameters: never) outside loops' control variables, and
// `not` of those.
bool stable(const ASTExpr& e, const ASTContext& ast, const Usage& uses)
{
    if (!e) return true;
    if (e->kind == EK::LITERAL) return true;
    if (e->kind == EK::SYMBOL)
    {
        const auto& info = ast.symbols[e->symbol];
        return !info.loopVariable && uses.writes[e->symbol] <= (info.parameter ? 0u : 1u);
    }
    if (isNot(e)) return stable(e->children[0], ast, uses);
    return false;
}

// These expressions neither execute user code nor snapshot a shared mutable
// binding. A closure's value captures have already been made explicit above.
bool passive(const ASTExpr& e, const ASTContext& ast)
{
    if (!e || e->kind == EK::LITERAL || e->kind == EK::VARARGS || e->kind == EK::FUNCTION) return true;
    if (e->kind == EK::SYMBOL) return !ast.symbols[e->symbol].captured;
    if (isNot(e)) return passive(e->children[0], ast);
    return e->kind == EK::TABLE && e->fields.empty();
}

bool writesSymbol(const ASTStatement& s, ASTSymbolId id)
{
    for (const auto& lhs : s.lhs)
        if (lhs->kind == EK::SYMBOL && lhs->symbol == id) return true;
    if (std::find(s.names.begin(), s.names.end(), id) != s.names.end()) return true;
    for (const auto& child : s.body)
        if (writesSymbol(child, id)) return true;
    for (const auto& child : s.alternative)
        if (writesSymbol(child, id)) return true;
    return false;
}

// Whether `value` can be evaluated after `s` instead of before it.
bool canMovePast(const ASTStatement& s, const ASTExpr& value, const ASTContext& ast)
{
    // Calls cannot reassign an uncaptured local. A copy can cross unrelated
    // effects, but must stop at any direct or conditional write to its source.
    if (value->kind == EK::SYMBOL && !ast.symbols[value->symbol].captured) return !writesSymbol(s, value->symbol);
    if (s.kind != SK::ASSIGN) return false;
    for (const auto& lhs : s.lhs)
        if (lhs->kind != EK::SYMBOL || ast.symbols[lhs->symbol].captured || occurrences(value, lhs->symbol)) return false;
    for (const auto& rhs : s.rhs)
        if (!passive(rhs, ast)) return false;
    return true;
}

// Whether the first use of `id` in evaluation order runs unconditionally and
// before anything that could change the value (`barrier`).
bool firstUse(const ASTExpr& e, ASTSymbolId id, bool& barrier, bool conditional, const ASTContext& ast, const Usage& uses)
{
    if (!e) return false;
    if (e->kind == EK::SYMBOL && e->symbol == id) return !barrier && !conditional;
    for (size_t i = 0; i < e->children.size(); ++i)
    {
        // Luau compiles fast-call arguments before the fallback callee lookup.
        // Inspect that order so the lookup does not block folding its arguments.
        size_t child = e->kind == EK::CALL && e->argumentsBeforeCallee ? (i + 1) % e->children.size() : i;
        bool shortCircuited = (isLogical(e) && child == 1) || (e->kind == EK::CONDITIONAL && child > 0);
        if (firstUse(e->children[child], id, barrier, conditional || shortCircuited, ast, uses)) return true;
    }
    for (auto& f : e->fields)
        if (firstUse(f.key, id, barrier, conditional, ast, uses) || firstUse(f.value, id, barrier, conditional, ast, uses))
            return true;
    if (!stable(e, ast, uses) && !passive(e, ast)) barrier = true;
    return false;
}

// Whether `value`, defined just before `s`, can replace the use of `id` in `s`.
bool canInline(const ASTStatement& s, ASTSymbolId id, const ASTExpr& value, const ASTContext& ast, const Usage& uses)
{
    if (stable(value, ast, uses)) return true;
    if (s.kind == SK::WHILE || s.kind == SK::REPEAT) return false;
    // A later assignment or loop iteration does not require a snapshot for
    // this expression: its local writes happen after the operands are read.
    if (value->kind == EK::SYMBOL && !ast.symbols[value->symbol].captured) return true;
    bool barrier = false;
    for (auto& e : s.lhs)
        // An assignment evaluates the table and key, but does not read the
        // indexed value. The actual store happens after evaluating the RHS;
        // a local or global target is not evaluated at all.
        if (e->kind == EK::INDEX)
        {
            for (auto& child : e->children)
                if (firstUse(child, id, barrier, false, ast, uses)) return true;
        }
        else if (e->kind != EK::SYMBOL && e->kind != EK::GLOBAL && firstUse(e, id, barrier, false, ast, uses)) return true;
    for (auto& e : s.rhs)
        if (firstUse(e, id, barrier, false, ast, uses)) return true;
    return firstUse(s.condition, id, barrier, false, ast, uses);
}

// The name a field gives a function stored in it: a `name = value` field.
std::optional<std::string> fieldName(const ASTExpr& key)
{
    auto text = literalValue<std::string>(key);
    if (text && identifier(*text)) return *text;
    return std::nullopt;
}

// Whether a closure can be constructed at `use` instead of its definition:
// as a call argument, a field value, or the value stored to a table field or
// global. Construction runs no user code, and value captures are explicit
// snapshots, so only its name and loop conditions, which would create a new
// function on every iteration, constrain the move. A store or field can be
// printed anonymously (`t.x = function`, `["x"] = function`) or, under the
// function's own name, as `function t.x` or a `{x = function}` field; an
// argument is always anonymous.
bool canMoveFunction(const ASTStatement& s, const DirectUses::Use& use, const ASTExpr& value, const ASTContext& ast)
{
    if (s.kind == SK::WHILE || s.kind == SK::REPEAT) return false;
    std::optional<std::string> name;
    if (use.context == DirectUses::Context::FIELD_VALUE) name = use.key ? fieldName(*use.key) : std::nullopt;
    else if (use.context == DirectUses::Context::OTHER)
    {
        if (s.kind != SK::ASSIGN || s.lhs.size() != 1 || s.rhs.size() != 1 || use.slot != &s.rhs[0] ||
            (s.lhs[0]->kind != EK::INDEX && s.lhs[0]->kind != EK::GLOBAL))
            return false;
        name = functionStatementName(s.lhs[0]);
    }
    return keepsFunctionName(ast, value, std::nullopt) || (name && keepsFunctionName(ast, value, name));
}

// Whether `slot` is the local a function statement's name chain starts from
// (`x` in `function x.a.b()`), where only another name chain keeps the
// statement form, and with it the function's name.
bool functionStatementRoot(const ASTStatement& s, const ASTExpr* slot, const ASTContext& ast)
{
    if (s.kind != SK::ASSIGN || s.lhs.size() != 1 || s.rhs.size() != 1 || s.rhs[0]->kind != EK::FUNCTION ||
        s.lhs[0]->kind != EK::INDEX)
        return false;
    auto name = functionStatementName(s.lhs[0]);
    if (!name || !keepsFunctionName(ast, s.rhs[0], name) || keepsFunctionName(ast, s.rhs[0], std::nullopt)) return false;
    const ASTExpr* root = &s.lhs[0]->children[0];
    while ((*root)->kind == EK::INDEX) root = &(*root)->children[0];
    return root == slot;
}

// Nested operands occupy registers until their parent evaluates, and Luau
// has 255. Folding a long chain of temporaries (`x = f(x)` repeated) into one
// expression would exceed that, so values this deep stay separate statements.
constexpr unsigned inlineDepthLimit = 48;

unsigned exprDepth(const ASTExpr& e, unsigned limit = inlineDepthLimit + 1)
{
    if (!e || !limit) return 0;
    unsigned result = 0;
    for (const auto& child : e->children) result = std::max(result, exprDepth(child, limit - 1));
    for (const auto& field : e->fields)
        result = std::max({result, exprDepth(field.key, limit - 1), exprDepth(field.value, limit - 1)});
    return result + 1;
}

// Moves `value` into its only use, in `s` or (for stable values) a statement
// nested in it. Returns whether it did.
bool inlineUse(ASTStatement& s, ASTSymbolId id, const ASTExpr& value, const ASTContext& ast, const Usage& uses,
    DirectUses* cache = nullptr)
{
    const unsigned valueDepth = exprDepth(value);
    if (valueDepth > inlineDepthLimit) return false;
    if (s.kind == SK::CLASS && value->kind != EK::SYMBOL && value->kind != EK::GLOBAL) return false;
    if (cache)
    {
        auto& index = cache->of(s);
        auto found = index.find(id);
        if (found != index.end() && found->second.size() == 1)
        {
            auto use = found->second[0];
            if (functionStatementRoot(s, use.slot, ast) && !isNameChain(value)) return false;
            if (use.depth + valueDepth <= inlineDepthLimit &&
                (value->kind == EK::FUNCTION ? canMoveFunction(s, use, value, ast) : canInline(s, id, value, ast, uses)))
            {
                *use.slot = value;
                index.erase(found);
                DirectUses::collect(*use.slot, use.context, index, use.depth, use.key);
                return true;
            }
        }
    }
    // Without the index (statements nested in `s`), only stable values move,
    // and a function is not one.
    else if (directUses(s, id) == 1 && value->kind != EK::FUNCTION && canInline(s, id, value, ast, uses))
    {
        substitute(s, id, value);
        return true;
    }
    // Only immutable values can move into a branch or be evaluated repeatedly
    // in a loop. Calls and other observable evaluations stay on their path.
    if (stable(value, ast, uses))
    {
        for (auto& child : s.body)
            if (inlineUse(child, id, value, ast, uses)) return true;
        for (auto& child : s.alternative)
            if (inlineUse(child, id, value, ast, uses)) return true;
    }
    return false;
}

void removeStatements(ASTBlock& block, const std::vector<bool>& removed)
{
    size_t index = 0;
    std::erase_if(block, [&](const ASTStatement&) { return removed[index++]; });
}

// ---- Table constructors ----

bool passiveConstruction(const ASTExpr& e, const ASTContext& ast)
{
    if (!e || e->kind != EK::TABLE) return passive(e, ast);
    for (const auto& field : e->fields)
        if (!passiveConstruction(field.key, ast) || !passiveConstruction(field.value, ast)) return false;
    return true;
}

// Whether `s` mentions `id` anywhere, closures included.
bool references(const ASTStatement& s, ASTSymbolId id)
{
    bool found = std::find(s.names.begin(), s.names.end(), id) != s.names.end();
    auto check = [&](const ASTExpr& root) {
        auto e = root;
        eachExpr(e, [&](ASTExpr& value) { found |= value->kind == EK::SYMBOL && value->symbol == id; });
    };
    for (const auto& e : s.lhs) check(e);
    for (const auto& e : s.rhs) check(e);
    check(s.condition);
    for (const auto& child : s.body) found = found || references(child, id);
    for (const auto& child : s.alternative) found = found || references(child, id);
    return found;
}

// A constructor whose list values need control flow (`{a and b or c, f()}`)
// leaves statements between the allocation and its SETLIST. Creating a table
// is unobservable, so move it down to the SETLIST, which can then fold, unless
// a statement in between assigns a variable its fields read.
bool sinkTables(ASTBlock& block, const ASTContext& ast)
{
    bool changed = false;
    for (size_t i = block.size(); i-- > 0;)
    {
        const auto& init = block[i];
        if (!isSymbolAssignment(init) || init.rhs[0]->kind != EK::TABLE || ast.symbols[init.lhs[0]->symbol].captured ||
            !passiveConstruction(init.rhs[0], ast))
            continue;
        auto id = init.lhs[0]->symbol;
        size_t j = i + 1;
        while (j < block.size() && !references(block[j], id)) ++j;
        if (j == i + 1 || j == block.size() || block[j].kind != SK::SETLIST || !isSymbol(block[j].lhs[0], id)) continue;
        std::vector<ASTSymbolId> operands;
        auto table = init.rhs[0];
        eachExpr(table, [&](ASTExpr& e) {
            if (e->kind == EK::SYMBOL) operands.push_back(e->symbol);
        }, false);
        bool overwritten = false;
        for (size_t k = i + 1; k < j && !overwritten; ++k)
            for (auto operand : operands)
                if (writesSymbol(block[k], operand))
                {
                    overwritten = true;
                    break;
                }
        if (overwritten) continue;
        std::rotate(block.begin() + i, block.begin() + i + 1, block.begin() + j);
        changed = true;
    }
    return changed;
}

// Facts about a constructor's fields, maintained as fields are appended.
// Only placeholder constants are ever removed, and those contribute no
// dependencies, effects, or list entries.
struct ConstructorFields
{
    const ASTContext& ast;
    std::unordered_set<ASTSymbolId> dependencies;
    std::unordered_set<ASTLiteral> literalKeys; // May retain keys of removed fields.
    bool capturedDependency = false;
    bool effects = false; // A field is neither a literal nor a local.
    int64_t listLength = 0;

    static bool literalKey(const ASTExpr& key)
    {
        auto number = literalValue<double>(key);
        return key->kind == EK::LITERAL && (!number || !std::isnan(*number));
    }

    void track(ASTTableField& field)
    {
        auto record = [&](ASTExpr& e) {
            if (e->kind == EK::SYMBOL && dependencies.insert(e->symbol).second && ast.symbols[e->symbol].captured)
                capturedDependency = true;
        };
        eachExpr(field.key, record, false);
        eachExpr(field.value, record, false);
        for (const auto& e : {field.key, field.value})
            if (e && e->kind != EK::LITERAL && e->kind != EK::SYMBOL) effects = true;
        if (!field.key) ++listLength;
        else if (literalKey(field.key)) literalKeys.insert(field.key->literal);
    }

    // Whether a constant key names a slot already filled by a list field.
    bool listSlot(const ASTExpr& key) const
    {
        auto slot = literalValue<double>(key);
        return slot && *slot >= 1 && *slot <= double(listLength) && std::trunc(*slot) == *slot;
    }
};

// `t[k] = v` or a SETLIST into the table bound to `id`.
bool storesInto(const ASTStatement& s, ASTSymbolId id)
{
    if (s.lhs.size() != 1) return false;
    if (s.kind == SK::SETLIST) return isSymbol(s.lhs[0], id);
    return s.kind == SK::ASSIGN && s.lhs[0]->kind == EK::INDEX && isSymbol(s.lhs[0]->children[0], id);
}

// For a captured table: moving its construction past `s` is safe only while
// no user code can observe it. A callback capturing the table also ends the
// region.
bool unobservable(ASTStatement& s, ASTSymbolId id, bool fresh, const ASTContext& ast)
{
    bool safe = true;
    auto check = [&](ASTExpr& e) {
        safe &= fresh || passiveConstruction(e, ast);
        eachExpr(e, [&](ASTExpr& value) {
            if (value->kind == EK::SYMBOL && value->symbol == id) safe = false;
        });
    };
    for (auto& rhs : s.rhs) check(rhs);
    for (auto& lhs : s.lhs)
        if (lhs->kind == EK::INDEX && lhs->children.size() > 1) check(lhs->children[1]);
    return safe;
}

// Whether an unrelated statement keeps the constructor from moving past it.
bool interferes(const ASTStatement& s, ASTSymbolId id, const ConstructorFields& fields, const ASTContext& ast)
{
    bool conflict = directUses(s, id) != 0;
    for (const auto& lhs : s.lhs)
        conflict |= lhs->kind != EK::SYMBOL || lhs->symbol == id || fields.dependencies.count(lhs->symbol);
    // Creating an unrelated callback does not expose this table or
    // execute the callback.
    if (fields.capturedDependency)
        for (auto& rhs : s.rhs)
            if (rhs->kind != EK::LITERAL && rhs->kind != EK::SYMBOL) conflict = true;
    if (fields.effects)
    {
        for (const auto& lhs : s.lhs)
            if (lhs->kind == EK::SYMBOL && ast.symbols[lhs->symbol].captured) conflict = true;
        for (const auto& rhs : s.rhs)
            if (rhs->kind != EK::LITERAL && !(rhs->kind == EK::SYMBOL && !ast.symbols[rhs->symbol].captured)) conflict = true;
    }
    return conflict;
}

// Appends the store `s` into the table to its constructor's fields. Returns
// false, changing nothing, when the store can't be a field.
bool appendStore(ASTExpression& table, const ASTStatement& s, ASTSymbolId id, ConstructorFields& fields)
{
    bool self = false;
    for (const auto& rhs : s.rhs) self |= occurrences(rhs, id) != 0;
    if (s.lhs[0]->children.size() > 1) self |= occurrences(s.lhs[0]->children[1], id) != 0;
    if (self) return false;
    size_t appended = table.fields.size();
    if (s.kind == SK::SETLIST)
    {
        int64_t next = fields.listLength + 1;
        if (!s.rhs.empty() && s.rhs.back()->multret && s.firstIndex != next) return false;
        for (const auto& value : s.rhs)
            if (value->kind == EK::FUNCTION && !keepsFunctionName(fields.ast, value, std::nullopt)) return false;
        for (size_t k = 0; k < s.rhs.size(); ++k)
        {
            int64_t index = s.firstIndex + int64_t(k);
            table.fields.push_back({index == next ? nullptr : literal(double(index)), s.rhs[k]});
            if (index == next) ++next;
        }
    }
    else
    {
        auto lhs = s.lhs[0];
        auto key = lhs->name.empty() ? lhs->children[1] : literal(lhs->name);
        if (fields.listSlot(key)) return false;
        // `t.name = function` names the function only as a function statement.
        if (s.rhs[0]->kind == EK::FUNCTION && !keepsFunctionName(fields.ast, s.rhs[0], fieldName(key))) return false;
        // DUPTABLE templates may contain placeholder values. Discard
        // overwritten constants without retaining duplicate record keys.
        if (ConstructorFields::literalKey(key) && fields.literalKeys.count(key->literal))
            std::erase_if(table.fields, [&](const ASTTableField& field) {
                return field.key && field.key->kind == EK::LITERAL && field.key->literal == key->literal &&
                    field.value->kind == EK::LITERAL;
            });
        appended = table.fields.size();
        table.fields.push_back({key, s.rhs[0]});
    }
    for (size_t k = appended; k < table.fields.size(); ++k) fields.track(table.fields[k]);
    return true;
}

// Folds `t = {}; t.x = 1; t[1] = f()` back into `t = {x = 1, f()}`.
bool foldTables(ASTBlock& block, const ASTContext& ast, const Usage& uses)
{
    bool changed = sinkTables(block, ast);
    std::vector<bool> removed(block.size());
    for (size_t i = 0; i < block.size(); ++i)
    {
        if (!isSymbolAssignment(block[i]) || block[i].rhs[0]->kind != EK::TABLE) continue;
        auto id = block[i].lhs[0]->symbol;
        auto table = block[i].rhs[0];
        // A closure can only hold a binding defined once after this definition,
        // so until one is created, no user code can observe the new table.
        const bool fresh = uses.writes[id] == 1;
        if (ast.symbols[id].captured && !fresh && !passiveConstruction(table, ast)) continue;
        ConstructorFields fields{ast};
        for (auto& field : table->fields) fields.track(field);
        for (size_t j = i + 1; j < block.size(); ++j)
        {
            // Only the final list field can expand to multiple values.
            if (!table->fields.empty() && !table->fields.back().key && table->fields.back().value->multret) break;
            auto& s = block[j];
            if (s.kind != SK::ASSIGN && s.kind != SK::SETLIST) break;
            if (ast.symbols[id].captured && !unobservable(s, id, fresh, ast)) break;
            if (!storesInto(s, id))
            {
                if (interferes(s, id, fields, ast)) break;
                continue;
            }
            if (!appendStore(*table, s, id, fields)) break;
            // Place construction after the value computations, at the original
            // store. No table reference escapes across the moved allocation.
            block[j] = std::move(block[i]);
            removed[i] = true;
            i = j;
            changed = true;
        }
    }
    if (changed) removeStatements(block, removed);
    return changed;
}

// ---- Conditions ----

// Only truthiness is observed in conditions. Here a false-valued conditional
// can use and/or even when its operands themselves can be nil or non-booleans.
bool simplifyCondition(ASTExpr& e)
{
    if (!e) return false;
    bool changed = false;
    if (e->kind == EK::CONDITIONAL)
    {
        auto yes = e->children[1], no = e->children[2];
        auto falsy = [](const ASTExpr& value) { return booleanLiteral(value, false) || literalValue<std::monostate>(value); };
        if (falsy(no))
        {
            e = binary(BinaryOp::AND, e->children[0], yes);
            changed = true;
        }
        else if (falsy(yes))
        {
            e = binary(BinaryOp::AND, negate(e->children[0]), no);
            changed = true;
        }
        else if (booleanLiteral(yes, true))
        {
            e = binary(BinaryOp::OR, e->children[0], no);
            changed = true;
        }
        else if (booleanLiteral(no, true))
        {
            e = binary(BinaryOp::OR, negate(e->children[0]), yes);
            changed = true;
        }
    }
    if (isNot(e) || isLogical(e))
    {
        // Expressions can be shared with assignments where their exact value
        // still matters; don't rewrite children through those shared pointers.
        e = std::make_shared<ASTExpression>(*e);
        for (auto& child : e->children) changed |= simplifyCondition(child);
    }
    return changed;
}

// Simplifies the operands of a value whose own value never escapes: an
// if-expression's condition, `not x`, and `x` in `(x and b) or c` and
// `(x or b) and c` (when x decides, the result is c or b, never x).
bool simplifyValue(ASTExpr& e)
{
    if (!e || e->kind == EK::FUNCTION) return false;
    bool changed = false;
    auto condition = [&](ASTExpr& node, size_t index) {
        auto copy = std::make_shared<ASTExpression>(*node);
        if (simplifyCondition(copy->children[index]))
        {
            node = copy;
            changed = true;
        }
    };
    if (e->kind == EK::CONDITIONAL || isNot(e)) condition(e, 0);
    if (isLogical(e))
    {
        auto& left = e->children[0];
        auto inner = e->binaryOp == BinaryOp::OR ? BinaryOp::AND : BinaryOp::OR;
        if (left->kind == EK::BINARY && left->binaryOp == inner)
        {
            auto copy = std::make_shared<ASTExpression>(*e);
            auto innerCopy = std::make_shared<ASTExpression>(*left);
            if (simplifyCondition(innerCopy->children[0]))
            {
                copy->children[0] = innerCopy;
                e = copy;
                changed = true;
            }
        }
    }
    for (size_t i = 0; i < e->children.size(); ++i)
    {
        auto child = e->children[i];
        if (simplifyValue(child))
        {
            auto copy = std::make_shared<ASTExpression>(*e);
            copy->children[i] = child;
            e = copy;
            changed = true;
        }
    }
    return changed;
}

// ---- Statements ----

bool hasContinue(const ASTBlock& block)
{
    for (const auto& s : block)
    {
        if (s.kind == SK::CONTINUE) return true;
        if ((s.kind == SK::IF || s.kind == SK::DO) && (hasContinue(s.body) || hasContinue(s.alternative))) return true;
    }
    return false;
}

// `if c then <action> end`.
bool isGuard(const ASTStatement& s, SK action)
{
    return s.kind == SK::IF && s.alternative.empty() && s.body.size() == 1 && s.body[0].kind == action;
}

// Short-circuit values compile to tests that also keep the value: for
// `r = t and b or c`, a flag holds `t and b`, then `if not flag then r = c end`.
// Rejoins such a pair (and literal-initialized variants) into one assignment.
bool joinShortCircuits(ASTBlock& block, const ASTContext& ast, const Usage& uses)
{
    auto negationOf = [](const ASTExpr& e, ASTSymbolId id) { return e && isNot(e) && isSymbol(e->children[0], id); };
    bool changed = false;
    std::vector<bool> removed(block.size());
    for (size_t i = 0; i + 1 < block.size(); ++i)
    {
        auto& first = block[i];
        auto& second = block[i + 1];
        if (second.kind != SK::IF || !second.alternative.empty() || second.body.size() != 1 ||
            !isSymbolAssignment(second.body[0]))
            continue;
        const auto r = second.body[0].lhs[0]->symbol;
        const auto c = second.body[0].rhs[0];
        if (ast.symbols[r].captured || occurrences(c, r)) continue;
        // `r = true; if p then r = c end` and `r = false; if p then r = c end`.
        if (isSymbolAssignment(first) && first.lhs[0]->symbol == r && literalValue<bool>(first.rhs[0]) &&
            !occurrences(second.condition, r))
        {
            const auto& p = second.condition;
            ASTExpr value;
            if (*literalValue<bool>(first.rhs[0])) value = binary(BinaryOp::OR, negate(p, false), c);
            else value = booleanValued(p) ? binary(BinaryOp::AND, p, c) : expr(EK::CONDITIONAL, {}, {p, c, literal(false)});
            first.rhs[0] = value;
            removed[i + 1] = true;
            changed = true;
            ++i;
            continue;
        }
        // `if t then r = b; f = g(r) else f = false end; if h(f) then r = c end`
        // with g and h each the identity or `not`.
        if (first.kind != SK::IF || first.body.size() != 2 || first.alternative.size() != 1) continue;
        const auto& assignValue = first.body[0];
        const auto& assignFlag = first.body[1];
        const auto& clearFlag = first.alternative[0];
        if (!isSymbolAssignment(assignValue) || !isSymbolAssignment(assignFlag) || !isSymbolAssignment(clearFlag) ||
            assignValue.lhs[0]->symbol != r)
            continue;
        const auto f = assignFlag.lhs[0]->symbol;
        if (f == r || clearFlag.lhs[0]->symbol != f || !booleanLiteral(clearFlag.rhs[0], false)) continue;
        if (ast.symbols[f].captured || uses.reads[f] != 1 || uses.writes[f] != 2 || occurrences(c, f)) continue;
        bool negatedFlag = negationOf(assignFlag.rhs[0], r);
        if (!negatedFlag && !isSymbol(assignFlag.rhs[0], r)) continue;
        bool skipWhenSet = negationOf(second.condition, f);
        if (!skipWhenSet && !isSymbol(second.condition, f)) continue;
        // Only the truthiness of `t` is observed in all the forms below.
        auto t = first.condition;
        simplifyCondition(t);
        const auto& b = assignValue.rhs[0];
        ASTExpr value;
        if (skipWhenSet)
            // r = if t then (b or c) else c,   or   r = if t then (b and c) else c.
            value = negatedFlag ? binary(BinaryOp::AND, binary(BinaryOp::OR, negate(t), b), c)
                                : binary(BinaryOp::OR, binary(BinaryOp::AND, t, b), c);
        else if (!negatedFlag)
            // r = if t then (b and c) else r.
            value = isSymbol(t, r) ? binary(BinaryOp::AND, binary(BinaryOp::AND, t, b), c)
                                   : expr(EK::CONDITIONAL, {}, {t, binary(BinaryOp::AND, b, c), symbol(r)});
        else
            // r = if t then (b or c) else r.
            value = negationOf(t, r) ? binary(BinaryOp::OR, binary(BinaryOp::OR, symbol(r), b), c)
                                     : expr(EK::CONDITIONAL, {}, {t, binary(BinaryOp::OR, b, c), symbol(r)});
        first = assign({symbol(r)}, {value});
        removed[i + 1] = true;
        changed = true;
        ++i;
    }
    removeStatements(block, removed);
    return changed;
}

// `if c then x = a else x = b end` as one assignment, `x = if c then a else b`
// or a simpler equivalent. `if x then x = a end` is `x = x and a`.
bool foldConditionalAssignment(ASTStatement& s)
{
    if (s.kind != SK::IF || s.body.size() != 1 || !isSymbolAssignment(s.body[0])) return false;
    auto lhs = s.body[0].lhs[0];
    auto yes = s.body[0].rhs[0];
    if (s.alternative.empty() && (equalExpr(s.condition, lhs) || (isNot(s.condition) && equalExpr(s.condition->children[0], lhs))))
    {
        auto op = s.condition->kind == EK::UNARY ? BinaryOp::OR : BinaryOp::AND;
        s = assign({lhs}, {binary(op, lhs, yes)});
        return true;
    }
    if (s.alternative.size() != 1 || s.alternative[0].kind != SK::ASSIGN || s.alternative[0].lhs.size() != 1 ||
        !equalExpr(lhs, s.alternative[0].lhs[0]) || s.alternative[0].rhs.size() != 1)
        return false;
    auto no = s.alternative[0].rhs[0];
    ASTExpr value;
    if (booleanLiteral(yes, false) && booleanLiteral(no, true)) value = negate(s.condition, false);
    else if (booleanLiteral(yes, true) && booleanLiteral(no, false))
        value = booleanValued(s.condition) ? s.condition : unary(UnaryOp::NOT, unary(UnaryOp::NOT, s.condition));
    else if (yes->kind == EK::BINARY && yes->binaryOp == BinaryOp::OR && equalExpr(yes->children[1], no))
        value = binary(BinaryOp::OR, binary(BinaryOp::AND, s.condition, yes->children[0]), no);
    else value = expr(EK::CONDITIONAL, {}, {s.condition, yes, no});
    s = assign({lhs}, {value});
    return true;
}

bool simplifyClosures(ASTStatement& s, ASTContext& ast, const Usage& uses)
{
    bool changed = false;
    auto nested = [&](ASTExpr& e) {
        if (e->function) changed |= simplify(e->function->body, ast, uses);
    };
    for (auto& e : s.lhs) eachExpr(e, nested, false);
    for (auto& e : s.rhs) eachExpr(e, nested, false);
    eachExpr(s.condition, nested, false);
    return changed;
}

// `local C = class ...; Name = C`, with C read only there, is the global
// class declaration `Name = class ...`.
bool mergeClassStore(ASTBlock& block, size_t i, std::vector<bool>& removed, const Usage& uses)
{
    auto& s = block[i];
    if (s.kind != SK::CLASS || s.lhs[0]->kind != EK::SYMBOL || i + 1 >= block.size()) return false;
    const auto& store = block[i + 1];
    if (store.kind != SK::ASSIGN || store.lhs.size() != 1 || store.lhs[0]->kind != EK::GLOBAL ||
        store.lhs[0]->name != s.classInfo->shape.name || store.rhs.size() != 1 || !equalExpr(store.rhs[0], s.lhs[0]) ||
        uses.reads[s.lhs[0]->symbol] != 1)
        return false;
    s.lhs = store.lhs;
    removed[i + 1] = true;
    return true;
}

// Moves temporaries (`x = value` with x read once) into their use, and drops
// unused ones. Visits definitions from last to first: once a later temporary
// moves into its use, the one before it is adjacent to that use too, so a run
// of n temporaries (a large table constructor) folds in one pass instead of n.
bool inlineTemporaries(ASTBlock& block, ASTContext& ast, const Usage& uses)
{
    bool changed = false;
    std::vector<bool> removed(block.size());
    DirectUses direct;
    for (size_t i = block.size(); i-- > 0;)
    {
        auto& s = block[i];
        changed |= mergeClassStore(block, i, removed, uses);
        if (!isSymbolAssignment(s) || s.release) continue;
        auto id = s.lhs[0]->symbol;
        if (isSymbol(s.rhs[0], id))
        {
            removed[i] = true; // x = x
            changed = true;
            continue;
        }
        const auto& info = ast.symbols[id];
        if (info.captured || info.parameter || info.loopVariable || uses.writes[id] != 1) continue;
        if (info.kind == ASTSymbol::Kind::FUNCTION && s.rhs[0]->kind != EK::FUNCTION) continue;
        if (uses.reads[id] == 0 && (stable(s.rhs[0], ast, uses) || s.rhs[0]->kind == EK::VARARGS))
        {
            removed[i] = true;
            changed = true;
            continue;
        }
        if (uses.reads[id] == 0 && isCall(s.rhs[0]))
        {
            s.kind = SK::EXPRESSION;
            s.lhs.clear();
            changed = true;
            continue;
        }
        if (uses.reads[id] != 1) continue;
        for (size_t j = i + 1; j < block.size(); ++j)
        {
            if (removed[j]) continue; // Already moved into a later statement.
            if (inlineUse(block[j], id, s.rhs[0], ast, uses, &direct))
            {
                removed[i] = true;
                changed = true;
                break;
            }
            // Constructing a callback does not execute its body. Its value
            // captures are explicit snapshots, so it can move past effects
            // to its sole argument use in this same block.
            if (s.rhs[0]->kind != EK::FUNCTION && !stable(s.rhs[0], ast, uses) && !canMovePast(block[j], s.rhs[0], ast)) break;
        }
    }
    removeStatements(block, removed);
    return changed;
}

// Merges iterator triplets back into their originating multiple-result call:
// `a, b, c = pairs(t); for k, v in a, b, c` is `for k, v in pairs(t)`.
bool mergeIteratorCalls(ASTBlock& block, const Usage& uses)
{
    bool changed = false;
    std::vector<bool> removed(block.size());
    for (size_t i = 0; i + 1 < block.size(); ++i)
    {
        auto& a = block[i];
        auto& b = block[i + 1];
        if (a.kind != SK::ASSIGN || a.lhs.size() != 3 || a.rhs.size() != 1 || b.kind != SK::GENERIC_FOR || b.rhs.size() != 3)
            continue;
        bool match = true;
        for (size_t j = 0; j < 3; ++j)
            match &= a.lhs[j]->kind == EK::SYMBOL && b.rhs[j]->kind == EK::SYMBOL && a.lhs[j]->symbol == b.rhs[j]->symbol &&
                uses.reads[a.lhs[j]->symbol] == 1;
        if (match)
        {
            b.rhs = a.rhs;
            removed[i] = true;
            changed = true;
        }
    }
    removeStatements(block, removed);
    return changed;
}

// `while true do if c then break end ... end` is `while not c do ... end`.
bool hoistLoopGuard(ASTStatement& s)
{
    if (s.kind != SK::WHILE || !booleanLiteral(s.condition, true) || s.body.empty() || !isGuard(s.body.front(), SK::BREAK))
        return false;
    s.condition = negate(s.body.front().condition);
    s.body.erase(s.body.begin());
    return true;
}

// `if c then else x end` is `if not c then x end`.
bool invertEmptyIf(ASTStatement& s)
{
    if (s.kind != SK::IF || !s.body.empty() || s.alternative.empty()) return false;
    s.condition = negate(s.condition);
    s.body = std::move(s.alternative);
    s.alternative.clear();
    return true;
}

// `if a then if b then x end end` is `if a and b then x end`.
bool mergeNestedIf(ASTStatement& s)
{
    if (s.kind != SK::IF || !s.alternative.empty() || s.body.size() != 1 || s.body[0].kind != SK::IF ||
        !s.body[0].alternative.empty())
        return false;
    auto inner = std::move(s.body[0]);
    s.condition = binary(BinaryOp::AND, s.condition, inner.condition);
    s.body = std::move(inner.body);
    return true;
}

// Drops defaults from a `for` header: trailing nil iterator values, and a
// numeric step of 1.
bool trimForHeader(ASTStatement& s)
{
    bool changed = false;
    if (s.kind == SK::GENERIC_FOR)
        while (s.rhs.size() > 1 && literalValue<std::monostate>(s.rhs.back()))
        {
            s.rhs.pop_back();
            changed = true;
        }
    if (s.kind == SK::NUMERIC_FOR && s.rhs.size() == 3 && s.rhs.back()->kind == EK::LITERAL &&
        s.rhs.back()->literal == ASTLiteral{1.0})
    {
        s.rhs.pop_back();
        changed = true;
    }
    return changed;
}

// A loop body that ends with `continue` doesn't need it.
bool dropTrailingContinue(ASTStatement& s)
{
    if ((s.kind != SK::WHILE && s.kind != SK::REPEAT && s.kind != SK::NUMERIC_FOR && s.kind != SK::GENERIC_FOR) ||
        s.body.empty() || s.body.back().kind != SK::CONTINUE)
        return false;
    s.body.pop_back();
    return true;
}

// `while true do ... if c then break end end` is `repeat ... until c`, once
// the guards before it (`if d then continue end`) join its condition, as long
// as no other `continue` remains: in a repeat loop it would test the condition.
bool whileToRepeat(ASTStatement& s)
{
    if (s.kind != SK::WHILE || !booleanLiteral(s.condition, true) || s.body.empty() || !isGuard(s.body.back(), SK::BREAK))
        return false;
    bool changed = false;
    while (s.body.size() >= 2 && isGuard(s.body[s.body.size() - 2], SK::CONTINUE))
    {
        auto previous = std::move(s.body[s.body.size() - 2]);
        s.body.back().condition = binary(BinaryOp::AND, negate(previous.condition), s.body.back().condition);
        s.body.erase(s.body.end() - 2);
        changed = true;
    }
    if (!hasContinue(s.body))
    {
        s.kind = SK::REPEAT;
        s.condition = s.body.back().condition;
        s.body.pop_back();
        changed = true;
    }
    return changed;
}

// A constant field that a later field with the same constant key overwrites
// does nothing: a template's placeholder, once a store whose key was a
// variable has folded into the constructor.
bool dropOverwrittenFields(ASTExpression& table)
{
    auto overwritten = [&](size_t i) {
        const auto& field = table.fields[i];
        if (!field.key || field.key->kind != EK::LITERAL || field.value->kind != EK::LITERAL) return false;
        for (size_t j = i + 1; j < table.fields.size(); ++j)
            if (const auto& later = table.fields[j].key; later && later->kind == EK::LITERAL && later->literal == field.key->literal)
                return true;
        return false;
    };
    size_t i = 0;
    auto before = table.fields.size();
    std::erase_if(table.fields, [&](const ASTTableField&) { return overwritten(i++); });
    return table.fields.size() != before;
}

bool tidyStatement(ASTStatement& s)
{
    bool changed = simplifyCondition(s.condition);
    auto tables = [&](ASTExpr& e) {
        if (e->kind == EK::TABLE) changed |= dropOverwrittenFields(*e);
    };
    for (auto& e : s.lhs) eachExpr(e, tables, false);
    for (auto& e : s.rhs) eachExpr(e, tables, false);
    eachExpr(s.condition, tables, false);
    if (s.kind == SK::ASSIGN || s.kind == SK::LOCAL || s.kind == SK::RETURN || s.kind == SK::EXPRESSION)
        for (auto& e : s.rhs) changed |= simplifyValue(e);
    changed |= hoistLoopGuard(s);
    changed |= invertEmptyIf(s);
    changed |= mergeNestedIf(s);
    changed |= trimForHeader(s);
    changed |= dropTrailingContinue(s);
    changed |= whileToRepeat(s);
    return changed;
}

// Folds `x = a; x = f(x)` into `x = f(a)`. A merged statement is then
// considered together with its own successor.
bool foldReassignments(ASTBlock& block, const ASTContext& ast, const Usage& uses)
{
    bool changed = false;
    std::vector<bool> removed(block.size());
    for (size_t i = 0; i + 1 < block.size(); ++i)
    {
        auto& a = block[i];
        auto& b = block[i + 1];
        if (!isSymbolAssignment(a) || b.kind != SK::ASSIGN || b.lhs.size() != 1 || b.rhs.size() != 1 ||
            !equalExpr(a.lhs[0], b.lhs[0]))
            continue;
        const auto id = a.lhs[0]->symbol;
        if (ast.symbols[id].captured || occurrences(b.rhs[0], id) != 1 ||
            exprDepth(a.rhs[0]) + exprDepth(b.rhs[0]) > inlineDepthLimit || !canInline(b, id, a.rhs[0], ast, uses))
            continue;
        substitute(b, id, a.rhs[0]);
        removed[i] = true;
        changed = true;
    }
    removeStatements(block, removed);
    return changed;
}
} // namespace

void dropReleases(ASTBlock& block, const Usage& uses)
{
    std::erase_if(block, [&](const ASTStatement& s) {
        return s.release && !uses.reads[s.lhs[0]->symbol] && !uses.writes[s.lhs[0]->symbol];
    });
    for (auto& s : block)
    {
        dropReleases(s.body, uses);
        dropReleases(s.alternative, uses);
        auto nested = [&](ASTExpr& e) {
            if (e->function) dropReleases(e->function->body, uses);
        };
        for (auto& e : s.lhs) eachExpr(e, nested, false);
        for (auto& e : s.rhs) eachExpr(e, nested, false);
        eachExpr(s.condition, nested, false);
    }
}

bool simplify(ASTBlock& block, ASTContext& ast, const Usage& uses)
{
    bool changed = false;
    for (auto& s : block)
    {
        changed |= foldConditionalAssignment(s);
        changed |= simplify(s.body, ast, uses);
        changed |= simplify(s.alternative, ast, uses);
        changed |= simplifyClosures(s, ast, uses);
    }
    changed |= foldTables(block, ast, uses);
    changed |= inlineTemporaries(block, ast, uses);
    changed |= mergeIteratorCalls(block, uses);
    for (auto& s : block) changed |= tidyStatement(s);
    changed |= joinShortCircuits(block, ast, uses);
    changed |= foldReassignments(block, ast, uses);
    return changed;
}
} // namespace ast_detail
