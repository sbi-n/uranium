// Local declarations: where each variable is declared, and keeping scopes
// within Luau's limit on locals.

#include "passes.h"

#include <algorithm>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>

namespace ast_detail
{
void lowerOpenLists(ASTBlock& block, ASTContext& ast, uint32_t owner)
{
    for (auto& s : block)
    {
        lowerOpenLists(s.body, ast, owner);
        lowerOpenLists(s.alternative, ast, owner);
        auto nested = [&](ASTExpr& e) {
            if (e->function) lowerOpenLists(e->function->body, ast, e->function->id);
        };
        for (auto& e : s.lhs) eachExpr(e, nested, false);
        for (auto& e : s.rhs) eachExpr(e, nested, false);
        eachExpr(s.condition, nested, false);
        if (s.kind != SK::SETLIST || s.rhs.empty() || !s.rhs.back()->multret) continue;
        // do
        //     local values = table.pack(...)
        //     table.move(values, 1, values.n, firstIndex, t)
        // end
        // stores every value the call produces, like the VM.
        auto pack = ASTSymbolId(ast.symbols.size());
        ast.symbols.push_back({ASTSymbol::Kind::VARIABLE, owner});
        ast.symbols[pack].debugname = "values";
        auto library = [](const char* name) { return expr(EK::INDEX, name, {expr(EK::GLOBAL, "table")}); };
        auto packed = expr(EK::CALL, {}, {library("pack")});
        packed->children.insert(packed->children.end(), s.rhs.begin(), s.rhs.end());
        ASTStatement scope{SK::DO};
        scope.body.push_back(assign({symbol(pack)}, {packed}));
        ASTStatement move{SK::EXPRESSION};
        move.rhs = {expr(EK::CALL, {},
            {library("move"), symbol(pack), literal(1.0), expr(EK::INDEX, "n", {symbol(pack)}), literal(double(s.firstIndex)),
                s.lhs[0]})};
        scope.body.push_back(std::move(move));
        s = std::move(scope);
    }
}

namespace
{
// ---- The local limit ----
//
// Luau allows 200 locals in scope at once (and 255 registers, which also hold
// temporaries). Recovered code can keep more temporaries alive than the source
// did, so when a scope gets crowded, runs of statements whose locals are not
// used afterwards are wrapped in `do ... end`.
constexpr size_t localLimit = 150;

size_t declaredBy(const ASTStatement& s)
{
    if (s.kind == SK::LOCAL) return s.lhs.size();
    return s.kind == SK::CLASS && s.classInfo->declaration ? 1 : 0;
}

void referencedSymbols(const ASTExpr& root, std::vector<ASTSymbolId>& out)
{
    auto e = root;
    eachExpr(e, [&](ASTExpr& value) {
        if (value->kind == EK::SYMBOL) out.push_back(value->symbol);
    });
}

void referencedSymbols(const ASTStatement& s, std::vector<ASTSymbolId>& out)
{
    for (const auto& e : s.lhs) referencedSymbols(e, out);
    for (const auto& e : s.rhs) referencedSymbols(e, out);
    referencedSymbols(s.condition, out);
    for (const auto& child : s.body) referencedSymbols(child, out);
    for (const auto& child : s.alternative) referencedSymbols(child, out);
}

bool declares(const ASTStatement& s) { return s.kind == SK::LOCAL || s.kind == SK::CLASS; }

// extent[i]: the last statement that reads a local declared by statement i
// (block.size() when `trailing` does).
std::vector<size_t> localExtents(const ASTBlock& block, const ASTExpr& trailing)
{
    const size_t n = block.size();
    std::unordered_map<ASTSymbolId, size_t> lastUse;
    for (size_t i = 0; i < n; ++i)
        if (declares(block[i]))
            for (const auto& lhs : block[i].lhs)
                if (lhs->kind == EK::SYMBOL) lastUse[lhs->symbol] = i;
    std::vector<ASTSymbolId> used;
    for (size_t i = 0; i < n; ++i)
    {
        used.clear();
        referencedSymbols(block[i], used);
        for (auto id : used)
            if (auto it = lastUse.find(id); it != lastUse.end()) it->second = std::max(it->second, i);
    }
    used.clear();
    referencedSymbols(trailing, used);
    for (auto id : used)
        if (auto it = lastUse.find(id); it != lastUse.end()) it->second = n;
    std::vector<size_t> extent(n);
    for (size_t i = 0; i < n; ++i)
    {
        extent[i] = i;
        if (declares(block[i]))
            for (const auto& lhs : block[i].lhs)
                if (lhs->kind == EK::SYMBOL) extent[i] = std::max(extent[i], lastUse[lhs->symbol]);
    }
    return extent;
}

// Declarations whose locals live longer than `window` statements stay in
// this scope: a `local x = value` is split so that only `local x` stays, and
// the assignment can join a run. The other statements form the shortest runs
// that no local escapes, and runs are wrapped once the scope is full.
// Returns the most locals in scope at once; with `apply`, also rewrites the
// block.
size_t arrangeRuns(ASTBlock& block, const std::vector<size_t>& extent, size_t inScope, size_t window, bool apply)
{
    const size_t n = block.size();
    auto longLived = [&](size_t i) { return declaredBy(block[i]) && extent[i] - i > window; };
    auto split = [&](size_t i) {
        return longLived(i) && block[i].kind == SK::LOCAL && !block[i].rhs.empty() &&
            !(block[i].rhs.size() == 1 && block[i].rhs[0]->kind == EK::FUNCTION);
    };
    auto peeled = [&](size_t i) { return longLived(i) && !split(i); };
    auto reach = [&](size_t j) { return split(j) ? j : extent[j]; };
    ASTBlock result;
    size_t count = inScope, peak = inScope;
    for (size_t i = 0; i < n;)
    {
        // The run starting at i ends at `last`, once no local declared in it
        // is used later.
        size_t e = i;
        if (!peeled(i))
            for (size_t j = i; j <= e && e < n; ++j) e = std::max(e, reach(j));
        size_t last = std::min(e, n - 1), declared = 0, hoisted = 0;
        bool crosses = false;
        for (size_t j = i; j <= last; ++j)
        {
            (split(j) ? hoisted : declared) += declaredBy(block[j]);
            crosses |= j != i && peeled(j);
        }
        // Half of the budget is kept for the locals inside wrapped runs.
        bool wrap = !peeled(i) && e < n && !crosses && declared && !(i == 0 && last + 1 == n) &&
            count + hoisted + declared > localLimit / 2;
        if (wrap)
        {
            count += hoisted;
            peak = std::max(peak, count + declared);
        }
        else
        {
            count += hoisted + declared;
            peak = std::max(peak, count);
        }
        if (apply)
        {
            if (wrap)
            {
                ASTStatement scope{SK::DO};
                for (size_t j = i; j <= last; ++j)
                {
                    if (split(j))
                    {
                        ASTStatement declaration{SK::LOCAL};
                        declaration.lhs = block[j].lhs;
                        result.push_back(std::move(declaration));
                        block[j].kind = SK::ASSIGN;
                    }
                    scope.body.push_back(std::move(block[j]));
                }
                result.push_back(std::move(scope));
            }
            else
                for (size_t j = i; j <= last; ++j) result.push_back(std::move(block[j]));
        }
        i = last + 1;
    }
    if (apply) block = std::move(result);
    return peak;
}

// `trailing` is a repeat body's `until` condition, which sees the body's locals.
void limitLocals(ASTBlock& block, size_t inScope, const ASTExpr& trailing = nullptr)
{
    size_t total = inScope;
    for (const auto& s : block) total += declaredBy(s);
    if (total > localLimit && block.size() > 1)
    {
        const auto extent = localExtents(block, trailing);
        // Narrower windows wrap more; the widest that fits wins.
        size_t best = block.size(), bestPeak = SIZE_MAX;
        for (size_t window = block.size();; window /= 2)
        {
            size_t peak = arrangeRuns(block, extent, inScope, window, false);
            if (peak < bestPeak)
            {
                bestPeak = peak;
                best = window;
            }
            if (peak <= localLimit || window == 0) break;
        }
        arrangeRuns(block, extent, inScope, best, true);
    }
    size_t count = inScope;
    for (auto& s : block)
    {
        count += declaredBy(s);
        limitLocals(s.body, count + s.names.size(), s.kind == SK::REPEAT ? s.condition : nullptr);
        limitLocals(s.alternative, count);
    }
}

// ---- Declaration placement ----

// A lexical block, and where it sits in its parent block.
struct Scope
{
    ASTBlock* block;
    int parent;
    size_t parentIndex;
};

// Where a symbol occurs: a statement index within a scope.
struct Place
{
    int scope;
    size_t index;
};

// The innermost scope that contains every occurrence, and the first statement
// in it that contains one.
Place declarationPoint(const std::vector<Scope>& scopes, const std::vector<Place>& places)
{
    int scope = places.front().scope;
    for (auto occurrence : places)
    {
        std::set<int> ancestors;
        for (int s = occurrence.scope; s >= 0; s = scopes[s].parent) ancestors.insert(s);
        while (!ancestors.count(scope)) scope = scopes[scope].parent;
    }
    size_t first = scopes[scope].block->size();
    for (auto occurrence : places)
    {
        while (occurrence.scope != scope)
        {
            occurrence.index = scopes[occurrence.scope].parentIndex;
            occurrence.scope = scopes[occurrence.scope].parent;
        }
        first = std::min(first, occurrence.index);
    }
    return {scope, first};
}

// Declares `ids` at `index` in `block`: the class statement there becomes a
// declaration, an assignment to exactly these locals becomes `local`, or a
// separate `local` statement is inserted.
void declareAt(ASTBlock& block, size_t index, const std::vector<ASTSymbolId>& ids)
{
    if (index < block.size() && block[index].kind == SK::CLASS && ids.size() == 1 && isSymbol(block[index].lhs[0], ids[0]))
    {
        block[index].classInfo->declaration = true;
        return;
    }
    bool local = index < block.size() && block[index].kind == SK::ASSIGN && block[index].lhs.size() == ids.size();
    if (local)
        for (auto& lhs : block[index].lhs)
            local &= lhs->kind == EK::SYMBOL && std::find(ids.begin(), ids.end(), lhs->symbol) != ids.end();
    // A non-function initializer reading the new local needs a separate
    // declaration; Lua's local initializer otherwise resolves outer names.
    if (local)
        for (auto& rhs : block[index].rhs)
            if (rhs->kind != EK::FUNCTION)
                for (auto id : ids)
                    if (occurrences(rhs, id)) local = false;
    if (local)
    {
        block[index].kind = SK::LOCAL;
        return;
    }
    ASTStatement declaration{SK::LOCAL};
    for (auto id : ids) declaration.lhs.push_back(symbol(id));
    block.insert(block.begin() + index, std::move(declaration));
}
} // namespace

// Finds the smallest lexical scope containing every use/definition, including
// uses by nested closures. This avoids one giant declaration of VM registers.
void declareFunction(ASTFunction& fn, ASTContext& ast)
{
    std::vector<Scope> scopes;
    std::map<ASTSymbolId, std::vector<Place>> places;
    std::unordered_set<ASTSymbolId> declared; // By an existing LOCAL statement.
    auto record = [&](ASTSymbolId id, int scope, size_t index) {
        const auto& info = ast.symbols[id];
        if (info.owner == fn.id && !info.parameter && !info.loopVariable) places[id].push_back({scope, index});
    };
    auto expression = [&](ASTExpr& e, int scope, size_t index) {
        eachExpr(e, [&](ASTExpr& value) {
            if (value->kind == EK::SYMBOL) record(value->symbol, scope, index);
        });
    };
    std::function<int(ASTBlock&, int, size_t)> scan = [&](ASTBlock& block, int parent, size_t parentIndex) {
        int scope = int(scopes.size());
        scopes.push_back({&block, parent, parentIndex});
        for (size_t i = 0; i < block.size(); ++i)
        {
            auto& s = block[i];
            if (s.kind == SK::LOCAL)
                for (auto& e : s.lhs)
                    if (e->kind == EK::SYMBOL) declared.insert(e->symbol);
            for (auto& e : s.lhs) expression(e, scope, i);
            for (auto& e : s.rhs) expression(e, scope, i);
            // A repeat loop's condition is inside its body's scope.
            if (s.kind != SK::REPEAT) expression(s.condition, scope, i);
            int child = scan(s.body, scope, i);
            if (s.kind == SK::REPEAT) expression(s.condition, child, s.body.size());
            scan(s.alternative, scope, i);
        }
        return scope;
    };
    scan(fn.body, -1, 0);
    std::map<std::pair<int, size_t>, std::vector<ASTSymbolId>> declarations;
    for (const auto& [id, symbolPlaces] : places)
    {
        if (declared.count(id)) continue;
        auto point = declarationPoint(scopes, symbolPlaces);
        declarations[{point.scope, point.index}].push_back(id);
    }
    // Modify deeper scopes first; parent vector insertions invalidate child addresses.
    for (int scope = int(scopes.size()); scope-- > 0;)
    {
        auto& block = *scopes[scope].block;
        for (size_t index = block.size() + 1; index-- > 0;)
            if (auto found = declarations.find({scope, index}); found != declarations.end())
                declareAt(block, index, found->second);
    }
    eachBlock(fn.body, [&](ASTExpr& e) {
        if (e->function) declareFunction(*e->function, ast);
    }, false);
    if (!fn.body.empty() && fn.body.back().kind == SK::RETURN && fn.body.back().rhs.empty()) fn.body.pop_back();
    limitLocals(fn.body, fn.parameters.size());
}
} // namespace ast_detail
