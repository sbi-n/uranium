#include "ast.h"
#include "text.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <numeric>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace
{
using EK = ASTExpression::Kind;
using SK = ASTStatement::Kind;
using UnaryOp = ASTUnaryOp;
using BinaryOp = ASTBinaryOp;

ASTExpr expr(EK kind, std::string name = {}, std::vector<ASTExpr> children = {})
{
    auto e = std::make_shared<ASTExpression>();
    e->kind = kind; e->name = std::move(name); e->children = std::move(children);
    return e;
}
ASTExpr symbol(ASTSymbolId id) { auto e = expr(EK::SYMBOL); e->symbol = id; return e; }
ASTExpr literal(ASTLiteral value = {})
{
    auto e = expr(EK::LITERAL); e->literal = std::move(value); return e;
}
template<typename T>
const T* literalValue(const ASTExpr& e)
{
    return e && e->kind == EK::LITERAL ? std::get_if<T>(&e->literal) : nullptr;
}
bool booleanLiteral(const ASTExpr& e, bool value)
{
    auto constant = literalValue<bool>(e);
    return constant && *constant == value;
}
ASTExpr unary(UnaryOp op, ASTExpr operand)
{
    auto e = expr(EK::UNARY, {}, {std::move(operand)}); e->unaryOp = op; return e;
}
ASTExpr binary(BinaryOp op, ASTExpr lhs, ASTExpr rhs)
{
    auto e = expr(EK::BINARY, {}, {std::move(lhs), std::move(rhs)}); e->binaryOp = op; return e;
}
ASTStatement assign(std::vector<ASTExpr> lhs, std::vector<ASTExpr> rhs)
{
    ASTStatement s{SK::ASSIGN}; s.lhs = std::move(lhs); s.rhs = std::move(rhs); return s;
}
// Comparisons and `not` always produce booleans.
bool booleanValued(const ASTExpr& e)
{
    if (e->kind == EK::UNARY) return e->unaryOp == UnaryOp::NOT;
    if (e->kind == EK::LITERAL) return std::holds_alternative<bool>(e->literal);
    return e->kind == EK::BINARY && (e->binaryOp == BinaryOp::EQ || e->binaryOp == BinaryOp::NOT_EQ ||
        e->binaryOp == BinaryOp::LT || e->binaryOp == BinaryOp::LE);
}
ASTExpr negate(ASTExpr e, bool conditionOnly = true)
{
    // As a value, `not not x` is `x` only when x is already a boolean.
    if (e->kind == EK::UNARY && e->unaryOp == UnaryOp::NOT && (conditionOnly || booleanValued(e->children[0]))) return e->children[0];
    if (auto value = literalValue<bool>(e)) return literal(!*value);
    if (e->kind == EK::BINARY && (e->binaryOp == BinaryOp::EQ || e->binaryOp == BinaryOp::NOT_EQ))
        return binary(e->binaryOp == BinaryOp::EQ ? BinaryOp::NOT_EQ : BinaryOp::EQ, e->children[0], e->children[1]);
    // !(a <= b) is not a > b for NaN or arbitrary comparison metamethods.
    return unary(UnaryOp::NOT, e);
}

std::string number(double value)
{
    if (std::isnan(value)) return "(0 / 0)";
    if (std::isinf(value)) return value < 0 ? "(-1 / 0)" : "(1 / 0)";
    if (value == 0 && std::signbit(value)) return "-0.0";
    char text[64];
    auto result = std::to_chars(text, text + sizeof(text), value);
    return {text, result.ptr};
}
bool identifier(std::string_view name)
{
    if (name.empty() || !isIdentifierStart(name[0])) return false;
    for (unsigned char c : name) if (!isIdentifierChar(c)) return false;
    static const std::set<std::string_view> keywords = {"and", "break", "do", "else", "elseif", "end", "false", "for", "function",
        "if", "in", "local", "nil", "not", "or", "repeat", "return", "then", "true", "until", "while"};
    return !keywords.count(name);
}
struct DisjointSet
{
    std::vector<uint32_t> parents;
    explicit DisjointSet(size_t n) : parents(n) { std::iota(parents.begin(), parents.end(), 0); }
    uint32_t root(uint32_t x)
    {
        uint32_t r = x;
        while (parents[r] != r) r = parents[r];
        while (parents[x] != r) x = std::exchange(parents[x], r);
        return r;
    }
    void unite(uint32_t a, uint32_t b) { a = root(a); b = root(b); if (a != b) parents[std::max(a, b)] = std::min(a, b); }
};

// The bytecode stores private member offsets, but erases their names. Include
// the declaring binding so nested classes can still access outer private slots.
std::string privateName(ASTSymbolId owner, IRPrivateMember member)
{
    return std::string(member.method ? "_method" : "_field") + std::to_string(owner + 1) + "_" + std::to_string(member.offset + 1);
}

void substitute(ASTExpr& e, ASTSymbolId id, const ASTExpr& value);

struct Builder;
struct FunctionBuilder
{
    // STRUCTURED recovers ifs and loops from SSA values. REGISTERS is the
    // fallback for control flow that can't be structured: one variable per VM
    // register, and the blocks as states of a dispatch loop. It mirrors the VM
    // directly, so it applies to any compiler-produced function.
    enum class Mode { STRUCTURED, REGISTERS };
    static constexpr ASTSymbolId none = UINT32_MAX;

    Builder& builder;
    const IRFunction& ir;
    const CFGFunction& cfg;
    const SSAFunction& ssa;
    Mode mode;
    std::shared_ptr<ASTFunction> function;
    std::vector<ASTSymbolId> upvalues;
    // Upvalues captured by reference from a REGISTERS parent hold the parent's
    // one-element register cell rather than the value itself.
    std::vector<bool> upvalueCells;
    DisjointSet groups;
    std::map<uint32_t, ASTSymbolId> symbols;
    std::map<SSAValueId, ASTExpr> packs;
    std::vector<bool> visited;
    std::vector<int32_t> loopAt;            // Natural loop index by header block, or -1.
    std::vector<uint32_t> groupDefinitions; // Non-phi SSA definitions per binding group root.
    // Scratch marks reused by every branch. Each use undoes exactly the marks it
    // set, so a large function doesn't pay O(blocks) per branch.
    std::vector<bool> planned;
    std::vector<uint32_t> plannedLog;
    std::vector<uint8_t> reach;
    std::vector<uint32_t> reachTouched;
    size_t emitted = 0; // Blocks emitted, including duplicated shared tails.
    // While a shared tail is emitted again, its own temporaries (values that no
    // phi or capture connects to other code) get fresh symbols per copy, so
    // each copy can still fold them into expressions.
    // One scope per copy, innermost last; nested copies see outer copies' values.
    std::vector<std::unordered_map<SSAValueId, ASTSymbolId>> copies;
    std::vector<bool> merged; // By group root: the group includes a phi.

    struct Loop
    {
        uint32_t header;
        uint32_t continuation;
        uint32_t exit;
        bool forLoop = false;
        bool repeat = false;
        uint32_t latch = 0;
        const Loop* parent = nullptr; // The enclosing loop context, if any.
        // Exits that skip a for loop's normal exit code: `flag = n; break`.
        const std::map<uint32_t, int>* skips = nullptr;
        ASTSymbolId flag = UINT32_MAX;
    };

    // REGISTERS mode state. A register captured by reference lives in a
    // one-element table (a cell), replaced by a fresh one where the VM closes
    // its upvalues; closures capture the cell itself. Registers from
    // `spillFrom` on are stored in a table, keeping the locals within limits.
    std::vector<ASTSymbolId> registerSymbols;
    std::vector<bool> cellRegisters;
    ASTSymbolId stateSymbol = none, spillSymbol = none;
    uint16_t spillFrom = UINT16_MAX;
    struct ForRegion
    {
        bool numeric;
        uint32_t prep, latch;         // The loop body is blocks (prep, latch].
        uint32_t first, back;         // Body entry for the first and later iterations.
        uint32_t prepExit, latchExit; // Exits for zero and for some iterations.
    };
    std::map<uint32_t, ForRegion> forRegions; // By prep block.

    FunctionBuilder(Builder& b, uint32_t proto, std::vector<ASTSymbolId> captures, std::vector<bool> cells, Mode mode);
    [[noreturn]] void fail(uint32_t block, const std::string& message) const
    {
        throw std::runtime_error("AST: function " + std::to_string(ir.id) + " block " + std::to_string(block) + ": " + message);
    }
    SSAValueId use(uint32_t b, uint32_t i, uint16_t reg) const
    {
        for (auto u : ssa.blocks[b].instructions[i].uses) if (u.reg == reg) return u.value;
        fail(b, "missing SSA use for register " + std::to_string(reg));
    }
    SSAValueId definition(uint32_t b, uint32_t i, uint16_t reg) const
    {
        for (auto d : ssa.blocks[b].instructions[i].definitions) if (d.reg == reg) return d.value;
        fail(b, "missing SSA definition");
    }
    ASTSymbolId binding(SSAValueId value);
    ASTSymbolId definitionBinding(SSAValueId value);
    ASTExpr operand(const IROperand& op, uint32_t b, uint32_t i);
    std::vector<ASTExpr> range(IRRegisterRange r, uint32_t b, uint32_t i);
    ASTExpr condition(uint32_t b);
    ASTExpr closure(ASTBlock& out, uint32_t b, uint32_t i, SSAValueId classValue = UINT32_MAX, ASTSymbolId classId = 0);
    void classStatement(ASTBlock& out, uint32_t b, uint32_t& i);
    void instruction(ASTBlock& out, uint32_t b, uint32_t i);
    void instructions(ASTBlock& out, uint32_t b);
    void region(ASTBlock& out, uint32_t start, uint32_t stop, const Loop* loop = nullptr);
    void captureGroups();
    std::shared_ptr<ASTFunction> run();

    ASTExpr upvalue(uint8_t index) const;
    ASTExpr registerSlot(uint16_t reg);
    ASTExpr registerValue(uint16_t reg);
    ASTExpr state(uint32_t block) const;
    void findForRegions();
    ASTBlock states(uint32_t first, uint32_t last, const ForRegion* loop);
    void forStatement(ASTBlock& out, const ForRegion& loop);
    void transfer(ASTBlock& out, uint32_t b, const ForRegion* loop);
    void dispatch();
};

struct Builder
{
    const SSAContext& ssa;
    const ASTOptions& options;
    Builder(const SSAContext& ssa, const ASTOptions& options) : ssa(ssa), options(options) {}
    ASTContext ast;
    uint32_t nextFunction = 0;
    unsigned depth = 0;
    unsigned classDepth = 0;
    ASTSymbolId newSymbol(uint32_t owner)
    {
        ASTSymbolId id = uint32_t(ast.symbols.size());
        ast.symbols.push_back({ASTSymbol::Kind::VARIABLE, owner}); return id;
    }
    // Tries structured recovery, then the register-level state machine, then
    // an error stub. A failed attempt leaves no symbols or functions behind.
    std::shared_ptr<ASTFunction> build(uint32_t proto, std::vector<ASTSymbolId> captures, std::vector<bool> cells = {})
    {
        if (depth >= 200) throw std::runtime_error("AST: closure nesting exceeds 200");
        cells.resize(captures.size());
        const auto symbolCount = ast.symbols.size();
        const auto functionCount = nextFunction;
        const auto savedClassDepth = classDepth;
        std::string error;
        auto attempt = [&](FunctionBuilder::Mode mode) -> std::shared_ptr<ASTFunction> {
            ++depth;
            try
            {
                auto result = FunctionBuilder(*this, proto, captures, cells, mode).run();
                --depth;
                return result;
            }
            catch (const std::exception& e)
            {
                --depth;
                ast.symbols.resize(symbolCount);
                nextFunction = functionCount;
                classDepth = savedClassDepth;
                error = e.what();
                return nullptr;
            }
        };
        const auto& ir = ssa.cfg.ir.functions.at(proto);
        if (ir.error) error = *ir.error;
        else
        {
            auto requested = options.stateMachines.find(proto);
            if (!options.allStateMachines && requested == options.stateMachines.end())
                if (auto result = attempt(FunctionBuilder::Mode::STRUCTURED)) return result;
            auto reason = requested != options.stateMachines.end() ? requested->second : error;
            if (auto result = attempt(FunctionBuilder::Mode::REGISTERS))
            {
                result->recovery = ASTFunction::Recovery::STATE_MACHINE;
                result->recoveryNote = reason.empty() ? "requested" : reason;
                return result;
            }
        }
        // Keep the interface, so callers and enclosing code still recover.
        auto stub = std::make_shared<ASTFunction>();
        stub->id = nextFunction++;
        stub->proto = proto;
        stub->isVararg = ir.isVararg;
        stub->native = ir.native;
        stub->recovery = ASTFunction::Recovery::STUB;
        stub->recoveryNote = error;
        for (size_t i = 0; i < ir.parameters.size(); ++i)
        {
            auto id = newSymbol(stub->id);
            ast.symbols[id].parameter = true;
            stub->parameters.push_back(id);
        }
        ASTStatement raise{SK::EXPRESSION};
        raise.rhs = {expr(EK::CALL, {}, {expr(EK::GLOBAL, "error"), literal("uranium: could not decompile this function: " + error)})};
        stub->body.push_back(std::move(raise));
        return stub;
    }
};

FunctionBuilder::FunctionBuilder(Builder& b, uint32_t proto, std::vector<ASTSymbolId> captures, std::vector<bool> cells, Mode mode)
    : builder(b), ir(b.ssa.cfg.ir.functions.at(proto)), cfg(b.ssa.cfg.functions.at(proto)), ssa(b.ssa.functions.at(proto)), mode(mode),
      function(std::make_shared<ASTFunction>()), upvalues(std::move(captures)), upvalueCells(std::move(cells)), groups(ssa.values.size()),
      visited(ir.blocks.size()), loopAt(ir.blocks.size(), -1), planned(ir.blocks.size()), reach(ir.blocks.size())
{
    function->id = b.nextFunction++;
    function->proto = proto;
    function->isVararg = ir.isVararg;
    function->native = ir.native;
    upvalueCells.resize(upvalues.size());
    if (mode == Mode::REGISTERS)
    {
        registerSymbols.assign(ir.maxstacksize, none);
        cellRegisters.assign(ir.maxstacksize, false);
        for (const auto& block : ir.blocks)
            for (const auto& insn : block.instructions)
                if (insn.op == IROp::CLOSURE || insn.op == IROp::DUPCLOSURE)
                    for (size_t c = 2; c < insn.operands.size(); ++c)
                        if (auto capture = std::get<IRCapture>(insn.operands[c]); capture.kind == IRCapture::Kind::REFERENCE)
                            cellRegisters.at(capture.index) = true;
        // Luau allows 200 locals per function; leave room for the dispatcher,
        // per-state snapshots and loop variables.
        if (ir.maxstacksize > 120)
        {
            spillFrom = 120;
            spillSymbol = builder.newSymbol(function->id);
            builder.ast.symbols[spillSymbol].debugname = "stack";
        }
        for (const auto& parameter : ir.parameters)
        {
            auto id = builder.newSymbol(function->id);
            builder.ast.symbols[id].parameter = true;
            function->parameters.push_back(id);
            auto reg = parameter.reg.index;
            if (!cellRegisters[reg] && reg < spillFrom) registerSymbols[reg] = id;
        }
        return;
    }
    for (size_t l = 0; l < cfg.loops.size(); ++l) loopAt[cfg.loops[l].header] = int32_t(l);
    for (const auto& block : ssa.blocks)
        for (const auto& phi : block.phis)
            for (const auto& input : phi.inputs) groups.unite(phi.result, input.value);
    captureGroups();
    // Groups are final from here on; count definitions once for value captures.
    groupDefinitions.assign(ssa.values.size(), 0);
    for (SSAValueId v = 0; v < ssa.values.size(); ++v)
        if (ssa.values[v].kind != SSAValue::Kind::PHI) ++groupDefinitions[groups.root(v)];
    merged.assign(ssa.values.size(), false);
    for (const auto& block : ssa.blocks)
        for (const auto& phi : block.phis) merged[groups.root(phi.result)] = true;
    for (const auto& parameter : ir.parameters)
    {
        auto id = binding(ssa.entryValues.at(parameter.reg.index));
        builder.ast.symbols[id].parameter = true;
        function->parameters.push_back(id);
    }
}

// A reference capture shares its register with every definition the closure
// can observe: those reachable before the register's upvalues are closed.
void FunctionBuilder::captureGroups()
{
    const auto n = uint32_t(ir.blocks.size());
    constexpr SSAValueId none = UINT32_MAX;
    // Scans a block from `offset` until the register's upvalues are closed.
    auto scan = [&](uint32_t node, uint32_t offset, uint16_t reg, auto&& definition) {
        for (uint32_t j = offset; j < ir.blocks[node].instructions.size(); ++j)
        {
            const auto& insn = ir.blocks[node].instructions[j];
            if (insn.op == IROp::CLOSEUPVALS && std::get<IRRegister>(insn.operands[0]).index <= reg) return true;
            for (auto d : ssa.blocks[node].instructions[j].definitions)
                if (d.reg == reg) definition(d.value);
        }
        return false;
    };
    // Walks of one register share work. Once a walk has covered a block, all
    // definitions reachable from it are in that walk's group, so a later walk
    // reaching the block joins it through any one of them (`reachable`).
    struct Register { std::vector<bool> covered; std::vector<SSAValueId> reachable; };
    std::map<uint16_t, Register> registers;
    auto analyze = [&](uint16_t reg) -> Register& {
        auto [it, inserted] = registers.try_emplace(reg);
        auto& state = it->second;
        if (!inserted) return state;
        state.covered.assign(n, false);
        state.reachable.assign(n, none);
        std::vector<bool> closes(n);
        std::vector<uint32_t> work;
        for (uint32_t node = 0; node < n; ++node)
        {
            if (!cfg.blocks[node].reachable) continue;
            closes[node] = scan(node, 0, reg, [&](SSAValueId value) {
                if (state.reachable[node] == none) state.reachable[node] = value;
            });
            if (state.reachable[node] != none) work.push_back(node);
        }
        while (!work.empty())
        {
            auto node = work.back(); work.pop_back();
            for (auto pred : cfg.blocks[node].predecessors)
                if (cfg.blocks[pred].reachable && !closes[pred] && state.reachable[pred] == none)
                { state.reachable[pred] = state.reachable[node]; work.push_back(pred); }
        }
        return state;
    };
    std::vector<uint32_t> work;
    for (uint32_t b = 0; b < n; ++b)
        if (cfg.blocks[b].reachable)
            for (uint32_t i = 0; i < ir.blocks[b].instructions.size(); ++i)
            {
                const auto& insn = ir.blocks[b].instructions[i];
                if (insn.op != IROp::CLOSURE && insn.op != IROp::DUPCLOSURE) continue;
                for (size_t c = 2; c < insn.operands.size(); ++c)
                {
                    auto capture = std::get<IRCapture>(insn.operands[c]);
                    if (capture.kind != IRCapture::Kind::REFERENCE) continue;
                    const uint16_t reg = capture.index;
                    auto initial = use(b, i, reg);
                    auto unite = [&](SSAValueId value) { groups.unite(initial, value); };
                    auto& state = analyze(reg);
                    work.clear();
                    if (!scan(b, i + 1, reg, unite)) work = cfg.blocks[b].successors;
                    while (!work.empty())
                    {
                        auto node = work.back(); work.pop_back();
                        if (state.covered[node])
                        {
                            if (state.reachable[node] != none) unite(state.reachable[node]);
                            continue;
                        }
                        state.covered[node] = true;
                        if (!scan(node, 0, reg, unite))
                            work.insert(work.end(), cfg.blocks[node].successors.begin(), cfg.blocks[node].successors.end());
                    }
                }
            }
}

ASTSymbolId FunctionBuilder::definitionBinding(SSAValueId value)
{
    auto id = binding(value);
    if (copies.empty() || ssa.values[value].kind != SSAValue::Kind::INSTRUCTION) return id;
    auto root = groups.root(value);
    if (merged[root] || groupDefinitions[root] != 1 || builder.ast.symbols[id].captured) return id;
    auto [it, inserted] = copies.back().try_emplace(value, id);
    if (inserted)
    {
        it->second = builder.newSymbol(function->id);
        auto& info = builder.ast.symbols[it->second];
        info.debugname = builder.ast.symbols[id].debugname;
        info.kind = builder.ast.symbols[id].kind;
    }
    return it->second;
}

ASTSymbolId FunctionBuilder::binding(SSAValueId value)
{
    for (auto scope = copies.rbegin(); scope != copies.rend(); ++scope)
        if (auto found = scope->find(value); found != scope->end()) return found->second;
    auto root = groups.root(value);
    auto it = symbols.find(root);
    auto id = it != symbols.end() ? it->second : builder.newSymbol(function->id);
    symbols.emplace(root, id);
    auto& info = builder.ast.symbols[id];
    const auto& origin = ssa.values[value];
    if (!info.debugname && !info.parameter && origin.kind == SSAValue::Kind::INSTRUCTION)
    {
        const auto& block = ir.blocks[origin.block];
        uint32_t pc = block.instructions[origin.instruction].pc;
        uint32_t next = origin.instruction + 1 < block.instructions.size() ? block.instructions[origin.instruction + 1].pc : block.endpc;
        for (const auto& local : ir.locals)
            if (local.reg.index == origin.reg && next >= local.startpc && pc < local.endpc)
            { info.debugname = local.debugname; break; }
    }
    return id;
}

ASTExpr FunctionBuilder::operand(const IROperand& op, uint32_t b, uint32_t i)
{
    if (auto r = std::get_if<IRRegister>(&op))
    {
        if (mode == Mode::REGISTERS) return registerValue(r->index);
        auto value = use(b, i, r->index);
        if (ssa.values[value].kind == SSAValue::Kind::UNDEFINED) return literal();
        return symbol(binding(value));
    }
    if (auto u = std::get_if<IRUpvalue>(&op)) return upvalue(u->index);
    if (std::holds_alternative<IRConstantNil>(op)) return literal();
    if (auto v = std::get_if<IRConstantBool>(&op)) return literal(v->value);
    if (auto v = std::get_if<IRConstantNumber>(&op)) return literal(v->value);
    if (auto v = std::get_if<IRConstantString>(&op)) return literal(v->value);
    if (auto v = std::get_if<IRConstantVector>(&op))
    {
        auto call = expr(EK::CALL, {}, {expr(EK::INDEX, "create", {expr(EK::GLOBAL, "vector")})});
        for (auto component : v->value) call->children.push_back(literal(component));
        return call;
    }
    if (auto t = std::get_if<IRTableRef>(&op))
    {
        auto table = expr(EK::TABLE);
        for (const auto& [key, value] : ir.tables.at(t->ref).entries)
            table->fields.push_back({operand(key, b, i), operand(value, b, i)});
        return table;
    }
    if (auto f = std::get_if<IRFunctionRef>(&op))
    {
        auto closure = expr(EK::FUNCTION);
        closure->function = builder.build(f->ref, {});
        return closure;
    }
    fail(b, "operand is metadata, not an expression");
}

std::vector<ASTExpr> FunctionBuilder::range(IRRegisterRange r, uint32_t b, uint32_t i)
{
    std::vector<ASTExpr> result;
    int end = r.start + r.count;
    const auto& pack = ssa.blocks[b].instructions[i].packUse;
    if (r.count < 0) end = ssa.values[pack.value()].reg;
    for (int reg = r.start; reg < end; ++reg)
        result.push_back(operand(IRRegister{uint8_t(reg)}, b, i));
    if (r.count < 0) result.push_back(packs.at(*pack));
    return result;
}

ASTExpr FunctionBuilder::condition(uint32_t b)
{
    uint32_t i = uint32_t(ir.blocks[b].instructions.size() - 1);
    const auto& o = ir.blocks[b].instructions[i].operands;
    auto c = std::get<IRCondition>(o[0]);
    auto lhs = operand(o[1], b, i);
    switch (c)
    {
    case IRCondition::TRUTHY: return lhs;
    case IRCondition::FALSY: return negate(lhs);
    case IRCondition::EQ: case IRCondition::NOT_EQ: case IRCondition::LE: case IRCondition::NOT_LE: case IRCondition::LT: case IRCondition::NOT_LT:
    {
        auto op = c == IRCondition::EQ ? BinaryOp::EQ : c == IRCondition::NOT_EQ ? BinaryOp::NOT_EQ :
            c == IRCondition::LE || c == IRCondition::NOT_LE ? BinaryOp::LE : BinaryOp::LT;
        auto e = binary(op, lhs, operand(o[2], b, i));
        return c == IRCondition::NOT_LE || c == IRCondition::NOT_LT ? negate(e) : e;
    }
    case IRCondition::PROTO_MISMATCH: break;
    }
    fail(b, "unknown branch condition");
}

ASTExpr FunctionBuilder::closure(ASTBlock& out, uint32_t b, uint32_t i, SSAValueId classValue, ASTSymbolId classId)
{
    const auto& o = ir.blocks[b].instructions[i].operands;
    const auto destination = std::get<IRRegister>(o[0]).index;
    std::vector<ASTSymbolId> captures;
    std::vector<bool> cells;
    ASTSymbolId self = none;
    for (size_t n = 2; n < o.size(); ++n)
    {
        auto capture = std::get<IRCapture>(o[n]);
        ASTSymbolId captured;
        bool cell = false;
        if (capture.kind == IRCapture::Kind::UPVALUE)
        {
            captured = upvalues.at(capture.index);
            cell = upvalueCells.at(capture.index);
        }
        else if (mode == Mode::REGISTERS && !(capture.kind == IRCapture::Kind::VALUE && classValue != UINT32_MAX &&
            use(b, i, capture.index) == classValue))
        {
            // A reference capture shares the register's current cell; a value
            // capture snapshots the register. Capturing the closure's own
            // register sees the new closure, so it is bound before the store.
            captured = builder.newSymbol(function->id);
            if (capture.kind == IRCapture::Kind::REFERENCE)
            {
                out.push_back(assign({symbol(captured)}, {registerSlot(capture.index)}));
                cell = true;
            }
            else if (capture.index == destination) self = captured;
            else out.push_back(assign({symbol(captured)}, {registerValue(capture.index)}));
        }
        else
        {
            auto value = use(b, i, capture.index);
            captured = binding(value);
            if (capture.kind == IRCapture::Kind::VALUE)
            {
                // A value capture must remain a snapshot even when its source
                // is also part of a mutable phi/capture group.
                if (value == classValue) captured = classId;
                else if (groupDefinitions[groups.root(value)] > 1)
                {
                    auto snapshot = builder.newSymbol(function->id);
                    out.push_back(assign({symbol(snapshot)}, {symbol(captured)})); captured = snapshot;
                }
            }
        }
        auto& info = builder.ast.symbols[captured];
        info.captured = true;
        if (captured == self) info.kind = ASTSymbol::Kind::FUNCTION;
        else if (info.kind != ASTSymbol::Kind::FUNCTION) info.kind = ASTSymbol::Kind::UPVALUE;
        captures.push_back(captured);
        cells.push_back(cell);
    }
    auto e = expr(EK::FUNCTION);
    e->function = builder.build(std::get<IRFunctionRef>(o[1]).ref, std::move(captures), std::move(cells));
    if (self == none) return e;
    out.push_back(assign({symbol(self)}, {e}));
    return symbol(self);
}

void FunctionBuilder::classStatement(ASTBlock& out, uint32_t b, uint32_t& i)
{
    const auto& code = ir.blocks[b].instructions;
    const auto& operands = code[i].operands;
    const auto reg = std::get<IRRegister>(operands[0]).index;
    auto value = definition(b, i, reg);
    auto dest = mode == Mode::REGISTERS ? none : definitionBinding(value);
    auto id = mode == Mode::REGISTERS || groupDefinitions[groups.root(value)] > 1 ? builder.newSymbol(function->id) : dest;
    ASTStatement s{SK::CLASS};
    s.lhs = {symbol(id)};
    s.classInfo = std::make_shared<ASTStatement::Class>();
    auto& cls = *s.classInfo;
    cls.owner = id;
    cls.shape = std::get<IRClassShape>(operands[1]);
    builder.ast.symbols[id].debugname = cls.shape.name;
    if (operands.size() == 3) s.condition = operand(operands[2], b, i);
    while (i + 2 < code.size() && code[i + 2].op == IROp::CLASSMEMBER)
    {
        const auto& member = code[i + 2].operands;
        if ((code[i + 1].op != IROp::CLOSURE && code[i + 1].op != IROp::DUPCLOSURE) ||
            use(b, i + 2, std::get<IRRegister>(member[0]).index) != value ||
            use(b, i + 2, std::get<IRRegister>(member[2]).index) != definition(b, i + 1, std::get<IRRegister>(code[i + 1].operands[0]).index))
            fail(b, "unexpected class method initializer");
        if (auto name = std::get_if<IRConstantString>(&member[1])) cls.methodNames.push_back(name->value);
        else cls.methodNames.push_back(privateName(id, std::get<IRPrivateMember>(member[1])));
        ++builder.classDepth;
        s.rhs.push_back(closure(out, b, i + 1, value, id));
        --builder.classDepth;
        i += 2;
    }
    out.push_back(std::move(s));
    if (mode == Mode::REGISTERS) out.push_back(assign({registerValue(reg)}, {symbol(id)}));
    else if (id != dest) out.push_back(assign({symbol(dest)}, {symbol(id)}));
}

void FunctionBuilder::instruction(ASTBlock& out, uint32_t b, uint32_t i)
{
    const auto& insn = ir.blocks[b].instructions[i];
    const auto& o = insn.operands;
    auto get = [&](size_t n) { return operand(o.at(n), b, i); };
    auto dest = [&] {
        auto reg = std::get<IRRegister>(o[0]).index;
        return mode == Mode::REGISTERS ? registerValue(reg) : symbol(definitionBinding(definition(b, i, reg)));
    };
    auto emit = [&](ASTExpr e) { out.push_back(assign({dest()}, {std::move(e)})); };
    auto index = [&](ASTExpr base, const IROperand& key) {
        if (auto s = std::get_if<IRConstantString>(&key); s && identifier(s->value) &&
            !(builder.classDepth && s->value.starts_with('_') && !s->value.starts_with("__"))) return expr(EK::INDEX, s->value, {base});
        return expr(EK::INDEX, {}, {base, operand(key, b, i)});
    };
    auto results = [&](IRRegisterRange r, ASTExpr e) {
        if (r.count < 0)
        {
            e->multret = true;
            // A duplicated block defines its pack again; each copy uses its own.
            packs.insert_or_assign(ssa.blocks[b].instructions[i].packDefinition.value(), e);
        }
        else if (!r.count) { ASTStatement s{SK::EXPRESSION}; s.rhs = {e}; out.push_back(std::move(s)); }
        else
        {
            std::vector<ASTExpr> lhs;
            for (int n = 0; n < r.count; ++n)
                lhs.push_back(mode == Mode::REGISTERS ? registerValue(uint16_t(r.start + n)) : symbol(definitionBinding(definition(b, i, r.start + n))));
            e->multret = r.count > 1;
            out.push_back(assign(std::move(lhs), {e}));
        }
    };
    switch (insn.op)
    {
    case IROp::MOVE: emit(get(1)); break;
    case IROp::ADD: case IROp::SUB: case IROp::MUL: case IROp::DIV: case IROp::IDIV: case IROp::MOD: case IROp::POW: case IROp::AND: case IROp::OR:
    {
        static constexpr BinaryOp ops[] = {BinaryOp::ADD, BinaryOp::SUB, BinaryOp::MUL, BinaryOp::DIV, BinaryOp::IDIV, BinaryOp::MOD, BinaryOp::POW, BinaryOp::AND, BinaryOp::OR};
        auto lhs = get(1);
        emit(binary(ops[int(insn.op) - int(IROp::ADD)], std::move(lhs), get(2))); break;
    }
    case IROp::CONCAT:
    {
        auto values = range(std::get<IRRegisterRange>(o[1]), b, i);
        auto e = values.back();
        for (size_t n = values.size() - 1; n-- > 0;) e = binary(BinaryOp::CONCAT, values[n], e);
        emit(e); break;
    }
    case IROp::NOT: case IROp::MINUS: case IROp::LENGTH:
        emit(unary(insn.op == IROp::NOT ? UnaryOp::NOT : insn.op == IROp::MINUS ? UnaryOp::NEGATE : UnaryOp::LENGTH, get(1))); break;
    case IROp::GETGLOBAL: emit(expr(EK::GLOBAL, std::get<IRConstantString>(o[1]).value)); break;
    case IROp::SETGLOBAL: out.push_back(assign({expr(EK::GLOBAL, std::get<IRConstantString>(o[0]).value)}, {get(1)})); break;
    case IROp::GETUPVAL: emit(get(1)); break;
    case IROp::SETUPVAL: out.push_back(assign({get(0)}, {get(1)})); break;
    case IROp::CLOSEUPVALS:
        // Closures created so far keep their cells; later ones get new cells.
        if (mode == Mode::REGISTERS)
            for (auto reg = std::get<IRRegister>(o[0]).index; reg < cellRegisters.size(); ++reg)
                if (cellRegisters[reg])
                {
                    auto cell = expr(EK::TABLE);
                    cell->fields.push_back({nullptr, registerValue(reg)});
                    out.push_back(assign({registerSlot(reg)}, {cell}));
                }
        break;
    case IROp::GETIMPORT:
    {
        auto e = expr(EK::GLOBAL, std::get<IRConstantString>(o[1]).value);
        for (size_t n = 2; n < o.size(); ++n) e = index(e, o[n]);
        emit(e); break;
    }
    case IROp::GETTABLE: emit(index(get(1), o[2])); break;
    case IROp::SETTABLE:
    {
        auto value = get(2);
        if (value->kind == EK::SYMBOL && builder.ast.symbols[value->symbol].captured)
        {
            auto snapshot = builder.newSymbol(function->id);
            out.push_back(assign({symbol(snapshot)}, {value})); value = symbol(snapshot);
        }
        out.push_back(assign({index(get(0), o[1])}, {value})); break;
    }
    case IROp::GETPRIVATE:
        emit(expr(EK::INDEX, privateName(upvalues.at(std::get<IRUpvalue>(o[3]).index), std::get<IRPrivateMember>(o[2])), {get(1)})); break;
    case IROp::SETPRIVATE:
        out.push_back(assign({expr(EK::INDEX, privateName(upvalues.at(std::get<IRUpvalue>(o[2]).index), std::get<IRPrivateMember>(o[1])), {get(0)})}, {get(3)})); break;
    case IROp::NEWTABLE: emit(expr(EK::TABLE)); break;
    case IROp::DUPTABLE: emit(get(1)); break;
    case IROp::SETLIST:
    {
        ASTStatement s{SK::SETLIST}; s.lhs = {get(0)};
        s.firstIndex = std::get<IRImmediate>(o[1]).value;
        s.rhs = range(std::get<IRRegisterRange>(o[2]), b, i);
        out.push_back(std::move(s)); break;
    }
    case IROp::CLOSURE: case IROp::DUPCLOSURE:
    {
        if (mode == Mode::REGISTERS)
        {
            // Scope the capture snapshots to the closure's creation.
            ASTStatement scope{SK::DO};
            auto value = closure(scope.body, b, i);
            scope.body.push_back(assign({dest()}, {value}));
            if (scope.body.size() == 1) out.push_back(std::move(scope.body[0]));
            else out.push_back(std::move(scope));
            break;
        }
        auto id = dest()->symbol;
        auto& info = builder.ast.symbols[id];
        const auto& debugname = builder.ssa.cfg.ir.functions.at(std::get<IRFunctionRef>(o[1]).ref).debugname;
        if (debugname && (info.kind != ASTSymbol::Kind::FUNCTION || !info.debugname)) info.debugname = debugname;
        info.kind = ASTSymbol::Kind::FUNCTION;
        emit(closure(out, b, i)); break;
    }
    case IROp::NAMECALL: case IROp::NAMECALLPRIVATE:
        // Reconstructed together with its CALL. The VM copies the receiver now.
        if (mode == Mode::REGISTERS) out.push_back(assign({registerValue(uint16_t(std::get<IRRegister>(o[0]).index + 1))}, {get(1)}));
        break;
    case IROp::CALL:
    {
        auto fnValue = use(b, i, std::get<IRRegister>(o[1]).index);
        const auto& origin = ssa.values[fnValue];
        auto args = std::get<IRRegisterRange>(o[2]);
        ASTExpr e;
        const auto* source = origin.kind == SSAValue::Kind::INSTRUCTION ? &ir.blocks[origin.block].instructions[origin.instruction] : nullptr;
        if (source && (source->op == IROp::NAMECALL || source->op == IROp::NAMECALLPRIVATE))
        {
            const auto& method = *source;
            auto receiver = mode == Mode::REGISTERS ? registerValue(uint16_t(std::get<IRRegister>(o[1]).index + 1)) :
                operand(method.operands[1], origin.block, origin.instruction);
            const auto name = method.op == IROp::NAMECALL ? std::get<IRConstantString>(method.operands[2]).value :
                privateName(upvalues.at(std::get<IRUpvalue>(method.operands[3]).index), std::get<IRPrivateMember>(method.operands[2]));
            if (!identifier(name)) fail(b, "NAMECALL method is not an identifier");
            e = expr(EK::METHOD_CALL, name, {receiver});
            ++args.start; if (args.count >= 0) --args.count;
        }
        else e = expr(EK::CALL, {}, {get(1)});
        e->tableCall = insn.tableCall;
        e->argumentsBeforeCallee = insn.argumentsBeforeCallee;
        if (e->argumentsBeforeCallee && origin.kind == SSAValue::Kind::INSTRUCTION && origin.block == b && origin.instruction + 1 == i &&
            !out.empty() && out.back().kind == SK::ASSIGN && out.back().lhs.size() == 1 && out.back().rhs.size() == 1 &&
            out.back().lhs[0]->kind == EK::SYMBOL && e->children[0]->kind == EK::SYMBOL &&
            out.back().lhs[0]->symbol == e->children[0]->symbol && !builder.ast.symbols[e->children[0]->symbol].captured)
        {
            // The fallback loads the function after evaluating its arguments.
            // Attach that load now: open-result arguments are stored as nested
            // expressions and must still execute before the callee lookup.
            e->children[0] = out.back().rhs[0];
            out.pop_back();
        }
        auto arguments = range(args, b, i);
        e->children.insert(e->children.end(), arguments.begin(), arguments.end());
        results(std::get<IRRegisterRange>(o[0]), e); break;
    }
    case IROp::VARARGS:
        if (auto r = std::get<IRRegisterRange>(o[0]); r.count != 0) results(r, expr(EK::VARARGS));
        break;
    default: fail(b, "terminator encountered inside a basic block");
    }
}

void FunctionBuilder::instructions(ASTBlock& out, uint32_t b)
{
    // Shared tails are duplicated into each path that reaches them. Nested
    // short-circuit expressions can multiply those copies; past this budget the
    // function is emitted by the register-level fallback instead.
    if (++emitted > 8 * ir.blocks.size() + 256) fail(b, "control-flow duplication budget exceeded");
    for (uint32_t i = 0; i + 1 < ir.blocks[b].instructions.size(); ++i)
        if (ir.blocks[b].instructions[i].op == IROp::NEWCLASS) classStatement(out, b, i);
        else instruction(out, b, i);
}

void FunctionBuilder::region(ASTBlock& out, uint32_t start, uint32_t stop, const Loop* active)
{
    const uint32_t exit = uint32_t(ir.blocks.size());
    auto transfer = [&](uint32_t target) -> std::optional<SK> {
        if (!active) return {};
        // Follows a chain of empty jumps; a cycle can't reach an exit on a later lap.
        for (uint32_t steps = 0; target < exit && steps <= exit; ++steps)
        {
            if (target == active->exit || (active->skips && active->skips->count(target))) return SK::BREAK;
            if (target == active->header && !active->forLoop) return SK::CONTINUE;
            if (target == active->continuation &&
                (!active->forLoop || ir.blocks[target].instructions.size() == 1)) return SK::CONTINUE;
            const auto& block = ir.blocks[target];
            if (block.instructions.size() != 1 || block.instructions.back().op != IROp::JUMP) return {};
            target = cfg.blocks[target].successors[0];
        }
        return {};
    };
    // Emits a transfer to `target`; a skipping exit first records which one.
    auto emitTransfer = [&](ASTBlock& block, uint32_t target, SK action) {
        if (action == SK::BREAK && active && active->skips)
            for (uint32_t steps = 0; target < exit && steps <= exit; ++steps)
            {
                if (auto found = active->skips->find(target); found != active->skips->end())
                {
                    block.push_back(assign({symbol(active->flag)}, {literal(double(found->second))}));
                    break;
                }
                const auto& code = ir.blocks[target].instructions;
                if (target == active->exit || code.size() != 1 || code.back().op != IROp::JUMP) break;
                target = cfg.blocks[target].successors[0];
            }
        block.push_back(ASTStatement{action});
    };
    // A loop's exit is where its breaks lead: blocks that only jump onward
    // are the same exit (breaks may target either, after jump threading).
    auto resolve = [&](uint32_t target) {
        for (uint32_t steps = 0; target < exit && target != stop && steps <= exit; ++steps)
        {
            const auto& code = ir.blocks[target].instructions;
            if (code.size() != 1 || code.back().op != IROp::JUMP || loopAt[target] >= 0) break;
            auto next = code.back().successor(0).ref;
            if (next == target || visited[next] || loopAt[next] >= 0) break;
            target = next;
        }
        return target;
    };
    // A copy of a shared tail lasts until this region ends.
    bool copying = false;
    struct EndCopy
    {
        std::vector<std::unordered_map<SSAValueId, ASTSymbolId>>& copies;
        const bool& copying;
        ~EndCopy() { if (copying) copies.pop_back(); }
    } endCopy{copies, copying};
    uint32_t b = start;
    while (b != stop && b != exit)
    {
        if (active && b == active->exit)
        { out.push_back(ASTStatement{SK::BREAK}); return; }
        bool loopEpilogue = active && active->forLoop && b == active->latch;
        if (active && visited[b] && (b == active->continuation || b == active->header) && !loopEpilogue)
        { out.push_back(ASTStatement{SK::CONTINUE}); return; }
        if (visited[b] && !loopEpilogue)
        {
            // A block shared by several paths (for example the tail of
            // `a and b or c`) is emitted once per path: each execution still
            // runs exactly one copy. Re-entering an enclosing loop's own
            // header, latch or exit is a multi-level transfer, which can't be.
            // A loop header is only reached again through its back edge, and
            // a loop's emission relies on its body not being emitted yet.
            auto op = ir.blocks[b].instructions.back().op;
            if (loopAt[b] >= 0) fail(b, "control flow re-enters an emitted loop header");
            if (op == IROp::FORNPREP || op == IROp::FORGPREP) fail(b, "control flow re-enters an emitted for loop");
            for (auto loop = active; loop; loop = loop->parent)
                if (b == loop->header || b == loop->continuation || b == loop->exit || b == loop->latch)
                    fail(b, "control flow transfers to an enclosing loop's header, latch or exit");
            if (!copying)
            {
                copies.emplace_back();
                copying = true;
            }
        }
        const auto& term = ir.blocks[b].instructions.back();
        uint32_t ti = uint32_t(ir.blocks[b].instructions.size() - 1);

        // A natural loop whose header is also a FOR*PREP (`repeat for ... end until c`)
        // is emitted first; its body then reaches the prep with the loop active.
        const CFGLoop* natural = nullptr;
        if (loopAt[b] >= 0 && (!active || (active->header != b && !(active->forLoop && active->latch == b))))
            natural = &cfg.loops[loopAt[b]];

        // FOR*PREP retains the exact evaluation order of the initial expressions.
        if (!natural && (term.op == IROp::FORNPREP || term.op == IROp::FORGPREP))
        {
            visited[b] = true;
            instructions(out, b);
            auto base = std::get<IRRegister>(term.operands[0]).index;
            uint32_t header, latch = exit, after;
            ASTStatement loop{term.op == IROp::FORNPREP ? SK::NUMERIC_FOR : SK::GENERIC_FOR};
            if (term.op == IROp::FORNPREP)
            {
                header = term.successor(1).ref;
                after = resolve(term.successor(0).ref);
                // Nested loops use distinct control registers, so the latch is
                // the next FORNLOOP on this base. Jump threading and duplicated
                // returns can give its edges different, equivalent targets than
                // the prep's: the back edge may skip a header that only jumps
                // onward (`do continue end`), and either exit may be a copy.
                for (uint32_t node = b + 1; node < ir.blocks.size(); ++node)
                {
                    const auto& candidate = ir.blocks[node].instructions.back();
                    if (candidate.op == IROp::FORNLOOP && std::get<IRRegister>(candidate.operands[0]).index == base)
                    { latch = node; break; }
                }
                if (latch == exit) fail(b, "numeric loop has no matching latch");
                auto indexValue = definition(b, ti, base + 2);
                auto id = binding(indexValue);
                builder.ast.symbols[id].loopVariable = true;
                loop.names = {id};
                loop.rhs = {operand(IRRegister{uint8_t(base + 2)}, b, ti), operand(IRRegister{base}, b, ti), operand(IRRegister{uint8_t(base + 1)}, b, ti)};
            }
            else
            {
                latch = term.successor(0).ref;
                const auto& end = ir.blocks[latch].instructions.back();
                if (end.op != IROp::FORGLOOP) fail(b, "generic loop has no matching latch");
                header = end.successor(0).ref;
                after = resolve(end.successor(1).ref);
                for (int v = 0; v < std::get<IRImmediate>(end.operands[1]).value; ++v)
                {
                    auto id = binding(definition(latch, uint32_t(ir.blocks[latch].instructions.size() - 1), base + 3 + v));
                    builder.ast.symbols[id].loopVariable = true; loop.names.push_back(id);
                }
                loop.rhs = {operand(IRRegister{base}, b, ti), operand(IRRegister{uint8_t(base + 1)}, b, ti), operand(IRRegister{uint8_t(base + 2)}, b, ti)};
            }
            Loop context{header, latch, after, true, false, latch, active};
            // An inlined function's `return` inside the loop leaves it for code
            // that rejoins the loop's own continuation further on. Those exits
            // break with a flag, and the code after the loop branches on it.
            std::map<uint32_t, int> skips;
            uint32_t join = exit;
            {
                auto postdominators = [&](uint32_t node) {
                    std::vector<uint32_t> chain;
                    for (int p = int(node); p >= 0 && uint32_t(p) < exit && chain.size() <= exit; p = cfg.blocks[p].immediatePostDominator)
                        chain.push_back(uint32_t(p));
                    return chain;
                };
                auto inBody = [&](uint32_t node) { return node > b && node <= latch; };
                // Edges from nested loops would need multi-level breaks.
                std::vector<bool> nested(ir.blocks.size());
                for (const auto& other : cfg.loops)
                    if (inBody(other.header) && other.header != header)
                        for (auto node : other.blocks) nested[node] = true;
                for (uint32_t node = b + 1; node <= latch && node < exit; ++node)
                {
                    const auto& code = ir.blocks[node].instructions.back();
                    if ((code.op == IROp::FORNPREP || code.op == IROp::FORGPREP) && node != b)
                        for (uint32_t inner = node + 1; inner <= latch; ++inner)
                        {
                            nested[inner] = true;
                            const auto& end = ir.blocks[inner].instructions.back();
                            if ((end.op == IROp::FORNLOOP || end.op == IROp::FORGLOOP) &&
                                std::get<IRRegister>(end.operands[0]).index == std::get<IRRegister>(code.operands[0]).index) break;
                        }
                }
                auto exitChain = postdominators(after);
                bool valid = true;
                for (uint32_t node = b + 1; valid && node <= latch && node < exit; ++node)
                {
                    if (!cfg.blocks[node].reachable) continue;
                    for (auto target : cfg.blocks[node].successors)
                    {
                        if (inBody(target) || target == after || resolve(target) == after) continue;
                        auto chain = postdominators(target);
                        auto meet = std::find_first_of(chain.begin(), chain.end(), exitChain.begin(), exitChain.end());
                        if (meet == chain.end() || *meet == after) continue; // Returns, or runs code then exits normally.
                        if (nested[node] || (join != exit && join != *meet)) { valid = false; break; }
                        join = *meet;
                        skips.try_emplace(target, int(skips.size() + 1));
                    }
                }
                if (!valid || visited[join]) skips.clear();
            }
            ASTSymbolId flag = none;
            if (!skips.empty())
            {
                flag = builder.newSymbol(function->id);
                builder.ast.symbols[flag].debugname = "exit";
                out.push_back(assign({symbol(flag)}, {literal(0.0)}));
                context.skips = &skips;
                context.flag = flag;
            }
            region(loop.body, header, exit, &context);
            if (latch < exit) visited[latch] = true;
            out.push_back(std::move(loop));
            if (flag == none) { b = after; continue; }
            ASTBlock dispatch;
            ASTBlock* tail = &dispatch;
            for (const auto& [target, index] : skips)
            {
                ASTStatement test{SK::IF};
                test.condition = binary(BinaryOp::EQ, symbol(flag), literal(double(index)));
                region(test.body, target, join, active);
                tail->push_back(std::move(test));
                tail = &tail->back().alternative;
            }
            region(*tail, after, join, active);
            for (auto& s : dispatch) out.push_back(std::move(s));
            b = join; continue;
        }

        if (natural)
        {
            auto inside = [&](uint32_t node) { return std::binary_search(natural->blocks.begin(), natural->blocks.end(), node); };
            // The loop's follow: where all of its exits meet, when they do.
            uint32_t after = natural->exits.empty() ? exit : resolve(natural->exits.back());
            if (auto post = cfg.blocks[b].immediatePostDominator; post >= 0 && uint32_t(post) < exit && !inside(uint32_t(post)) && !visited[post])
                after = resolve(uint32_t(post));
            else if (natural->exits.size() > 1)
            {
                // Inside an endless loop there are no postdominators. Exits that
                // run some code, then jump to the same block, still meet there.
                uint32_t common = exit;
                for (auto e : natural->exits)
                {
                    uint32_t target = resolve(e);
                    const auto& end = ir.blocks[target].instructions.back();
                    if (end.op == IROp::JUMP && target == e && !visited[target]) target = resolve(end.successor(0).ref);
                    if (common == exit) common = target;
                    else if (common != target) { common = exit; break; }
                }
                if (common != exit && !inside(common) && !visited[common]) after = common;
            }
            // A header test that leaves the loop is a while condition when it
            // exits to the loop's follow; otherwise (`if c then x = 1 break end`
            // first in a `while true` loop) its exit block is part of the body.
            auto testExit = [&] {
                const auto& successors = cfg.blocks[b].successors;
                if (term.op != IROp::BRANCH || successors.size() != 2 || inside(successors[0]) == inside(successors[1])) return false;
                return natural->exits.size() == 1 || resolve(inside(successors[0]) ? successors[1] : successors[0]) == after;
            };
            if (testExit())
            {
                auto taken = cfg.blocks[b].successors[0], fallthrough = cfg.blocks[b].successors[1];
                uint32_t body = inside(taken) ? taken : fallthrough;
                after = resolve(inside(taken) ? fallthrough : taken);
                ASTStatement loop{SK::WHILE}; loop.condition = literal(true);
                visited[b] = true; instructions(loop.body, b);
                ASTStatement guard{SK::IF}; guard.condition = inside(taken) ? negate(condition(b)) : condition(b);
                guard.body.push_back(ASTStatement{SK::BREAK}); loop.body.push_back(std::move(guard));
                Loop context{b, b, after, false, false, exit, active};
                region(loop.body, body, b, &context);
                out.push_back(std::move(loop)); b = after; continue;
            }
            uint32_t latch = exit;
            if (natural->latches.size() == 1)
            {
                // An `until` test leaves the loop on one edge and repeats on the
                // other, directly or (unoptimized) through a separate back jump.
                auto l = natural->latches[0];
                if (ir.blocks[l].instructions.size() == 1 && ir.blocks[l].instructions.back().op == IROp::JUMP &&
                    cfg.blocks[l].predecessors.size() == 1 && inside(cfg.blocks[l].predecessors[0]) &&
                    cfg.blocks[l].predecessors[0] != b)
                    l = cfg.blocks[l].predecessors[0];
                const auto& end = ir.blocks[l].instructions.back();
                const auto& successors = cfg.blocks[l].successors;
                if (end.op == IROp::BRANCH && successors.size() == 2 && inside(successors[0]) != inside(successors[1]) &&
                    (natural->exits.size() == 1 || successors[inside(successors[0]) ? 1 : 0] == after) && l != b)
                    latch = l;
                // `continue` evaluates the `until` condition, so the test's own
                // instructions must fold into it: loads used only by the test.
                // A value merged at the test comes from a multi-block condition.
                const auto& code = ir.blocks[l].instructions;
                for (auto u : ssa.blocks[l].instructions.back().uses)
                    if (ssa.values[u.value].kind == SSAValue::Kind::PHI && ssa.values[u.value].block == l) latch = exit;
                for (uint32_t i = 0; latch != exit && i + 1 < code.size(); ++i)
                {
                    auto op = code[i].op;
                    bool load = op == IROp::MOVE || op == IROp::GETUPVAL || op == IROp::GETIMPORT || op == IROp::GETGLOBAL;
                    const auto& definitions = ssa.blocks[l].instructions[i].definitions;
                    if (!load || definitions.size() != 1 || ssa.blocks[l].liveOut[definitions[0].reg] ||
                        groupDefinitions[groups.root(definitions[0].value)] != 1)
                        latch = exit;
                }
            }
            ASTStatement loop{latch != exit ? SK::REPEAT : SK::WHILE};
            loop.condition = literal(true);
            Loop context{b, latch != exit ? latch : b, after, false, latch != exit, latch, active};
            region(loop.body, b, exit, &context);
            if (latch != exit)
            {
                ASTBlock loads;
                instructions(loads, latch);
                auto test = condition(latch);
                for (auto it = loads.rbegin(); it != loads.rend(); ++it)
                {
                    if (it->kind != SK::ASSIGN || it->lhs.size() != 1 || it->lhs[0]->kind != EK::SYMBOL || it->rhs.size() != 1)
                        fail(latch, "unexpected loop condition load");
                    substitute(test, it->lhs[0]->symbol, it->rhs[0]);
                }
                // The edge that stays in the loop repeats it.
                auto taken = ir.blocks[latch].instructions.back().successor(0).ref;
                loop.condition = inside(taken) ? negate(test) : test;
            }
            out.push_back(std::move(loop)); b = after; continue;
        }

        visited[b] = true;
        // The `until` test's loads are folded into the condition.
        if (active && active->repeat && b == active->latch) return;
        instructions(out, b);
        switch (term.op)
        {
        case IROp::RETURN:
        {
            ASTStatement s{SK::RETURN}; s.rhs = range(std::get<IRRegisterRange>(term.operands[0]), b, ti);
            out.push_back(std::move(s)); return;
        }
        case IROp::JUMP:
        {
            uint32_t next = cfg.blocks[b].successors.at(0);
            if (auto action = transfer(next); action && next != stop)
            { emitTransfer(out, next, *action); return; }
            if (active && next == active->exit) { out.push_back(ASTStatement{SK::BREAK}); return; }
            if (active && next == active->continuation)
            {
                if (next == stop) return;
                if (!active->forLoop && !active->repeat) { out.push_back(ASTStatement{SK::CONTINUE}); return; }
                // An explicit continue target is a separate block containing only
                // the latch (or repeat condition). Ordinary fallthrough emits it.
                if (next != b + 1 && (!active->forLoop || ir.blocks[next].instructions.size() == 1))
                { out.push_back(ASTStatement{SK::CONTINUE}); return; }
            }
            b = next; break;
        }
        case IROp::BRANCH:
        {
            if (cfg.blocks[b].successors.size() == 1)
            {
                // Equal successors do not make a comparison removable: its
                // metamethod can still produce observable effects.
                ASTStatement test{SK::IF}; test.condition = condition(b); out.push_back(std::move(test));
                b = cfg.blocks[b].successors[0]; break;
            }
            // Plan short-circuit regions from the inside out before emitting
            // either arm. Planning must not create symbols/closures or mark blocks
            // visited: an outer test may be unable to absorb a candidate region.
            struct TestRegion
            {
                struct Step { bool onTaken, sharedTaken; std::shared_ptr<TestRegion> child; };
                uint32_t entry, taken, fallthrough;
                std::set<uint32_t> nodes;
                std::vector<Step> steps;
                uint32_t prefix = UINT32_MAX;
            };
            // `planned` is the set of blocks already absorbed by the enclosing
            // plans. Each call undoes its own marks, so callers keep their view.
            auto markPlanned = [&](uint32_t node) { if (!planned[node]) { planned[node] = true; plannedLog.push_back(node); } };
            auto unmarkPlanned = [&](size_t mark) {
                for (; plannedLog.size() > mark; plannedLog.pop_back()) planned[plannedLog.back()] = false;
            };
            // A nested region ends at `shared` only through an edge from one of
            // its own (unplanned, unemitted) blocks.
            auto enterable = [&](uint32_t target) {
                for (auto pred : cfg.blocks[target].predecessors)
                    if (cfg.blocks[pred].reachable && !planned[pred] && !visited[pred]) return true;
                return false;
            };
            // A condition can't assign a variable. A test that first writes a
            // value live at its continuation, then guards a block that leaves
            // the function, is an if statement nested in the arm:
            // `if a then x += 1 if b then return end end`, not `a and b`.
            auto nestedGuard = [&](uint32_t child, uint32_t shared) {
                const auto& successors = cfg.blocks[child].successors;
                if (successors[0] != shared && successors[1] != shared) return false;
                uint32_t other = successors[0] == shared ? successors[1] : successors[0];
                if (!cfg.blocks[other].successors.empty()) return false;
                for (const auto& insn : ssa.blocks[child].instructions)
                    for (auto d : insn.definitions)
                        if (ssa.blocks[shared].liveIn[d.reg]) return true;
                return false;
            };
            // A test that computes values its own arm then uses is an if nested
            // in the outer arm (`if a then local x = f() if x then use(x) end end`);
            // merging it into `a and x` would need a flag for the arm's values.
            // With an else arm, nesting would repeat the else instead.
            auto armUsesTest = [&](uint32_t child, uint32_t shared) {
                // Only without an else arm: the arm rejoins `shared` right away.
                if (cfg.blocks[child].immediatePostDominator != int(shared)) return false;
                const auto& successors = cfg.blocks[child].successors;
                uint32_t other = successors[0] == shared ? successors[1] : successors[0];
                const auto& code = ssa.blocks[child].instructions;
                for (size_t i = 0; i + 1 < code.size(); ++i)
                    for (auto d : code[i].definitions)
                        if (ssa.blocks[other].liveIn[d.reg]) return true;
                return false;
            };
            std::function<TestRegion(uint32_t, uint32_t)> planTest;
            planTest = [&](uint32_t entry, uint32_t boundary) {
                const auto& successors = cfg.blocks[entry].successors;
                TestRegion plan{entry, successors[0], successors[1], {entry}, {}};
                const size_t scope = plannedLog.size();
                markPlanned(entry);
                for (;;)
                {
                    if (plan.taken == boundary || plan.fallthrough == boundary) break;
                    bool merged = false;
                    for (bool onTaken : {true, false})
                    {
                        uint32_t child = onTaken ? plan.taken : plan.fallthrough;
                        uint32_t shared = onTaken ? plan.fallthrough : plan.taken;
                        if (child <= entry || child == stop || child >= exit || visited[child] || planned[child] ||
                            (active && (child == active->header || child == active->continuation || child == active->exit))) continue;
                        const auto& node = cfg.blocks[child];
                        if (ir.blocks[child].instructions.back().op != IROp::BRANCH || node.successors.size() != 2 ||
                            std::any_of(node.predecessors.begin(), node.predecessors.end(),
                                [&](uint32_t pred) { return cfg.blocks[pred].reachable && !planned[pred]; }) ||
                            loopAt[child] >= 0 || shared >= exit || !enterable(shared) || nestedGuard(child, shared) ||
                            armUsesTest(child, shared)) continue;
                        auto nested = planTest(child, shared);
                        // Inlined condition evaluation can contain its own ifs.
                        // Follow their postdominators to the actual outer test.
                        uint32_t tail = child;
                        while (nested.taken != shared && nested.fallthrough != shared)
                        {
                            auto next = cfg.blocks[tail].immediatePostDominator;
                            if (next <= int32_t(tail) || uint32_t(next) >= exit || uint32_t(next) >= shared || uint32_t(next) == stop ||
                                visited[next] || ir.blocks[next].instructions.back().op != IROp::BRANCH ||
                                cfg.blocks[next].successors.size() != 2) break;
                            std::set<uint32_t> prefix;
                            std::vector<uint32_t> work{child};
                            bool closed = true;
                            while (!work.empty() && closed)
                            {
                                auto node = work.back(); work.pop_back();
                                if (node == uint32_t(next) || !prefix.insert(node).second) continue;
                                if (node < child || node >= uint32_t(next) || node == stop || visited[node] ||
                                    (active && (node == active->header || node == active->continuation || node == active->exit)) ||
                                    std::any_of(cfg.loops.begin(), cfg.loops.end(),
                                        [&](const CFGLoop& loop) { return loop.header == node; }))
                                { closed = false; break; }
                                for (auto successor : cfg.blocks[node].successors) work.push_back(successor);
                            }
                            prefix.insert(uint32_t(next));
                            for (auto node : prefix)
                                for (auto pred : cfg.blocks[node].predecessors)
                                    if (cfg.blocks[pred].reachable && !prefix.count(pred) && !planned[pred]) closed = false;
                            if (!closed) break;
                            tail = uint32_t(next);
                            const size_t prefixScope = plannedLog.size();
                            for (auto node : prefix) markPlanned(node);
                            // The prefix includes `tail`, which is also the nested entry.
                            const auto& sharedPreds = cfg.blocks[shared].predecessors;
                            bool reachable = enterable(shared) || std::find(sharedPreds.begin(), sharedPreds.end(), tail) != sharedPreds.end();
                            if (reachable) nested = planTest(tail, shared);
                            unmarkPlanned(prefixScope);
                            if (!reachable) break;
                            nested.nodes.insert(prefix.begin(), prefix.end());
                            nested.prefix = child;
                        }
                        bool sharedTaken = nested.taken == shared;
                        if (!sharedTaken && nested.fallthrough != shared) continue;
                        plan.taken = sharedTaken ? nested.fallthrough : nested.taken;
                        plan.fallthrough = shared;
                        for (auto n : nested.nodes) markPlanned(n);
                        plan.nodes.insert(nested.nodes.begin(), nested.nodes.end());
                        plan.steps.push_back({onTaken, sharedTaken, std::make_shared<TestRegion>(std::move(nested))});
                        merged = true;
                        break;
                    }
                    if (!merged) break;
                }
                unmarkPlanned(scope);
                return plan;
            };
            std::function<ASTExpr(ASTBlock&, const TestRegion&)> emitTest;
            emitTest = [&](ASTBlock& output, const TestRegion& plan) {
                auto test = condition(plan.entry);
                for (const auto& step : plan.steps)
                {
                    auto result = symbol(builder.newSymbol(function->id));
                    ASTStatement evaluation{SK::IF};
                    evaluation.condition = step.onTaken ? test : negate(test);
                    if (step.child->prefix != UINT32_MAX)
                        region(evaluation.body, step.child->prefix, step.child->entry, active);
                    visited[step.child->entry] = true;
                    instructions(evaluation.body, step.child->entry);
                    auto childTest = emitTest(evaluation.body, *step.child);
                    evaluation.body.push_back(assign({result}, {step.sharedTaken ? negate(childTest) : childTest}));
                    evaluation.alternative.push_back(assign({result}, {literal(false)}));
                    output.push_back(std::move(evaluation));
                    test = result;
                }
                return test;
            };
            auto testPlan = planTest(b, exit);
            uint32_t taken = testPlan.taken, fallthrough = testPlan.fallthrough;
            ASTExpr test = emitTest(out, testPlan);
            auto takenAction = transfer(taken), fallthroughAction = transfer(fallthrough);
            if (takenAction || fallthroughAction)
            {
                ASTStatement guard{SK::IF};
                guard.condition = takenAction ? test : negate(test);
                emitTransfer(guard.body, takenAction ? taken : fallthrough, takenAction ? *takenAction : *fallthroughAction);
                out.push_back(std::move(guard));
                if (takenAction && fallthroughAction) { emitTransfer(out, fallthrough, *fallthroughAction); return; }
                b = takenAction ? fallthrough : taken;
                break;
            }
            uint32_t join = cfg.blocks[b].immediatePostDominator < 0 ? exit : uint32_t(cfg.blocks[b].immediatePostDominator);
            bool terminalJoin = join == exit || (active &&
                (join == active->exit || join == active->header || join == active->continuation));
            if (active && join == active->exit) join = active->continuation;
            if (active && (join == active->header || join == active->continuation)) join = stop;
            // Explores an arm up to the enclosing boundary, one block per step.
            struct Arm { uint8_t bit; uint32_t boundary; std::vector<uint32_t> work, nodes; };
            auto step = [&](Arm& arm) {
                while (!arm.work.empty())
                {
                    auto node = arm.work.back(); arm.work.pop_back();
                    if (node == exit || (reach[node] & arm.bit)) continue;
                    if (!reach[node]) reachTouched.push_back(node);
                    reach[node] |= arm.bit; arm.nodes.push_back(node);
                    if (node != arm.boundary && node != stop && !visited[node] && !transfer(node))
                        for (auto successor : cfg.blocks[node].successors) arm.work.push_back(successor);
                    return true;
                }
                return false;
            };
            // An arm is closed when every path through it ends (return, break,
            // continue) or reaches the other arm's entry, and nothing else can
            // enter it. It is then `if test then <arm> end`, followed by the
            // other arm at this level, however the rest of the region continues.
            auto closed = [&](const Arm& arm) {
                for (auto node : arm.nodes)
                {
                    if (node == arm.boundary || visited[node] || transfer(node)) continue;
                    if (node == stop) return false;
                    for (auto pred : cfg.blocks[node].predecessors)
                        if (cfg.blocks[pred].reachable && !visited[pred] && (pred == arm.boundary || !(reach[pred] & arm.bit))) return false;
                }
                return true;
            };
            // Returns and loop transfers need not pass through the continuation.
            // Respect the enclosing boundary, then recover a shared successor
            // when strict postdominance can only identify the function/loop exit.
            std::optional<bool> guardArm; // true: the taken arm is closed.
            if (terminalJoin)
            {
                // Lockstep: a short closed arm is found without walking the rest.
                Arm yesArm{1, fallthrough, {taken}, {}}, noArm{2, taken, {fallthrough}, {}};
                bool yesMore = true, noMore = true;
                while (yesMore && noMore) { yesMore = step(yesArm); noMore = step(noArm); }
                if (!noMore && closed(noArm)) guardArm = false;
                else if (!yesMore && closed(yesArm)) guardArm = true;
                else
                {
                    while (step(yesArm)) {}
                    while (step(noArm)) {}
                    if (closed(noArm)) guardArm = false;
                    else if (closed(yesArm)) guardArm = true;
                }
                if (!guardArm)
                {
                    Arm yes{4, exit, {taken}, {}}, no{8, exit, {fallthrough}, {}};
                    while (step(yes)) {}
                    while (step(no)) {}
                    if (stop != exit && (reach[stop] & 12)) join = stop;
                    // Bytecode blocks are ordered by PC. The first shared forward
                    // block is the continuation of a structured source branch, even
                    // when either arm also has paths ending in return/continue.
                    uint32_t first = exit;
                    for (auto node : yes.nodes)
                        if ((reach[node] & 8) && node > b && node < first && !visited[node] && !transfer(node)) first = node;
                    if (first != exit) join = first;
                }
                for (auto node : reachTouched) reach[node] = 0;
                reachTouched.clear();
            }
            if (guardArm)
            {
                uint32_t body = *guardArm ? taken : fallthrough, next = *guardArm ? fallthrough : taken;
                ASTStatement guard{SK::IF}; guard.condition = *guardArm ? test : negate(test);
                region(guard.body, body, next, active);
                out.push_back(std::move(guard));
                b = next; break;
            }
            ASTStatement branch{SK::IF}; branch.condition = negate(test);
            region(branch.body, fallthrough, join, active);
            region(branch.alternative, taken, join, active);
            out.push_back(std::move(branch));
            b = join; break;
        }
        case IROp::FORNLOOP: case IROp::FORGLOOP:
            if (!active || !active->forLoop) fail(b, "loop latch outside its loop");
            // A branch can enter the iteration epilogue early (for example an
            // inlined return). Execute its instructions, then actually transfer
            // to the next iteration instead of falling through the enclosing if.
            out.push_back(ASTStatement{SK::CONTINUE});
            return;
        default: fail(b, "unsupported terminator");
        }
    }
}

ASTExpr FunctionBuilder::upvalue(uint8_t index) const
{
    auto e = symbol(upvalues.at(index));
    return upvalueCells.at(index) ? expr(EK::INDEX, {}, {e, literal(1.0)}) : e;
}

// The variable (or spill table slot) that holds a register, or its cell.
ASTExpr FunctionBuilder::registerSlot(uint16_t reg)
{
    if (reg >= registerSymbols.size()) throw std::runtime_error("AST: register out of range");
    if (reg >= spillFrom) return expr(EK::INDEX, {}, {symbol(spillSymbol), literal(double(reg))});
    if (registerSymbols[reg] == none)
    {
        registerSymbols[reg] = builder.newSymbol(function->id);
        builder.ast.symbols[registerSymbols[reg]].debugname = "r" + std::to_string(reg);
    }
    return symbol(registerSymbols[reg]);
}

ASTExpr FunctionBuilder::registerValue(uint16_t reg)
{
    auto slot = registerSlot(reg);
    return cellRegisters[reg] ? expr(EK::INDEX, {}, {slot, literal(1.0)}) : slot;
}

ASTExpr FunctionBuilder::state(uint32_t block) const
{
    return binary(BinaryOp::EQ, symbol(stateSymbol), literal(double(block)));
}

// Numeric and generic loops stay `for` statements: their bodies, the blocks
// between the prep and the latch, are entered only through the prep. Others
// are emulated (numeric) or rejected (generic) by `transfer`.
void FunctionBuilder::findForRegions()
{
    const auto n = uint32_t(ir.blocks.size());
    auto jumpsTo = [&](uint32_t from, uint32_t to) {
        for (uint32_t steps = 0; from != to && steps < n; ++steps)
        {
            const auto& code = ir.blocks[from].instructions;
            if (code.size() != 1 || code.back().op != IROp::JUMP) return false;
            from = code.back().successor(0).ref;
        }
        return from == to;
    };
    for (uint32_t p = 0; p < n; ++p)
    {
        if (!cfg.blocks[p].reachable) continue;
        const auto& term = ir.blocks[p].instructions.back();
        if (term.op != IROp::FORNPREP && term.op != IROp::FORGPREP) continue;
        auto base = std::get<IRRegister>(term.operands[0]).index;
        ForRegion region{term.op == IROp::FORNPREP, p, n, 0, 0, 0, 0};
        if (region.numeric)
        {
            for (uint32_t node = p + 1; node < n; ++node)
            {
                const auto& end = ir.blocks[node].instructions.back();
                if (end.op == IROp::FORNLOOP && std::get<IRRegister>(end.operands[0]).index == base) { region.latch = node; break; }
            }
            if (region.latch == n) continue;
            const auto& end = ir.blocks[region.latch].instructions.back();
            region.first = term.successor(1).ref;
            region.prepExit = term.successor(0).ref;
            region.back = end.successor(0).ref;
            region.latchExit = end.successor(1).ref;
            if (jumpsTo(region.first, region.back)) region.first = region.back;
        }
        else
        {
            region.latch = term.successor(0).ref;
            const auto& end = ir.blocks[region.latch].instructions.back();
            if (end.op != IROp::FORGLOOP || std::get<IRRegister>(end.operands[0]).index != base) continue;
            region.first = region.back = end.successor(0).ref;
            region.prepExit = region.latchExit = end.successor(1).ref;
        }
        // An iteration may start outside the body: `for k in t do break end`
        // threads the back edge straight to the loop's exit.
        auto inside = [&](uint32_t node) { return node > p && node <= region.latch; };
        bool valid = !inside(region.prepExit) && !inside(region.latchExit);
        for (uint32_t node = p + 1; valid && node <= region.latch; ++node)
            if (cfg.blocks[node].reachable)
                for (auto pred : cfg.blocks[node].predecessors)
                    if (cfg.blocks[pred].reachable && !inside(pred) && !(pred == p && node == term.successor(region.numeric ? 1 : 0).ref))
                        valid = false;
        if (valid) forRegions.emplace(p, region);
    }
    // Regions must nest. Compiler output always does; drop any that don't.
    for (bool changed = true; changed;)
    {
        changed = false;
        for (auto a = forRegions.begin(); a != forRegions.end() && !changed; ++a)
            for (auto c = std::next(a); c != forRegions.end(); ++c)
                if (c->first <= a->second.latch && c->second.latch > a->second.latch)
                {
                    forRegions.erase(c);
                    changed = true;
                    break;
                }
    }
}

// Blocks first..last as states: `if state == b then ... end`, in PC order, so
// straight-line code falls through within one pass of the dispatch loop.
ASTBlock FunctionBuilder::states(uint32_t first, uint32_t last, const ForRegion* loop)
{
    ASTBlock out;
    for (uint32_t b = first; b <= last && b < ir.blocks.size(); ++b)
    {
        if (!cfg.blocks[b].reachable) continue;
        ASTStatement entry{SK::IF};
        entry.condition = state(b);
        instructions(entry.body, b);
        if (auto found = forRegions.find(b); found != forRegions.end())
        {
            forStatement(entry.body, found->second);
            b = found->second.latch;
        }
        else transfer(entry.body, b, loop);
        out.push_back(std::move(entry));
    }
    return out;
}

void FunctionBuilder::forStatement(ASTBlock& out, const ForRegion& loop)
{
    const auto& term = ir.blocks[loop.prep].instructions.back();
    const auto base = std::get<IRRegister>(term.operands[0]).index;
    auto setState = [&](ASTBlock& block, double value) { block.push_back(assign({symbol(stateSymbol)}, {literal(value)})); };
    auto stateIs = [&](double value) { return binary(BinaryOp::EQ, symbol(stateSymbol), literal(value)); };
    // -1 marks "no iteration started" and -2 "next iteration" (set by the
    // latch). Any other state leaving the body is a target outside the loop.
    setState(out, -1);
    ASTStatement statement{loop.numeric ? SK::NUMERIC_FOR : SK::GENERIC_FOR};
    std::vector<ASTExpr> registers, variables;
    if (loop.numeric)
    {
        statement.rhs = {registerValue(base + 2), registerValue(base), registerValue(base + 1)};
        registers = {registerValue(base + 2)};
    }
    else
    {
        statement.rhs = {registerValue(base), registerValue(base + 1), registerValue(base + 2)};
        const auto& end = ir.blocks[loop.latch].instructions.back();
        for (int64_t v = 0; v < std::get<IRImmediate>(end.operands[1]).value; ++v) registers.push_back(registerValue(uint16_t(base + 3 + v)));
    }
    for (size_t v = 0; v < registers.size(); ++v)
    {
        auto id = builder.newSymbol(function->id);
        builder.ast.symbols[id].loopVariable = true;
        statement.names.push_back(id);
        variables.push_back(symbol(id));
    }
    statement.body.push_back(assign(registers, variables));
    if (loop.first == loop.back) setState(statement.body, loop.back);
    else
    {
        ASTStatement start{SK::IF};
        start.condition = stateIs(-1);
        setState(start.body, loop.first);
        setState(start.alternative, loop.back);
        statement.body.push_back(std::move(start));
    }
    ASTStatement inner{SK::WHILE};
    inner.condition = literal(true);
    inner.body = states(loop.prep + 1, loop.latch, &loop);
    ASTStatement leave{SK::IF};
    leave.condition = binary(BinaryOp::OR, binary(BinaryOp::LE, symbol(stateSymbol), literal(double(loop.prep))),
        binary(BinaryOp::LT, literal(double(loop.latch)), symbol(stateSymbol)));
    leave.body.push_back(ASTStatement{SK::BREAK});
    inner.body.push_back(std::move(leave));
    statement.body.push_back(std::move(inner));
    ASTStatement escape{SK::IF};
    escape.condition = binary(BinaryOp::NOT_EQ, symbol(stateSymbol), literal(-2.0));
    escape.body.push_back(ASTStatement{SK::BREAK});
    statement.body.push_back(std::move(escape));
    out.push_back(std::move(statement));
    ASTStatement after{SK::IF};
    if (loop.prepExit == loop.latchExit)
    {
        after.condition = binary(BinaryOp::OR, stateIs(-1), stateIs(-2));
        setState(after.body, loop.latchExit);
    }
    else
    {
        after.condition = stateIs(-1);
        setState(after.body, loop.prepExit);
        ASTStatement ran{SK::IF};
        ran.condition = stateIs(-2);
        setState(ran.body, loop.latchExit);
        after.alternative.push_back(std::move(ran));
    }
    out.push_back(std::move(after));
}

// Emits the effect of block `b`'s terminator on the dispatch state.
void FunctionBuilder::transfer(ASTBlock& out, uint32_t b, const ForRegion* loop)
{
    const auto& term = ir.blocks[b].instructions.back();
    const uint32_t ti = uint32_t(ir.blocks[b].instructions.size() - 1);
    auto go = [&](ASTBlock& block, uint32_t target) { block.push_back(assign({symbol(stateSymbol)}, {literal(double(target))})); };
    auto branch = [&](ASTExpr test, uint32_t taken, uint32_t fallthrough) {
        ASTStatement s{SK::IF};
        s.condition = std::move(test);
        go(s.body, taken);
        go(s.alternative, fallthrough);
        out.push_back(std::move(s));
    };
    auto numericTest = [&](uint16_t base) {
        // The VM's test: step > 0 ? index <= limit : limit <= index.
        auto positive = [&] { return binary(BinaryOp::LT, literal(0.0), registerValue(uint16_t(base + 1))); };
        return binary(BinaryOp::OR,
            binary(BinaryOp::AND, positive(), binary(BinaryOp::LE, registerValue(uint16_t(base + 2)), registerValue(base))),
            binary(BinaryOp::AND, unary(UnaryOp::NOT, positive()), binary(BinaryOp::LE, registerValue(base), registerValue(uint16_t(base + 2)))));
    };
    switch (term.op)
    {
    case IROp::RETURN:
    {
        ASTStatement s{SK::RETURN};
        s.rhs = range(std::get<IRRegisterRange>(term.operands[0]), b, ti);
        out.push_back(std::move(s));
        return;
    }
    case IROp::JUMP: go(out, term.successor(0).ref); return;
    case IROp::BRANCH:
        if (term.successor(0).ref == term.successor(1).ref)
        {
            // The comparison can still run a metamethod.
            ASTStatement test{SK::IF};
            test.condition = condition(b);
            out.push_back(std::move(test));
            go(out, term.successor(0).ref);
        }
        else branch(condition(b), term.successor(0).ref, term.successor(1).ref);
        return;
    case IROp::FORNLOOP: case IROp::FORGLOOP:
    {
        auto base = std::get<IRRegister>(term.operands[0]).index;
        if (loop && loop->latch == b && loop->numeric == (term.op == IROp::FORNLOOP))
        {
            out.push_back(assign({symbol(stateSymbol)}, {literal(-2.0)}));
            out.push_back(ASTStatement{SK::BREAK});
            return;
        }
        if (term.op == IROp::FORGLOOP) fail(b, "generic loop latch outside its loop");
        out.push_back(assign({registerValue(uint16_t(base + 2))}, {binary(BinaryOp::ADD, registerValue(uint16_t(base + 2)), registerValue(uint16_t(base + 1)))}));
        branch(numericTest(base), term.successor(0).ref, term.successor(1).ref);
        return;
    }
    case IROp::FORNPREP:
        branch(numericTest(std::get<IRRegister>(term.operands[0]).index), term.successor(1).ref, term.successor(0).ref);
        return;
    case IROp::FORGPREP: fail(b, "generic loop body is entered outside its prep");
    default: fail(b, "unsupported terminator");
    }
}

void FunctionBuilder::dispatch()
{
    stateSymbol = builder.newSymbol(function->id);
    builder.ast.symbols[stateSymbol].debugname = "state";
    findForRegions();
    ASTStatement loop{SK::WHILE};
    loop.condition = literal(true);
    loop.body = states(0, uint32_t(ir.blocks.size() - 1), nullptr);
    // Every variable keeps its value across dispatch passes, so all are
    // declared up front rather than in the states that use them.
    ASTBlock prologue;
    for (const auto& parameter : ir.parameters)
    {
        auto reg = parameter.reg.index;
        auto id = function->parameters[&parameter - ir.parameters.data()];
        if (!cellRegisters[reg] && reg < spillFrom) continue;
        ASTExpr value = symbol(id);
        if (cellRegisters[reg])
        {
            value = expr(EK::TABLE);
            value->fields.push_back({nullptr, symbol(id)});
        }
        prologue.push_back(assign({registerSlot(reg)}, {value}));
    }
    for (uint16_t reg = 0; reg < cellRegisters.size(); ++reg)
        if (cellRegisters[reg] && reg >= ir.parameters.size()) prologue.push_back(assign({registerSlot(reg)}, {expr(EK::TABLE)}));
    ASTStatement declaration{SK::LOCAL};
    if (spillSymbol != none) declaration.lhs.push_back(symbol(spillSymbol));
    for (uint16_t reg = 0; reg < registerSymbols.size(); ++reg)
        if (registerSymbols[reg] != none && !builder.ast.symbols[registerSymbols[reg]].parameter)
            declaration.lhs.push_back(symbol(registerSymbols[reg]));
    declaration.lhs.push_back(symbol(stateSymbol));
    function->body.push_back(std::move(declaration));
    if (spillSymbol != none) function->body.push_back(assign({symbol(spillSymbol)}, {expr(EK::TABLE)}));
    for (auto& s : prologue) function->body.push_back(std::move(s));
    function->body.push_back(assign({symbol(stateSymbol)}, {literal(0.0)}));
    function->body.push_back(std::move(loop));
}

std::shared_ptr<ASTFunction> FunctionBuilder::run()
{
    if (mode == Mode::REGISTERS) dispatch();
    else region(function->body, 0, uint32_t(ir.blocks.size()));
    return function;
}

// Keep expression rewrites separate from control-flow recovery. In particular,
// moving a load/call across another effect can change metamethods and captures.
void eachExpr(ASTExpr& e, const std::function<void(ASTExpr&)>& visit, bool closures = true);
void eachBlock(ASTBlock& block, const std::function<void(ASTExpr&)>& visit, bool closures = true)
{
    for (auto& s : block)
    {
        for (auto& e : s.lhs) eachExpr(e, visit, closures);
        for (auto& e : s.rhs) eachExpr(e, visit, closures);
        eachExpr(s.condition, visit, closures);
        eachBlock(s.body, visit, closures); eachBlock(s.alternative, visit, closures);
    }
}
void eachExpr(ASTExpr& e, const std::function<void(ASTExpr&)>& visit, bool closures)
{
    if (!e) return;
    visit(e);
    for (auto& child : e->children) eachExpr(child, visit, closures);
    for (auto& field : e->fields) { eachExpr(field.key, visit, closures); eachExpr(field.value, visit, closures); }
    if (closures && e->function) eachBlock(e->function->body, visit, closures);
}
unsigned count(const ASTExpr& e, ASTSymbolId id)
{
    if (!e) return 0;
    unsigned result = e->kind == EK::SYMBOL && e->symbol == id;
    for (auto& child : e->children) result += count(child, id);
    for (auto& field : e->fields) result += count(field.key, id) + count(field.value, id);
    return result;
}
unsigned directUses(const ASTStatement& s, ASTSymbolId id)
{
    unsigned result = count(s.condition, id);
    for (const auto& e : s.rhs) result += count(e, id);
    for (const auto& e : s.lhs) if (e->kind != EK::SYMBOL) result += count(e, id);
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
    struct Use { ASTExpr* slot; Context context; unsigned depth; }; // Nesting depth of the slot.
    using Uses = std::unordered_map<ASTSymbolId, std::vector<Use>>;
    std::unordered_map<const ASTStatement*, Uses> statements;
    static void collect(ASTExpr& e, Context context, Uses& uses, unsigned depth = 0)
    {
        if (!e) return;
        if (e->kind == EK::SYMBOL) uses[e->symbol].push_back({&e, context, depth});
        bool call = e->kind == EK::CALL || e->kind == EK::METHOD_CALL;
        for (size_t i = 0; i < e->children.size(); ++i)
            collect(e->children[i], call && i ? Context::ARGUMENT : Context::OTHER, uses, depth + 1);
        for (auto& field : e->fields)
        {
            collect(field.key, Context::OTHER, uses, depth + 1);
            collect(field.value, Context::FIELD_VALUE, uses, depth + 1);
        }
    }
    Uses& of(ASTStatement& s)
    {
        auto [it, inserted] = statements.try_emplace(&s);
        if (inserted)
        {
            for (auto& e : s.lhs) if (e->kind != EK::SYMBOL) collect(e, Context::OTHER, it->second);
            for (auto& e : s.rhs) collect(e, Context::OTHER, it->second);
            collect(s.condition, Context::OTHER, it->second);
        }
        return it->second;
    }
};
struct Usage { std::vector<unsigned> reads, writes; };
Usage usage(const ASTContext& ast)
{
    Usage result{std::vector<unsigned>(ast.symbols.size()), std::vector<unsigned>(ast.symbols.size())};
    std::function<void(const ASTExpr&)> read;
    std::function<void(const ASTBlock&)> block;
    read = [&](const ASTExpr& e) {
        if (!e) return;
        if (e->kind == EK::SYMBOL) ++result.reads[e->symbol];
        for (auto& c : e->children) read(c);
        for (auto& f : e->fields) { read(f.key); read(f.value); }
        if (e->function) block(e->function->body);
    };
    block = [&](const ASTBlock& body) {
        for (const auto& s : body)
        {
            for (const auto& e : s.lhs)
                if (e->kind == EK::SYMBOL && s.kind != SK::SETLIST) ++result.writes[e->symbol]; else read(e);
            for (auto id : s.names) ++result.writes[id];
            for (const auto& e : s.rhs) read(e);
            read(s.condition); block(s.body); block(s.alternative);
        }
    };
    block(ast.entry->body); return result;
}
bool stable(const ASTExpr& e, const ASTContext& ast, const Usage& uses)
{
    if (!e) return true;
    if (e->kind == EK::LITERAL) return true;
    if (e->kind == EK::SYMBOL)
    {
        const auto& info = ast.symbols[e->symbol];
        return !info.loopVariable && uses.writes[e->symbol] <= (info.parameter ? 0u : 1u);
    }
    if (e->kind == EK::UNARY && e->unaryOp == UnaryOp::NOT) return stable(e->children[0], ast, uses);
    return false;
}
// These expressions neither execute user code nor snapshot a shared mutable
// binding. A closure's value captures have already been made explicit above.
bool passive(const ASTExpr& e, const ASTContext& ast)
{
    if (!e || e->kind == EK::LITERAL || e->kind == EK::VARARGS || e->kind == EK::FUNCTION) return true;
    if (e->kind == EK::SYMBOL) return !ast.symbols[e->symbol].captured;
    if (e->kind == EK::UNARY && e->unaryOp == UnaryOp::NOT) return passive(e->children[0], ast);
    return e->kind == EK::TABLE && e->fields.empty();
}
bool writesSymbol(const ASTStatement& s, ASTSymbolId id)
{
    for (const auto& lhs : s.lhs) if (lhs->kind == EK::SYMBOL && lhs->symbol == id) return true;
    if (std::find(s.names.begin(), s.names.end(), id) != s.names.end()) return true;
    for (const auto& child : s.body) if (writesSymbol(child, id)) return true;
    for (const auto& child : s.alternative) if (writesSymbol(child, id)) return true;
    return false;
}
bool canMovePast(const ASTStatement& s, const ASTExpr& value, const ASTContext& ast)
{
    // Calls cannot reassign an uncaptured local. A copy can cross unrelated
    // effects, but must stop at any direct or conditional write to its source.
    if (value->kind == EK::SYMBOL && !ast.symbols[value->symbol].captured)
        return !writesSymbol(s, value->symbol);
    if (s.kind != SK::ASSIGN) return false;
    for (const auto& lhs : s.lhs)
        if (lhs->kind != EK::SYMBOL || ast.symbols[lhs->symbol].captured || count(value, lhs->symbol)) return false;
    for (const auto& rhs : s.rhs) if (!passive(rhs, ast)) return false;
    return true;
}
bool firstUse(const ASTExpr& e, ASTSymbolId id, bool& barrier, bool conditional, const ASTContext& ast, const Usage& uses)
{
    if (!e) return false;
    if (e->kind == EK::SYMBOL && e->symbol == id) return !barrier && !conditional;
    for (size_t i = 0; i < e->children.size(); ++i)
    {
        // Luau compiles fast-call arguments before the fallback callee lookup.
        // Inspect that order so the lookup does not block folding its arguments.
        size_t child = e->kind == EK::CALL && e->argumentsBeforeCallee ? (i + 1) % e->children.size() : i;
        if (firstUse(e->children[child], id, barrier, conditional || (e->kind == EK::BINARY && child == 1 && (e->binaryOp == BinaryOp::AND || e->binaryOp == BinaryOp::OR)) ||
            (e->kind == EK::CONDITIONAL && child > 0), ast, uses)) return true;
    }
    for (auto& f : e->fields)
        if (firstUse(f.key, id, barrier, conditional, ast, uses) || firstUse(f.value, id, barrier, conditional, ast, uses)) return true;
    if (!stable(e, ast, uses) && !passive(e, ast)) barrier = true;
    return false;
}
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
            for (auto& child : e->children) if (firstUse(child, id, barrier, false, ast, uses)) return true;
        }
        else if (e->kind != EK::SYMBOL && e->kind != EK::GLOBAL && firstUse(e, id, barrier, false, ast, uses)) return true;
    for (auto& e : s.rhs) if (firstUse(e, id, barrier, false, ast, uses)) return true;
    return firstUse(s.condition, id, barrier, false, ast, uses);
}
// Doesn't descend into the substituted value: it can read `id` itself, as in
// folding `x = x + 1; x = f(x)` into `x = f(x + 1)`.
void substitute(ASTExpr& e, ASTSymbolId id, const ASTExpr& value)
{
    if (!e) return;
    if (e->kind == EK::SYMBOL && e->symbol == id) { e = value; return; }
    for (auto& child : e->children) substitute(child, id, value);
    for (auto& field : e->fields) { substitute(field.key, id, value); substitute(field.value, id, value); }
}
void substitute(ASTStatement& s, ASTSymbolId id, const ASTExpr& value)
{
    for (auto& e : s.lhs) if (e->kind != EK::SYMBOL) substitute(e, id, value);
    for (auto& e : s.rhs) substitute(e, id, value);
    substitute(s.condition, id, value);
}
bool functionValueUse(const ASTExpr& e, ASTSymbolId id)
{
    if (!e) return false;
    if (e->kind == EK::CALL || e->kind == EK::METHOD_CALL)
        for (size_t i = 1; i < e->children.size(); ++i)
            if (e->children[i]->kind == EK::SYMBOL && e->children[i]->symbol == id) return true;
    for (const auto& child : e->children) if (functionValueUse(child, id)) return true;
    for (const auto& field : e->fields)
    {
        if (field.value->kind == EK::SYMBOL && field.value->symbol == id) return true;
        if (functionValueUse(field.key, id) || functionValueUse(field.value, id)) return true;
    }
    return false;
}
bool functionValueUse(const ASTStatement& s, ASTSymbolId id)
{
    // Moving a closure into a loop condition would create a new function on
    // every iteration. Keep its original identity and capture lifetime.
    if (s.kind == SK::WHILE || s.kind == SK::REPEAT) return false;
    if (s.kind == SK::ASSIGN && s.lhs.size() == 1 && s.lhs[0]->kind == EK::INDEX && s.rhs.size() == 1 &&
        s.rhs[0]->kind == EK::SYMBOL && s.rhs[0]->symbol == id) return true;
    for (const auto& e : s.lhs) if (functionValueUse(e, id)) return true;
    for (const auto& e : s.rhs) if (functionValueUse(e, id)) return true;
    return functionValueUse(s.condition, id);
}
// Nested operands occupy registers until their parent evaluates, and Luau
// has 255. Folding a long chain of temporaries (`x = f(x)` repeated) into one
// expression would exceed that, so values this deep stay separate statements.
constexpr unsigned inlineDepthLimit = 48;
unsigned depth(const ASTExpr& e, unsigned limit = inlineDepthLimit + 1)
{
    if (!e || !limit) return 0;
    unsigned result = 0;
    for (const auto& child : e->children) result = std::max(result, depth(child, limit - 1));
    for (const auto& field : e->fields) result = std::max({result, depth(field.key, limit - 1), depth(field.value, limit - 1)});
    return result + 1;
}

bool inlineUse(ASTStatement& s, ASTSymbolId id, const ASTExpr& value, const ASTContext& ast, const Usage& uses, DirectUses* cache = nullptr)
{
    const unsigned valueDepth = depth(value);
    if (valueDepth > inlineDepthLimit) return false;
    if (s.kind == SK::CLASS && value->kind != EK::SYMBOL && value->kind != EK::GLOBAL) return false;
    if (cache)
    {
        auto& index = cache->of(s);
        auto found = index.find(id);
        if (found != index.end() && found->second.size() == 1)
        {
            auto use = found->second[0];
            // functionValueUse, answered from where the only use sits.
            bool functionValue = s.kind != SK::WHILE && s.kind != SK::REPEAT && (use.context != DirectUses::Context::OTHER ||
                (s.kind == SK::ASSIGN && s.lhs.size() == 1 && s.lhs[0]->kind == EK::INDEX && s.rhs.size() == 1 && use.slot == &s.rhs[0]));
            if (use.depth + valueDepth <= inlineDepthLimit && (value->kind == EK::FUNCTION ? functionValue : canInline(s, id, value, ast, uses)))
            {
                *use.slot = value;
                index.erase(found);
                DirectUses::collect(*use.slot, use.context, index, use.depth);
                return true;
            }
        }
    }
    else if (directUses(s, id) == 1 && (value->kind == EK::FUNCTION ? functionValueUse(s, id) : canInline(s, id, value, ast, uses)))
    {
        substitute(s, id, value); return true;
    }
    // Only immutable values can move into a branch or be evaluated repeatedly
    // in a loop. Calls and other observable evaluations stay on their path.
    if (stable(value, ast, uses))
    {
        for (auto& child : s.body) if (inlineUse(child, id, value, ast, uses)) return true;
        for (auto& child : s.alternative) if (inlineUse(child, id, value, ast, uses)) return true;
    }
    return false;
}

void removeStatements(ASTBlock& block, const std::vector<bool>& removed)
{
    size_t index = 0;
    std::erase_if(block, [&](const ASTStatement&) { return removed[index++]; });
}

bool passiveConstruction(const ASTExpr& e, const ASTContext& ast)
{
    if (!e || e->kind != EK::TABLE) return passive(e, ast);
    for (const auto& field : e->fields)
        if (!passiveConstruction(field.key, ast) || !passiveConstruction(field.value, ast)) return false;
    return true;
}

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
// is unobservable, so move it down to the SETLIST, which can then fold.
bool sinkTables(ASTBlock& block, const ASTContext& ast)
{
    bool changed = false;
    for (size_t i = block.size(); i-- > 0;)
    {
        const auto& init = block[i];
        if (init.kind != SK::ASSIGN || init.lhs.size() != 1 || init.lhs[0]->kind != EK::SYMBOL || init.rhs.size() != 1 ||
            init.rhs[0]->kind != EK::TABLE || ast.symbols[init.lhs[0]->symbol].captured || !passiveConstruction(init.rhs[0], ast)) continue;
        auto id = init.lhs[0]->symbol;
        size_t j = i + 1;
        while (j < block.size() && !references(block[j], id)) ++j;
        if (j == i + 1 || j == block.size() || block[j].kind != SK::SETLIST || block[j].lhs[0]->kind != EK::SYMBOL ||
            block[j].lhs[0]->symbol != id) continue;
        std::rotate(block.begin() + i, block.begin() + i + 1, block.begin() + j);
        changed = true;
    }
    return changed;
}

bool foldTables(ASTBlock& block, ASTContext& ast, const Usage& uses)
{
    bool changed = sinkTables(block, ast);
    std::vector<bool> removed(block.size());
    for (size_t i = 0; i < block.size(); ++i)
    {
        auto& init = block[i];
        if (init.kind != SK::ASSIGN || init.lhs.size() != 1 || init.lhs[0]->kind != EK::SYMBOL || init.rhs.size() != 1 || init.rhs[0]->kind != EK::TABLE) continue;
        auto id = init.lhs[0]->symbol;
        auto table = init.rhs[0];
        // A closure can only hold a binding defined once after this definition,
        // so until one is created, no user code can observe the new table.
        const bool fresh = uses.writes[id] == 1;
        if (ast.symbols[id].captured && !fresh && !passiveConstruction(table, ast)) continue;
        // Facts about the constructor's fields, maintained as fields are
        // appended. Only placeholder constants are ever removed, and those
        // contribute no dependencies, effects, or list entries.
        std::unordered_set<ASTSymbolId> dependencies;
        std::unordered_set<ASTLiteral> literalKeys; // May retain keys of removed fields.
        bool capturedDependency = false, fieldEffects = false;
        int64_t listLength = 0;
        auto literalKey = [](const ASTExpr& key) {
            auto number = literalValue<double>(key);
            return key->kind == EK::LITERAL && (!number || !std::isnan(*number));
        };
        auto record = [&](ASTExpr& e) {
            if (e->kind == EK::SYMBOL && dependencies.insert(e->symbol).second && ast.symbols[e->symbol].captured) capturedDependency = true;
        };
        auto track = [&](ASTTableField& field) {
            eachExpr(field.key, record, false); eachExpr(field.value, record, false);
            for (const auto& e : {field.key, field.value})
                if (e && e->kind != EK::LITERAL && e->kind != EK::SYMBOL) fieldEffects = true;
            if (!field.key) ++listLength;
            else if (literalKey(field.key)) literalKeys.insert(field.key->literal);
        };
        // Whether a constant key names a slot already filled by a list field.
        auto listSlot = [&](const ASTExpr& key) {
            auto slot = literalValue<double>(key);
            return slot && *slot >= 1 && *slot <= double(listLength) && std::trunc(*slot) == *slot;
        };
        for (auto& field : table->fields) track(field);
        for (size_t j = i + 1; j < block.size(); ++j)
        {
            // Only the final list field can expand to multiple values.
            if (!table->fields.empty() && !table->fields.back().key && table->fields.back().value->multret) break;
            auto& s = block[j];
            if (s.kind != SK::ASSIGN && s.kind != SK::SETLIST) break;
            bool writesTable = s.lhs.size() == 1 &&
                ((s.kind == SK::SETLIST && s.lhs[0]->kind == EK::SYMBOL && s.lhs[0]->symbol == id) ||
                 (s.kind == SK::ASSIGN && s.lhs[0]->kind == EK::INDEX && s.lhs[0]->children[0]->kind == EK::SYMBOL && s.lhs[0]->children[0]->symbol == id));
            if (ast.symbols[id].captured)
            {
                // Moving a shared binding is safe only while no user code can
                // observe it. A callback capturing the table also ends the region.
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
                if (!safe) break;
            }
            if (!writesTable)
            {
                bool conflict = directUses(s, id) != 0;
                for (const auto& lhs : s.lhs)
                    conflict |= lhs->kind != EK::SYMBOL || lhs->symbol == id || dependencies.count(lhs->symbol);
                // Creating an unrelated callback does not expose this table or
                // execute the callback.
                if (capturedDependency)
                    for (auto& rhs : s.rhs)
                        if (rhs->kind != EK::LITERAL && rhs->kind != EK::SYMBOL) conflict = true;
                if (fieldEffects)
                {
                    for (const auto& lhs : s.lhs)
                        if (lhs->kind == EK::SYMBOL && ast.symbols[lhs->symbol].captured) conflict = true;
                    for (const auto& rhs : s.rhs)
                        if (rhs->kind != EK::LITERAL && !(rhs->kind == EK::SYMBOL && !ast.symbols[rhs->symbol].captured)) conflict = true;
                }
                if (conflict) break;
                continue;
            }
            bool self = false;
            for (const auto& rhs : s.rhs) self |= count(rhs, id) != 0;
            if (s.lhs[0]->children.size() > 1) self |= count(s.lhs[0]->children[1], id) != 0;
            if (self) break;
            size_t appended = table->fields.size();
            if (s.kind == SK::SETLIST)
            {
                int64_t next = listLength + 1;
                if (!s.rhs.empty() && s.rhs.back()->multret && s.firstIndex != next) break;
                for (size_t k = 0; k < s.rhs.size(); ++k)
                {
                    int64_t index = s.firstIndex + int64_t(k);
                    table->fields.push_back({index == next ? nullptr : literal(double(index)), s.rhs[k]});
                    if (index == next) ++next;
                }
            }
            else
            {
                auto lhs = s.lhs[0];
                auto key = lhs->name.empty() ? lhs->children[1] : literal(lhs->name);
                if (listSlot(key)) break;
                // DUPTABLE templates may contain placeholder values. Discard
                // overwritten constants without retaining duplicate record keys.
                if (literalKey(key) && literalKeys.count(key->literal))
                    table->fields.erase(std::remove_if(table->fields.begin(), table->fields.end(), [&](const ASTTableField& field) {
                        return field.key && field.key->kind == EK::LITERAL && field.key->literal == key->literal && field.value->kind == EK::LITERAL;
                    }), table->fields.end());
                appended = table->fields.size();
                table->fields.push_back({key, s.rhs[0]});
            }
            for (size_t k = appended; k < table->fields.size(); ++k) track(table->fields[k]);
            // Place construction after the value computations, at the original
            // store. No table reference escapes across the moved allocation.
            block[j] = std::move(block[i]);
            removed[i] = true;
            i = j; changed = true;
        }
    }
    if (changed) removeStatements(block, removed);
    return changed;
}

bool equalLiteral(const ASTLiteral& a, const ASTLiteral& b)
{
    auto lhs = std::get_if<double>(&a), rhs = std::get_if<double>(&b);
    if (lhs && rhs)
        return (*lhs == *rhs && std::signbit(*lhs) == std::signbit(*rhs)) || (std::isnan(*lhs) && std::isnan(*rhs));
    return a == b;
}

bool equalExpr(const ASTExpr& a, const ASTExpr& b)
{
    if (!a || !b) return a == b;
    if (a->kind != b->kind || a->name != b->name || a->symbol != b->symbol || a->children.size() != b->children.size() ||
        a->multret != b->multret || a->tableCall != b->tableCall || a->argumentsBeforeCallee != b->argumentsBeforeCallee ||
        a->function || b->function || !a->fields.empty() || !b->fields.empty()) return false;
    if (a->kind == EK::LITERAL) return equalLiteral(a->literal, b->literal);
    if (a->kind == EK::UNARY && a->unaryOp != b->unaryOp) return false;
    if (a->kind == EK::BINARY && a->binaryOp != b->binaryOp) return false;
    for (size_t i = 0; i < a->children.size(); ++i) if (!equalExpr(a->children[i], b->children[i])) return false;
    return true;
}
bool booleanExpr(const ASTExpr& e)
{
    return (e->kind == EK::UNARY && e->unaryOp == UnaryOp::NOT) || literalValue<bool>(e) ||
        (e->kind == EK::BINARY && (e->binaryOp == BinaryOp::EQ || e->binaryOp == BinaryOp::NOT_EQ || e->binaryOp == BinaryOp::LT || e->binaryOp == BinaryOp::LE));
}
// Only truthiness is observed in conditions. Here a false-valued conditional
// can use and/or even when its operands themselves can be nil or non-booleans.
bool simplifyCondition(ASTExpr& e)
{
    if (!e) return false;
    bool changed = false;
    if (e->kind == EK::CONDITIONAL)
    {
        auto yes = e->children[1], no = e->children[2];
        auto falsy = [](const ASTExpr& value) {
            return booleanLiteral(value, false) || literalValue<std::monostate>(value);
        };
        if (falsy(no)) { e = binary(BinaryOp::AND, e->children[0], yes); changed = true; }
        else if (falsy(yes)) { e = binary(BinaryOp::AND, negate(e->children[0]), no); changed = true; }
        else if (booleanLiteral(yes, true))
        { e = binary(BinaryOp::OR, e->children[0], no); changed = true; }
        else if (booleanLiteral(no, true))
        { e = binary(BinaryOp::OR, negate(e->children[0]), yes); changed = true; }
    }
    if ((e->kind == EK::UNARY && e->unaryOp == UnaryOp::NOT) ||
        (e->kind == EK::BINARY && (e->binaryOp == BinaryOp::AND || e->binaryOp == BinaryOp::OR)))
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
        if (simplifyCondition(copy->children[index])) { node = copy; changed = true; }
    };
    if (e->kind == EK::CONDITIONAL || (e->kind == EK::UNARY && e->unaryOp == UnaryOp::NOT)) condition(e, 0);
    if (e->kind == EK::BINARY && (e->binaryOp == BinaryOp::AND || e->binaryOp == BinaryOp::OR))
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

bool hasContinue(const ASTBlock& block)
{
    for (const auto& s : block)
    {
        if (s.kind == SK::CONTINUE) return true;
        if ((s.kind == SK::IF || s.kind == SK::DO) && (hasContinue(s.body) || hasContinue(s.alternative))) return true;
    }
    return false;
}
bool guard(const ASTStatement& s, SK action)
{
    return s.kind == SK::IF && s.alternative.empty() && s.body.size() == 1 && s.body[0].kind == action;
}

// Short-circuit values compile to tests that also keep the value: for
// `r = t and b or c`, a flag holds `t and b`, then `if not flag then r = c end`.
// Rejoins such a pair (and literal-initialized variants) into one assignment.
bool joinShortCircuits(ASTBlock& block, const ASTContext& ast, const Usage& uses)
{
    auto isSymbol = [](const ASTExpr& e, ASTSymbolId id) { return e && e->kind == EK::SYMBOL && e->symbol == id; };
    auto isNot = [&](const ASTExpr& e, ASTSymbolId id) {
        return e && e->kind == EK::UNARY && e->unaryOp == UnaryOp::NOT && isSymbol(e->children[0], id);
    };
    auto single = [](const ASTStatement& s) {
        return s.kind == SK::ASSIGN && s.lhs.size() == 1 && s.lhs[0]->kind == EK::SYMBOL && s.rhs.size() == 1;
    };
    bool changed = false;
    std::vector<bool> removed(block.size());
    for (size_t i = 0; i + 1 < block.size(); ++i)
    {
        auto& first = block[i];
        auto& second = block[i + 1];
        if (second.kind != SK::IF || !second.alternative.empty() || second.body.size() != 1 || !single(second.body[0])) continue;
        const auto r = second.body[0].lhs[0]->symbol;
        const auto c = second.body[0].rhs[0];
        if (ast.symbols[r].captured || count(c, r)) continue;
        // `r = true; if p then r = c end` and `r = false; if p then r = c end`.
        if (single(first) && first.lhs[0]->symbol == r && literalValue<bool>(first.rhs[0]) && !count(second.condition, r))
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
        if (!single(assignValue) || !single(assignFlag) || !single(clearFlag) || assignValue.lhs[0]->symbol != r) continue;
        const auto f = assignFlag.lhs[0]->symbol;
        if (f == r || clearFlag.lhs[0]->symbol != f || !booleanLiteral(clearFlag.rhs[0], false)) continue;
        if (ast.symbols[f].captured || uses.reads[f] != 1 || uses.writes[f] != 2 || count(c, f)) continue;
        bool negatedFlag = isNot(assignFlag.rhs[0], r);
        if (!negatedFlag && !isSymbol(assignFlag.rhs[0], r)) continue;
        bool skipWhenSet = isNot(second.condition, f);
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
            value = isNot(t, r) ? binary(BinaryOp::OR, binary(BinaryOp::OR, symbol(r), b), c)
                                : expr(EK::CONDITIONAL, {}, {t, binary(BinaryOp::OR, b, c), symbol(r)});
        first = assign({symbol(r)}, {value});
        removed[i + 1] = true;
        changed = true;
        ++i;
    }
    removeStatements(block, removed);
    return changed;
}

bool optimizeBlock(ASTBlock& block, ASTContext& ast, const Usage& uses)
{
    bool changed = false;
    for (auto& s : block)
    {
        if (s.kind == SK::IF && s.body.size() == 1 && s.body[0].kind == SK::ASSIGN && s.body[0].lhs.size() == 1 && s.body[0].lhs[0]->kind == EK::SYMBOL && s.body[0].rhs.size() == 1)
        {
            auto lhs = s.body[0].lhs[0];
            auto yes = s.body[0].rhs[0];
            if (s.alternative.empty() && (equalExpr(s.condition, lhs) ||
                (s.condition->kind == EK::UNARY && s.condition->unaryOp == UnaryOp::NOT && equalExpr(s.condition->children[0], lhs))))
            {
                auto op = s.condition->kind == EK::UNARY ? BinaryOp::OR : BinaryOp::AND;
                s = assign({lhs}, {binary(op, lhs, yes)}); changed = true;
            }
            else if (s.alternative.size() == 1 && s.alternative[0].kind == SK::ASSIGN && s.alternative[0].lhs.size() == 1 &&
                equalExpr(lhs, s.alternative[0].lhs[0]) && s.alternative[0].rhs.size() == 1)
            {
                auto no = s.alternative[0].rhs[0];
                ASTExpr value;
                if (booleanLiteral(yes, false) && booleanLiteral(no, true)) value = negate(s.condition, false);
                else if (booleanLiteral(yes, true) && booleanLiteral(no, false))
                    value = booleanExpr(s.condition) ? s.condition : unary(UnaryOp::NOT, unary(UnaryOp::NOT, s.condition));
                else if (yes->kind == EK::BINARY && yes->binaryOp == BinaryOp::OR && equalExpr(yes->children[1], no))
                    value = binary(BinaryOp::OR, binary(BinaryOp::AND, s.condition, yes->children[0]), no);
                else value = expr(EK::CONDITIONAL, {}, {s.condition, yes, no});
                s = assign({lhs}, {value}); changed = true;
            }
        }
        changed |= optimizeBlock(s.body, ast, uses);
        changed |= optimizeBlock(s.alternative, ast, uses);
        auto nested = [&](ASTExpr& e) { if (e->function) changed |= optimizeBlock(e->function->body, ast, uses); };
        for (auto& e : s.lhs) eachExpr(e, nested, false);
        for (auto& e : s.rhs) eachExpr(e, nested, false);
        eachExpr(s.condition, nested, false);
    }
    changed |= foldTables(block, ast, uses);
    // Visit definitions from last to first. Once a later temporary moves into
    // its use, the one before it is adjacent to that use too, so a run of n
    // temporaries (a large table constructor) folds in one pass instead of n.
    std::vector<bool> removed(block.size());
    DirectUses direct;
    for (size_t i = block.size(); i-- > 0;)
    {
        auto& s = block[i];
        if (s.kind == SK::CLASS && s.lhs[0]->kind == EK::SYMBOL && i + 1 < block.size())
        {
            const auto& store = block[i + 1];
            if (store.kind == SK::ASSIGN && store.lhs.size() == 1 && store.lhs[0]->kind == EK::GLOBAL &&
                store.lhs[0]->name == s.classInfo->shape.name && store.rhs.size() == 1 &&
                equalExpr(store.rhs[0], s.lhs[0]) && uses.reads[s.lhs[0]->symbol] == 1)
            {
                s.lhs = store.lhs;
                removed[i + 1] = true; changed = true;
            }
        }
        if (s.kind != SK::ASSIGN || s.lhs.size() != 1 || s.lhs[0]->kind != EK::SYMBOL || s.rhs.size() != 1) continue;
        auto id = s.lhs[0]->symbol;
        if (s.rhs[0]->kind == EK::SYMBOL && s.rhs[0]->symbol == id)
        { removed[i] = true; changed = true; continue; }
        const auto& info = ast.symbols[id];
        if (info.captured || info.parameter || info.loopVariable || uses.writes[id] != 1) continue;
        if (info.kind == ASTSymbol::Kind::FUNCTION && s.rhs[0]->kind != EK::FUNCTION) continue;
        if (uses.reads[id] == 0 && (stable(s.rhs[0], ast, uses) || s.rhs[0]->kind == EK::VARARGS))
        { removed[i] = true; changed = true; continue; }
        if (uses.reads[id] == 0 && (s.rhs[0]->kind == EK::CALL || s.rhs[0]->kind == EK::METHOD_CALL))
        { s.kind = SK::EXPRESSION; s.lhs.clear(); changed = true; continue; }
        if (uses.reads[id] != 1) continue;
        for (size_t j = i + 1; j < block.size(); ++j)
        {
            if (removed[j]) continue; // Already moved into a later statement.
            if (inlineUse(block[j], id, s.rhs[0], ast, uses, &direct))
            {
                removed[i] = true; changed = true; break;
            }
            // Constructing a callback does not execute its body. Its value
            // captures are explicit snapshots, so it can move past effects
            // to its sole argument use in this same block.
            if (s.rhs[0]->kind != EK::FUNCTION && !stable(s.rhs[0], ast, uses) && !canMovePast(block[j], s.rhs[0], ast)) break;
        }
    }
    removeStatements(block, removed);
    // Merge iterator triplets back into their originating multiple-result call.
    removed.assign(block.size(), false);
    for (size_t i = 0; i + 1 < block.size(); ++i)
    {
        auto& a = block[i]; auto& b = block[i + 1];
        if (a.kind != SK::ASSIGN || a.lhs.size() != 3 || a.rhs.size() != 1 || b.kind != SK::GENERIC_FOR || b.rhs.size() != 3) continue;
        bool match = true;
        for (size_t j = 0; j < 3; ++j)
            match &= a.lhs[j]->kind == EK::SYMBOL && b.rhs[j]->kind == EK::SYMBOL && a.lhs[j]->symbol == b.rhs[j]->symbol && uses.reads[a.lhs[j]->symbol] == 1;
        if (match) { b.rhs = a.rhs; removed[i] = true; changed = true; }
    }
    removeStatements(block, removed);
    for (auto& s : block)
    {
        changed |= simplifyCondition(s.condition);
        if (s.kind == SK::ASSIGN || s.kind == SK::LOCAL || s.kind == SK::RETURN || s.kind == SK::EXPRESSION)
            for (auto& e : s.rhs) changed |= simplifyValue(e);
        if (s.kind == SK::WHILE && booleanLiteral(s.condition, true) && !s.body.empty())
        {
            auto& guard = s.body.front();
            if (guard.kind == SK::IF && guard.alternative.empty() && guard.body.size() == 1 && guard.body[0].kind == SK::BREAK)
            { s.condition = negate(guard.condition); s.body.erase(s.body.begin()); changed = true; }
        }
        if (s.kind == SK::IF && s.body.empty() && !s.alternative.empty())
        { s.condition = negate(s.condition); s.body = std::move(s.alternative); s.alternative.clear(); changed = true; }
        if (s.kind == SK::IF && s.alternative.empty() && s.body.size() == 1 && s.body[0].kind == SK::IF && s.body[0].alternative.empty())
        {
            auto inner = std::move(s.body[0]);
            s.condition = binary(BinaryOp::AND, s.condition, inner.condition); s.body = std::move(inner.body); changed = true;
        }
        if (s.kind == SK::GENERIC_FOR)
            while (s.rhs.size() > 1 && literalValue<std::monostate>(s.rhs.back()))
            { s.rhs.pop_back(); changed = true; }
        if (s.kind == SK::NUMERIC_FOR && s.rhs.size() == 3 && s.rhs.back()->kind == EK::LITERAL && s.rhs.back()->literal == ASTLiteral{1.0})
        { s.rhs.pop_back(); changed = true; }
        if ((s.kind == SK::WHILE || s.kind == SK::REPEAT || s.kind == SK::NUMERIC_FOR || s.kind == SK::GENERIC_FOR)
            && !s.body.empty() && s.body.back().kind == SK::CONTINUE)
        { s.body.pop_back(); changed = true; }
        if (s.kind == SK::WHILE && booleanLiteral(s.condition, true) && !s.body.empty() && guard(s.body.back(), SK::BREAK))
        {
            while (s.body.size() >= 2 && guard(s.body[s.body.size() - 2], SK::CONTINUE))
            {
                auto previous = std::move(s.body[s.body.size() - 2]);
                s.body.back().condition = binary(BinaryOp::AND, negate(previous.condition), s.body.back().condition);
                s.body.erase(s.body.end() - 2); changed = true;
            }
            if (!hasContinue(s.body))
            {
                s.kind = SK::REPEAT; s.condition = s.body.back().condition; s.body.pop_back(); changed = true;
            }
        }
    }
    changed |= joinShortCircuits(block, ast, uses);
    // Fold `x = a; x = f(x)` into `x = f(a)`. A merged statement is then
    // considered together with its own successor.
    removed.assign(block.size(), false);
    for (size_t i = 0; i + 1 < block.size(); ++i)
    {
        auto& a = block[i]; auto& b = block[i + 1];
        if (a.kind == SK::ASSIGN && b.kind == SK::ASSIGN && a.lhs.size() == 1 && b.lhs.size() == 1 &&
            a.lhs[0]->kind == EK::SYMBOL && equalExpr(a.lhs[0], b.lhs[0]) && a.rhs.size() == 1 && b.rhs.size() == 1 &&
            !ast.symbols[a.lhs[0]->symbol].captured && count(b.rhs[0], a.lhs[0]->symbol) == 1 && depth(a.rhs[0]) + depth(b.rhs[0]) <= inlineDepthLimit &&
            canInline(b, a.lhs[0]->symbol, a.rhs[0], ast, uses))
        {
            substitute(b, a.lhs[0]->symbol, a.rhs[0]); removed[i] = true; changed = true;
        }
    }
    removeStatements(block, removed);
    return changed;
}

// Find the smallest lexical scope containing every use/definition, including
// uses by nested closures. This avoids one giant declaration of VM registers.
// A SETLIST that still has an open last value (`{x, f()}` whose values needed
// statements) stores every value the call produces, like the VM.
void lowerOpenLists(ASTBlock& block, ASTContext& ast, uint32_t owner)
{
    for (auto& s : block)
    {
        lowerOpenLists(s.body, ast, owner);
        lowerOpenLists(s.alternative, ast, owner);
        auto nested = [&](ASTExpr& e) { if (e->function) lowerOpenLists(e->function->body, ast, e->function->id); };
        for (auto& e : s.lhs) eachExpr(e, nested, false);
        for (auto& e : s.rhs) eachExpr(e, nested, false);
        eachExpr(s.condition, nested, false);
        if (s.kind != SK::SETLIST || s.rhs.empty() || !s.rhs.back()->multret) continue;
        auto pack = ASTSymbolId(ast.symbols.size());
        ast.symbols.push_back({ASTSymbol::Kind::VARIABLE, owner});
        ast.symbols[pack].debugname = "values";
        auto library = [](const char* name) { return expr(EK::INDEX, name, {expr(EK::GLOBAL, "table")}); };
        auto packed = expr(EK::CALL, {}, {library("pack")});
        packed->children.insert(packed->children.end(), s.rhs.begin(), s.rhs.end());
        ASTStatement scope{SK::DO};
        scope.body.push_back(assign({symbol(pack)}, {packed}));
        ASTStatement move{SK::EXPRESSION};
        move.rhs = {expr(EK::CALL, {}, {library("move"), symbol(pack), literal(1.0), expr(EK::INDEX, "n", {symbol(pack)}),
            literal(double(s.firstIndex)), s.lhs[0]})};
        scope.body.push_back(std::move(move));
        s = std::move(scope);
    }
}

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
    eachExpr(e, [&](ASTExpr& value) { if (value->kind == EK::SYMBOL) out.push_back(value->symbol); });
}

void referencedSymbols(const ASTStatement& s, std::vector<ASTSymbolId>& out)
{
    for (const auto& e : s.lhs) referencedSymbols(e, out);
    for (const auto& e : s.rhs) referencedSymbols(e, out);
    referencedSymbols(s.condition, out);
    for (const auto& child : s.body) referencedSymbols(child, out);
    for (const auto& child : s.alternative) referencedSymbols(child, out);
}

// `trailing` is a repeat body's `until` condition, which sees the body's locals.
void limitLocals(ASTBlock& block, size_t inScope, const ASTExpr& trailing = nullptr)
{
    size_t total = inScope;
    for (const auto& s : block) total += declaredBy(s);
    if (total > localLimit && block.size() > 1)
    {
        const size_t n = block.size();
        std::unordered_map<ASTSymbolId, size_t> lastUse;
        auto declares = [&](size_t i) { return block[i].kind == SK::LOCAL || block[i].kind == SK::CLASS; };
        for (size_t i = 0; i < n; ++i)
            if (declares(i))
                for (const auto& lhs : block[i].lhs) if (lhs->kind == EK::SYMBOL) lastUse[lhs->symbol] = i;
        std::vector<ASTSymbolId> used;
        for (size_t i = 0; i < n; ++i)
        {
            used.clear();
            referencedSymbols(block[i], used);
            for (auto id : used) if (auto it = lastUse.find(id); it != lastUse.end()) it->second = std::max(it->second, i);
        }
        used.clear();
        referencedSymbols(trailing, used);
        for (auto id : used) if (auto it = lastUse.find(id); it != lastUse.end()) it->second = n;
        // extent[i]: the last statement that reads a local declared by statement i.
        std::vector<size_t> extent(n);
        for (size_t i = 0; i < n; ++i)
        {
            extent[i] = i;
            if (declares(i))
                for (const auto& lhs : block[i].lhs)
                    if (lhs->kind == EK::SYMBOL) extent[i] = std::max(extent[i], lastUse[lhs->symbol]);
        }
        // Declarations whose locals live longer than `window` statements stay
        // in this scope: a `local x = value` is split so that only `local x`
        // stays, and the assignment can join a run. The other statements form
        // the shortest runs that no local escapes, and runs are wrapped once
        // the scope is full. Narrower windows wrap more; the widest that fits wins.
        auto arrange = [&](size_t window, bool apply) {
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
                    else for (size_t j = i; j <= last; ++j) result.push_back(std::move(block[j]));
                }
                i = last + 1;
            }
            if (apply) block = std::move(result);
            return peak;
        };
        size_t window = n, best = n, bestPeak = SIZE_MAX;
        for (;; window /= 2)
        {
            size_t peak = arrange(window, false);
            if (peak < bestPeak) { bestPeak = peak; best = window; }
            if (peak <= localLimit || window == 0) break;
        }
        arrange(best, true);
    }
    size_t count = inScope;
    for (auto& s : block)
    {
        count += declaredBy(s);
        limitLocals(s.body, count + s.names.size(), s.kind == SK::REPEAT ? s.condition : nullptr);
        limitLocals(s.alternative, count);
    }
}

void declareFunction(ASTFunction& fn, ASTContext& ast)
{
    struct Scope { ASTBlock* block; int parent; size_t parentIndex; };
    struct Place { int scope; size_t index; };
    std::vector<Scope> scopes;
    std::map<ASTSymbolId, std::vector<Place>> places;
    std::unordered_set<ASTSymbolId> declared; // By an existing LOCAL statement.
    auto record = [&](ASTSymbolId id, int scope, size_t index) {
        if (ast.symbols[id].owner == fn.id && !ast.symbols[id].parameter && !ast.symbols[id].loopVariable)
            places[id].push_back({scope, index});
    };
    auto expression = [&](ASTExpr& e, int scope, size_t index) {
        eachExpr(e, [&](ASTExpr& value) { if (value->kind == EK::SYMBOL) record(value->symbol, scope, index); });
    };
    std::function<int(ASTBlock&, int, size_t)> scan = [&](ASTBlock& block, int parent, size_t parentIndex) {
        int scope = int(scopes.size()); scopes.push_back({&block, parent, parentIndex});
        for (size_t i = 0; i < block.size(); ++i)
        {
            auto& s = block[i];
            if (s.kind == SK::LOCAL)
                for (auto& e : s.lhs) if (e->kind == EK::SYMBOL) declared.insert(e->symbol);
            for (auto& e : s.lhs) expression(e, scope, i);
            for (auto& e : s.rhs) expression(e, scope, i);
            if (s.kind != SK::REPEAT) expression(s.condition, scope, i);
            int child = scan(s.body, scope, i);
            if (s.kind == SK::REPEAT) expression(s.condition, child, s.body.size());
            scan(s.alternative, scope, i);
        }
        return scope;
    };
    scan(fn.body, -1, 0);
    std::map<std::pair<int, size_t>, std::vector<ASTSymbolId>> declarations;
    for (const auto& [id, occurrences] : places)
    {
        if (declared.count(id)) continue;
        int scope = occurrences.front().scope;
        for (auto occurrence : occurrences)
        {
            std::set<int> ancestors;
            for (int s = occurrence.scope; s >= 0; s = scopes[s].parent) ancestors.insert(s);
            while (!ancestors.count(scope)) scope = scopes[scope].parent;
        }
        size_t first = scopes[scope].block->size();
        for (auto occurrence : occurrences)
        {
            while (occurrence.scope != scope)
            { occurrence.index = scopes[occurrence.scope].parentIndex; occurrence.scope = scopes[occurrence.scope].parent; }
            first = std::min(first, occurrence.index);
        }
        declarations[{scope, first}].push_back(id);
    }
    // Modify deeper scopes first; parent vector insertions invalidate child addresses.
    for (int scope = int(scopes.size()); scope-- > 0;)
    {
        auto& block = *scopes[scope].block;
        for (size_t index = block.size() + 1; index-- > 0;)
        {
            auto found = declarations.find({scope, index});
            if (found == declarations.end()) continue;
            const auto& ids = found->second;
            if (index < block.size() && block[index].kind == SK::CLASS && ids.size() == 1 &&
                block[index].lhs[0]->kind == EK::SYMBOL && block[index].lhs[0]->symbol == ids[0])
            {
                block[index].classInfo->declaration = true;
                continue;
            }
            bool local = index < block.size() && block[index].kind == SK::ASSIGN && block[index].lhs.size() == ids.size();
            if (local)
                for (auto& lhs : block[index].lhs)
                    local &= lhs->kind == EK::SYMBOL && std::find(ids.begin(), ids.end(), lhs->symbol) != ids.end();
            // A non-function initializer reading the new local needs a separate
            // declaration; Lua's local initializer otherwise resolves outer names.
            if (local)
                for (auto& rhs : block[index].rhs)
                    if (rhs->kind != EK::FUNCTION) for (auto id : ids) if (count(rhs, id)) local = false;
            if (local) block[index].kind = SK::LOCAL;
            else
            {
                ASTStatement declaration{SK::LOCAL};
                for (auto id : ids) declaration.lhs.push_back(symbol(id));
                block.insert(block.begin() + index, std::move(declaration));
            }
        }
    }
    eachBlock(fn.body, [&](ASTExpr& e) { if (e->function) declareFunction(*e->function, ast); }, false);
    if (!fn.body.empty() && fn.body.back().kind == SK::RETURN && fn.body.back().rhs.empty()) fn.body.pop_back();
    limitLocals(fn.body, fn.parameters.size());
}

// The operator of an assignment printable as `target op= value`. A compound
// assignment evaluates its target once and reads it before the value, which
// matches `target = target op value` exactly when evaluating the target has
// no effects: a local, a global, or a local table indexed by a constant/local.
struct BinaryOperator
{
    const char* text;
    int precedence;
    bool compound = false;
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
    for (const auto& child : e->children) if (containsFunction(child)) return true;
    for (const auto& field : e->fields) if (containsFunction(field.key) || containsFunction(field.value)) return true;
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
        if (c != '%') { pieces.back() += c; continue; }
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
    for (unsigned char c : value)
        switch (c)
        {
        case '`': out += "\\`"; break;
        case '{': out += "\\{"; break;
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
    return out;
}

struct Printer
{
    const ASTContext& ast;
    explicit Printer(const ASTContext& ast) : ast(ast), writes(usage(ast).writes)
    {
        reserveNames(ast.entry->body);
        for (ASTSymbolId id = 0; id < ast.symbols.size(); ++id)
            if (auto preferred = preferredName(id); !preferred.empty()) preferredNames.insert(safeName(std::move(preferred), id));
    }
    std::ostringstream out;
    std::vector<unsigned> writes;
    std::map<std::string, ASTSymbolId> classNames; // UINT32_MAX for names shared by several classes.
    std::map<ASTSymbolId, std::string> names;
    struct Value { ASTExpr expression; size_t index, count; };
    std::map<ASTSymbolId, Value> values;
    std::set<ASTSymbolId> numericIndices;
    std::unordered_set<std::string> preferredNames;
    std::unordered_set<std::string> globalNames{"getfenv"};
    // Local names visible at the current point. Lexical scopes restore it by
    // undoing their own declarations (`scopeLog`) rather than copying it.
    std::unordered_set<std::string> usedNames;
    std::vector<std::string> scopeLog;
    bool taken(const std::string& text) const { return usedNames.count(text) || globalNames.count(text) || classNames.count(text); }
    size_t openScope() const { return scopeLog.size(); }
    void closeScope(size_t mark)
    {
        for (; scopeLog.size() > mark; scopeLog.pop_back()) usedNames.erase(scopeLog.back());
    }
    uint32_t variables = 0, parameters = 0, tables = 0, numbers = 0;
    std::string stringName(const ASTExpr& e)
    {
        auto text = literalValue<std::string>(e);
        return text && identifier(*text) ? *text : std::string{};
    }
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
        if (e->kind == EK::BINARY && (e->binaryOp == BinaryOp::AND || e->binaryOp == BinaryOp::OR))
            return valueName(e->children[e->binaryOp == BinaryOp::AND ? 1 : 0], depth + 1);
        if (e->kind != EK::CALL && e->kind != EK::METHOD_CALL) return {};
        for (size_t i = e->children.size(); i-- > 1;)
            if (auto text = stringName(e->children[i]); !text.empty()) return text;
        if (e->kind == EK::CALL && e->children[0]->kind == EK::GLOBAL && e->children[0]->name == "require" && e->children.size() == 2)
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
    std::string safeName(std::string text, ASTSymbolId id)
    {
        while (globalNames.count(text) || (classNames.count(text) &&
            classNames.at(text) != id)) text.insert(text.begin(), '_');
        return text;
    }
    void reserveNames(const ASTExpr& e)
    {
        if (!e) return;
        if (e->kind == EK::GLOBAL) globalNames.insert(e->name);
        for (const auto& child : e->children) reserveNames(child);
        for (const auto& field : e->fields) { reserveNames(field.key); reserveNames(field.value); }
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
            reserveNames(s.condition); reserveNames(s.body); reserveNames(s.alternative);
        }
    }
    void indent(unsigned depth) { out << std::string(depth * 4, ' '); }
    const std::string& name(ASTSymbolId id, bool declaration = false)
    {
        auto it = names.find(id);
        if (it != names.end()) return it->second;
        if (!declaration) throw std::runtime_error("AST printer: symbol used before its declaration");
        const auto& info = ast.symbols.at(id);
        std::string text = preferredName(id);
        if (!text.empty())
        {
            std::string base = safeName(std::move(text), id);
            text = base;
            std::string separator = base.back() >= '0' && base.back() <= '9' ? "_" : "";
            for (unsigned suffix = 2; usedNames.count(text) || globalNames.count(text) || (text != base && (preferredNames.count(text) || classNames.count(text))); ++suffix)
                text = base + separator + std::to_string(suffix);
        }
        else if (numericIndices.count(id))
        {
            for (char c : std::string_view("ijklmnopqrstuvwxyz"))
                if (std::string candidate(1, c); !taken(candidate) && !preferredNames.count(candidate))
                { text = candidate; break; }
        }
        if (text.empty())
        {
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
        }
        usedNames.insert(text);
        scopeLog.push_back(text);
        return names.emplace(id, std::move(text)).first->second;
    }
    int precedence(const ASTExpr& e)
    {
        if (e->kind == EK::CONDITIONAL) return 0;
        if (e->kind == EK::UNARY || negativeLiteral(e)) return 7;
        return e->kind == EK::BINARY ? binaryOperator(e->binaryOp).precedence : 10;
    }
    void prefix(const ASTExpr& e, unsigned depth)
    {
        bool parens = (e->kind != EK::SYMBOL && e->kind != EK::GLOBAL && e->kind != EK::INDEX && e->kind != EK::CALL && e->kind != EK::METHOD_CALL) ||
            interpolation(e);
        if (parens) out << '(';
        expression(e, depth);
        if (parens) out << ')';
    }
    bool startsWithParen(const ASTExpr& e)
    {
        if (e->kind == EK::CALL || e->kind == EK::METHOD_CALL || e->kind == EK::INDEX)
        {
            auto& base = e->children[0];
            return (base->kind != EK::SYMBOL && base->kind != EK::GLOBAL && base->kind != EK::INDEX && base->kind != EK::CALL && base->kind != EK::METHOD_CALL) || startsWithParen(base);
        }
        return false;
    }
    void list(const std::vector<ASTExpr>& values, unsigned depth, bool expands = true, size_t start = 0)
    {
        for (size_t i = start; i < values.size(); ++i)
        {
            if (i != start) out << ", ";
            auto& e = values[i];
            bool single = expands && i + 1 == values.size() && !e->multret && (e->kind == EK::CALL || e->kind == EK::METHOD_CALL || e->kind == EK::VARARGS) && !interpolation(e);
            if (single) out << '(';
            expression(e, depth);
            if (single) out << ')';
        }
    }
    void parameterList(const ASTFunction& fn)
    {
        out << '(';
        for (size_t i = 0; i < fn.parameters.size(); ++i) out << (i ? ", " : "") << name(fn.parameters[i], true);
        if (fn.isVararg) out << (fn.parameters.empty() ? "..." : ", ...");
        out << ')';
    }
    std::vector<ASTPrintedFunction>* printed = nullptr;
    // Says why a function is a state machine (one line; reasons have no newlines).
    void note(const ASTFunction& fn, unsigned depth)
    {
        if (fn.recovery != ASTFunction::Recovery::STATE_MACHINE) return;
        std::string_view reason = fn.recoveryNote;
        if (reason.starts_with("AST: ")) reason.remove_prefix(5);
        indent(depth);
        out << "-- uranium: control flow recovered as a state machine (" << reason << ")\n";
    }
    void functionBody(const ASTFunction& fn, unsigned depth)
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
                if (auto it = names.find(e->symbol); it != names.end()) usedNames.insert(it->second);
            for (const auto& child : e->children) captures(child);
            for (const auto& field : e->fields) { captures(field.key); captures(field.value); }
            if (e->function) scan(e->function->body);
        };
        scan = [&](const ASTBlock& body) {
            for (const auto& s : body)
            {
                for (const auto& e : s.lhs) captures(e);
                for (const auto& e : s.rhs) captures(e);
                captures(s.condition); scan(s.body); scan(s.alternative);
            }
        };
        scan(fn.body);
        parameterList(fn); out << '\n';
        note(fn, depth + 1);
        block(fn.body, depth + 1); indent(depth); out << "end";
        usedNames = std::move(outer);
        scopeLog = std::move(outerLog);
        if (printed) printed->push_back({fn.proto, begin, size_t(out.tellp())});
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
            out << (e->unaryOp == UnaryOp::NOT ? "not " : e->unaryOp == UnaryOp::NEGATE ? "-" : "#");
            // Avoid emitting -- (a comment) for nested negation.
            if (e->unaryOp == UnaryOp::NEGATE && ((e->children[0]->kind == EK::UNARY && e->children[0]->unaryOp == UnaryOp::NEGATE) ||
                negativeLiteral(e->children[0])))
            { out << '('; expression(e->children[0], depth); out << ')'; }
            else expression(e->children[0], depth, p);
            break;
        case EK::BINARY:
        {
            const auto& op = binaryOperator(e->binaryOp);
            bool right = op.rightAssociative;
            expression(e->children[0], depth, p + (right ? 1 : 0));
            out << ' ' << op.text << ' ';
            expression(e->children[1], depth, p + (right ? 0 : 1)); break;
        }
        case EK::INDEX:
            prefix(e->children[0], depth);
            if (!e->name.empty()) out << '.' << e->name;
            else { out << '['; expression(e->children[1], depth); out << ']'; }
            break;
        case EK::CALL: case EK::METHOD_CALL:
            if (auto pieces = interpolation(e)) interpolated(*e, *pieces, depth);
            else call(*e, depth);
            break;
        case EK::VARARGS: out << "..."; break;
        case EK::CONDITIONAL:
            out << "if "; expression(e->children[0], depth, 1); out << " then "; expression(e->children[1], depth);
            out << " else "; expression(e->children[2], depth); break;
        case EK::FUNCTION:
            if (e->function->native) out << "@native ";
            out << "function"; functionBody(*e->function, depth); break;
        case EK::TABLE:
        {
            bool multiline = e->fields.size() > 3 || std::any_of(e->fields.begin(), e->fields.end(), [](const ASTTableField& field) {
                return field.value->kind == EK::FUNCTION || (field.value->kind == EK::TABLE && !field.value->fields.empty());
            });
            unsigned fieldDepth = depth + (multiline ? 1 : 0);
            out << '{';
            if (multiline) out << '\n';
            for (size_t i = 0; i < e->fields.size(); ++i)
            {
                if (multiline) indent(fieldDepth);
                else if (i) out << ", ";
                const auto& field = e->fields[i];
                if (field.key)
                {
                    if (auto key = literalValue<std::string>(field.key); key && identifier(*key)) out << *key;
                    else { out << '['; expression(field.key, fieldDepth); out << ']'; }
                    out << " = ";
                }
                bool single = !field.key && i + 1 == e->fields.size() && !field.value->multret &&
                    (field.value->kind == EK::CALL || field.value->kind == EK::METHOD_CALL || field.value->kind == EK::VARARGS) &&
                    !interpolation(field.value);
                if (single) out << '(';
                expression(field.value, fieldDepth);
                if (single) out << ')';
                if (multiline) out << ",\n";
            }
            if (multiline) indent(depth);
            out << '}'; break;
        }
        }
        if (parens) out << ')';
    }
    void call(const ASTExpression& e, unsigned depth)
    {
        prefix(e.children[0], depth);
        if (e.kind == EK::METHOD_CALL) out << ':' << e.name;
        if (e.tableCall && e.children.size() == 2 && e.children[1]->kind == EK::TABLE)
        { out << ' '; expression(e.children[1], depth); }
        else { out << '('; list(e.children, depth, true, 1); out << ')'; }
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
    void branch(const ASTStatement& s, unsigned depth, bool elseif = false)
    {
        out << (elseif ? "elseif " : "if "); expression(s.condition, depth); out << " then\n";
        auto scope = openScope();
        block(s.body, depth + 1);
        closeScope(scope);
        if (s.alternative.size() == 1 && s.alternative[0].kind == SK::IF)
        { indent(depth); branch(s.alternative[0], depth, true); return; }
        if (!s.alternative.empty()) { indent(depth); out << "else\n"; block(s.alternative, depth + 1); closeScope(scope); }
        indent(depth); out << "end\n";
    }
    void classStatement(const ASTStatement& s, unsigned depth)
    {
        const auto& cls = *s.classInfo;
        const auto& shape = cls.shape;
        const auto& lhs = s.lhs[0];
        bool local = lhs->kind == EK::SYMBOL;
        bool alias = local && name(lhs->symbol, cls.declaration) != shape.name;
        if (alias)
        {
            if (cls.declaration) { out << "local " << name(lhs->symbol) << '\n'; indent(depth); }
            out << "do\n";
            indent(++depth);
            out << "const ";
        }
        else if (cls.declaration) out << (writes[lhs->symbol] == 1 ? "const " : "local ");
        if (shape.open) out << "open ";
        out << "class " << shape.name;
        if (s.condition) { out << " extends "; expression(s.condition, depth); }
        out << '\n';
        for (const auto& field : shape.publicFields) { indent(depth + 1); out << "public " << field << '\n'; }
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
        indent(depth); out << "end\n";
        if (alias)
        {
            indent(depth); out << name(lhs->symbol) << " = " << shape.name << '\n';
            indent(depth - 1); out << "end\n";
        }
    }
    void block(const ASTBlock& body, unsigned depth)
    {
        bool first = true, previousFunction = false;
        for (const auto& s : body)
        {
            bool function = s.kind == SK::LOCAL && s.lhs.size() == 1 && s.rhs.size() == 1 && s.rhs[0]->kind == EK::FUNCTION;
            if (!first && (function || previousFunction)) out << '\n';
            // `a = b` followed by `(f)()` would parse as `a = b(f)()`. A block's
            // first statement needs no separator (and `;` alone isn't one).
            bool separate = !first;
            first = false; previousFunction = function;
            indent(depth);
            switch (s.kind)
            {
            case SK::CLASS: classStatement(s, depth); break;
            case SK::LOCAL: case SK::ASSIGN:
            {
                const bool constant = s.kind == SK::LOCAL && !s.rhs.empty() &&
                    std::all_of(s.lhs.begin(), s.lhs.end(), [&](const ASTExpr& lhs) { return writes[lhs->symbol] == 1; });
                if (s.kind == SK::LOCAL)
                    for (auto& lhs : s.lhs) name(lhs->symbol, true);
                if (s.kind == SK::LOCAL && s.lhs.size() == 1 && s.rhs.size() == 1 && s.rhs[0]->kind == EK::FUNCTION)
                {
                    if (s.rhs[0]->function->native) out << "@native ";
                    out << (constant ? "const function " : "local function ") << name(s.lhs[0]->symbol);
                    functionBody(*s.rhs[0]->function, depth); out << '\n'; break;
                }
                if (s.kind == SK::LOCAL) out << (constant ? "const " : "local ");
                else if (separate && !s.lhs.empty() && startsWithParen(s.lhs[0])) out << ';';
                if (auto op = compoundOperator(s))
                {
                    expression(s.lhs[0], depth);
                    out << ' ' << op << "= ";
                    expression(s.rhs[0]->children[1], depth);
                    out << '\n'; break;
                }
                list(s.lhs, depth, false);
                if (!s.rhs.empty()) { out << " = "; list(s.rhs, depth, s.lhs.size() > s.rhs.size()); }
                out << '\n'; break;
            }
            case SK::EXPRESSION:
                if (separate && !s.rhs.empty() && startsWithParen(s.rhs[0])) out << ';';
                // Only a call can be a statement, even when it reads like a value.
                if (s.rhs.size() == 1 && (s.rhs[0]->kind == EK::CALL || s.rhs[0]->kind == EK::METHOD_CALL)) call(*s.rhs[0], depth);
                else list(s.rhs, depth, false);
                out << '\n'; break;
            case SK::RETURN:
                out << "return"; if (!s.rhs.empty()) { out << ' '; list(s.rhs, depth); } out << '\n'; break;
            case SK::IF: branch(s, depth); break;
            case SK::WHILE:
            {
                auto scope = openScope();
                out << "while "; expression(s.condition, depth); out << " do\n";
                block(s.body, depth + 1); indent(depth); out << "end\n";
                closeScope(scope); break;
            }
            case SK::REPEAT:
            {
                auto scope = openScope();
                out << "repeat\n"; block(s.body, depth + 1); indent(depth); out << "until "; expression(s.condition, depth); out << '\n';
                closeScope(scope); break;
            }
            case SK::NUMERIC_FOR: case SK::GENERIC_FOR:
            {
                auto scope = openScope();
                out << "for ";
                for (size_t i = 0; i < s.names.size(); ++i) out << (i ? ", " : "") << name(s.names[i], true);
                out << (s.kind == SK::NUMERIC_FOR ? " = " : " in "); list(s.rhs, depth, s.kind == SK::GENERIC_FOR); out << " do\n";
                block(s.body, depth + 1); indent(depth); out << "end\n";
                closeScope(scope); break;
            }
            case SK::DO:
            {
                auto scope = openScope();
                out << "do\n"; block(s.body, depth + 1); indent(depth); out << "end\n";
                closeScope(scope); break;
            }
            case SK::BREAK: out << "break\n"; break;
            case SK::CONTINUE: out << "continue\n"; break;
            case SK::SETLIST:
                for (size_t i = 0; i < s.rhs.size(); ++i)
                {
                    if (s.rhs[i]->multret) throw std::runtime_error("AST: open SETLIST could not be reconstructed as a table constructor");
                    if (i) indent(depth);
                    expression(s.lhs[0], depth); out << '[' << s.firstIndex + int64_t(i) << "] = "; expression(s.rhs[i], depth); out << '\n';
                }
                break;
            }
        }
    }
};
} // namespace

ASTContext buildAST(const SSAContext& ssa, const ASTOptions& options)
{
    if (ssa.functions.empty()) throw std::runtime_error("AST: missing entry function");
    if (ssa.cfg.ir.functions[0].upvalueCount) throw std::runtime_error("AST: entry chunk has unbound upvalues");
    Builder builder{ssa, options};
    builder.ast.nativeModule = ssa.cfg.ir.nativeModule;
    builder.ast.entry = builder.build(0, {});
    while (optimizeBlock(builder.ast.entry->body, builder.ast, usage(builder.ast))) {}
    lowerOpenLists(builder.ast.entry->body, builder.ast, builder.ast.entry->id);
    declareFunction(*builder.ast.entry, builder.ast);
    return std::move(builder.ast);
}

std::string printAST(const ASTContext& ast, std::vector<ASTPrintedFunction>* functions)
{
    if (!ast.entry) throw std::runtime_error("AST: missing entry function");
    Printer printer{ast};
    printer.printed = functions;
    if (ast.nativeModule) printer.out << "--!native\n";
    printer.note(*ast.entry, 0);
    for (auto id : ast.entry->parameters) printer.name(id, true);
    printer.block(ast.entry->body, 0);
    auto text = printer.out.str();
    if (functions) functions->push_back({ast.entry->proto, 0, text.size()});
    return text;
}
