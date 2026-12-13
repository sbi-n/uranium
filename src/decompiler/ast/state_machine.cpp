// REGISTERS mode: the fallback for control flow that can't be structured.
// Every VM register is a variable, and the blocks are the states of a
// dispatch loop:
//
//     local r0, r1, ..., state
//     state = 0
//     while true do
//         if state == 0 then ... state = 2 end
//         if state == 1 then ... end
//         ...
//     end
//
// It mirrors the VM directly, so it applies to any compiler-produced function.

#include "builder.h"

#include <stdexcept>

namespace ast_detail
{
namespace
{
// Dispatch states of a `for` loop emulation, besides block numbers.
constexpr double notStarted = -1;    // No iteration has started.
constexpr double nextIteration = -2; // The latch was reached: run the loop's own step.
} // namespace

void FunctionBuilder::initializeRegisters()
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

// The register's value: its slot, or the value in its cell.
ASTExpr FunctionBuilder::registerValue(uint16_t reg)
{
    auto slot = registerSlot(reg);
    return cellRegisters[reg] ? expr(EK::INDEX, {}, {slot, literal(1.0)}) : slot;
}

ASTExpr FunctionBuilder::stateIs(double value) const
{
    return binary(BinaryOp::EQ, symbol(stateSymbol), literal(value));
}

void FunctionBuilder::setState(ASTBlock& out, double value) const
{
    out.push_back(assign({symbol(stateSymbol)}, {literal(value)}));
}

// Numeric and generic loops stay `for` statements: their bodies, the blocks
// between the prep and the latch, are entered only through the prep. Others
// are emulated (numeric) or rejected (generic) by `stateTransfer`.
void FunctionBuilder::findForRegions()
{
    const auto n = exitBlock();
    auto jumpsTo = [&](uint32_t from, uint32_t to) {
        for (uint32_t steps = 0; from != to && steps < n; ++steps)
        {
            if (!isEmptyJump(from)) return false;
            from = terminator(from).successor(0).ref;
        }
        return from == to;
    };
    for (uint32_t p = 0; p < n; ++p)
    {
        if (!cfg.blocks[p].reachable) continue;
        const auto& term = terminator(p);
        if (term.op != IROp::FORNPREP && term.op != IROp::FORGPREP) continue;
        auto base = registerIndex(term.operands[0]);
        ForRegion loop{term.op == IROp::FORNPREP, p, n, 0, 0, 0, 0};
        if (loop.numeric)
        {
            loop.latch = numericLatch(p, base);
            if (loop.latch == n) continue;
            const auto& end = terminator(loop.latch);
            loop.first = term.successor(1).ref;
            loop.prepExit = term.successor(0).ref;
            loop.back = end.successor(0).ref;
            loop.latchExit = end.successor(1).ref;
            if (jumpsTo(loop.first, loop.back)) loop.first = loop.back;
        }
        else
        {
            loop.latch = term.successor(0).ref;
            const auto& end = terminator(loop.latch);
            if (end.op != IROp::FORGLOOP || registerIndex(end.operands[0]) != base) continue;
            loop.first = loop.back = end.successor(0).ref;
            loop.prepExit = loop.latchExit = end.successor(1).ref;
        }
        // An iteration may start outside the body: `for k in t do break end`
        // threads the back edge straight to the loop's exit.
        auto inside = [&](uint32_t node) { return node > p && node <= loop.latch; };
        const uint32_t entry = term.successor(loop.numeric ? 1 : 0).ref;
        bool valid = !inside(loop.prepExit) && !inside(loop.latchExit);
        for (uint32_t node = p + 1; valid && node <= loop.latch; ++node)
            if (cfg.blocks[node].reachable)
                for (auto pred : cfg.blocks[node].predecessors)
                    if (cfg.blocks[pred].reachable && !inside(pred) && !(pred == p && node == entry)) valid = false;
        if (valid) forRegions.emplace(p, loop);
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
        entry.condition = stateIs(b);
        instructions(entry.body, b);
        if (auto found = forRegions.find(b); found != forRegions.end())
        {
            forStatement(entry.body, found->second);
            b = found->second.latch;
        }
        else stateTransfer(entry.body, b, loop);
        out.push_back(std::move(entry));
    }
    return out;
}

// A `for` statement whose body is its own dispatch loop over the body's states.
void FunctionBuilder::forStatement(ASTBlock& out, const ForRegion& loop)
{
    const auto& term = terminator(loop.prep);
    const auto base = registerIndex(term.operands[0]);
    // Any state other than notStarted or nextIteration leaving the body is a
    // target outside the loop.
    setState(out, notStarted);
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
        const auto& end = terminator(loop.latch);
        for (int64_t v = 0; v < std::get<IRImmediate>(end.operands[1]).value; ++v)
            registers.push_back(registerValue(uint16_t(base + 3 + v)));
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
        start.condition = stateIs(notStarted);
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
    escape.condition = binary(BinaryOp::NOT_EQ, symbol(stateSymbol), literal(nextIteration));
    escape.body.push_back(ASTStatement{SK::BREAK});
    statement.body.push_back(std::move(escape));
    out.push_back(std::move(statement));
    ASTStatement after{SK::IF};
    if (loop.prepExit == loop.latchExit)
    {
        after.condition = binary(BinaryOp::OR, stateIs(notStarted), stateIs(nextIteration));
        setState(after.body, loop.latchExit);
    }
    else
    {
        after.condition = stateIs(notStarted);
        setState(after.body, loop.prepExit);
        ASTStatement ran{SK::IF};
        ran.condition = stateIs(nextIteration);
        setState(ran.body, loop.latchExit);
        after.alternative.push_back(std::move(ran));
    }
    out.push_back(std::move(after));
}

// Emits the effect of block `b`'s terminator on the dispatch state.
void FunctionBuilder::stateTransfer(ASTBlock& out, uint32_t b, const ForRegion* loop)
{
    const auto& term = terminator(b);
    auto branch = [&](ASTExpr test, uint32_t taken, uint32_t fallthrough) {
        ASTStatement s{SK::IF};
        s.condition = std::move(test);
        setState(s.body, taken);
        setState(s.alternative, fallthrough);
        out.push_back(std::move(s));
    };
    auto numericTest = [&](uint16_t base) {
        // The VM's test: step > 0 ? index <= limit : limit <= index.
        auto positive = [&] { return binary(BinaryOp::LT, literal(0.0), registerValue(uint16_t(base + 1))); };
        return binary(BinaryOp::OR,
            binary(BinaryOp::AND, positive(), binary(BinaryOp::LE, registerValue(uint16_t(base + 2)), registerValue(base))),
            binary(BinaryOp::AND, unary(UnaryOp::NOT, positive()),
                binary(BinaryOp::LE, registerValue(base), registerValue(uint16_t(base + 2)))));
    };
    switch (term.op)
    {
    case IROp::RETURN:
    {
        ASTStatement s{SK::RETURN};
        s.rhs = range(std::get<IRRegisterRange>(term.operands[0]), b, terminatorIndex(b));
        out.push_back(std::move(s));
        return;
    }
    case IROp::JUMP: setState(out, term.successor(0).ref); return;
    case IROp::BRANCH:
        if (term.successor(0).ref == term.successor(1).ref)
        {
            // The comparison can still run a metamethod.
            ASTStatement test{SK::IF};
            test.condition = condition(b);
            out.push_back(std::move(test));
            setState(out, term.successor(0).ref);
        }
        else branch(condition(b), term.successor(0).ref, term.successor(1).ref);
        return;
    case IROp::FORNLOOP: case IROp::FORGLOOP:
    {
        auto base = registerIndex(term.operands[0]);
        if (loop && loop->latch == b && loop->numeric == (term.op == IROp::FORNLOOP))
        {
            setState(out, nextIteration);
            out.push_back(ASTStatement{SK::BREAK});
            return;
        }
        if (term.op == IROp::FORGLOOP) fail(b, "generic loop latch outside its loop");
        // index += step
        out.push_back(assign({registerValue(uint16_t(base + 2))},
            {binary(BinaryOp::ADD, registerValue(uint16_t(base + 2)), registerValue(uint16_t(base + 1)))}));
        branch(numericTest(base), term.successor(0).ref, term.successor(1).ref);
        return;
    }
    case IROp::FORNPREP:
        branch(numericTest(registerIndex(term.operands[0])), term.successor(1).ref, term.successor(0).ref);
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
    loop.body = states(0, exitBlock() - 1, nullptr);
    // Every variable keeps its value across dispatch passes, so all are
    // declared up front rather than in the states that use them.
    ASTBlock prologue;
    for (size_t p = 0; p < ir.parameters.size(); ++p)
    {
        auto reg = ir.parameters[p].reg.index;
        auto id = function->parameters[p];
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
    setState(function->body, 0);
    function->body.push_back(std::move(loop));
}
} // namespace ast_detail
