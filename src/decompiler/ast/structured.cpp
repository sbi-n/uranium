// STRUCTURED mode: recovers `if`, `while`, `repeat` and `for` statements, and
// short-circuit conditions, from the control-flow graph.
//
// region() emits blocks from `start` until it reaches `stop` (or the code
// ends: return, break, continue). Each construct it emits says where the
// region continues. `active` is the innermost loop being emitted.

#include "builder.h"

#include <algorithm>

namespace ast_detail
{
namespace
{
bool contains(const CFGLoop& loop, uint32_t node)
{
    return std::binary_search(loop.blocks.begin(), loop.blocks.end(), node);
}

// While a region emits a block a second time (a shared tail), the copy's
// temporaries live in their own scope (FunctionBuilder::copies) until the
// region ends.
struct CopyScope
{
    std::vector<std::unordered_map<SSAValueId, ASTSymbolId>>& copies;
    bool open = false;
    void begin()
    {
        if (open) return;
        copies.emplace_back();
        open = true;
    }
    ~CopyScope()
    {
        if (open) copies.pop_back();
    }
};
} // namespace

void FunctionBuilder::region(ASTBlock& out, uint32_t start, uint32_t stop, const Loop* active)
{
    const uint32_t exit = exitBlock();
    CopyScope copy{copies};
    for (uint32_t b = start; b != stop && b != exit;)
    {
        if (active && b == active->exit)
        {
            out.push_back(ASTStatement{SK::BREAK});
            return;
        }
        const bool loopEpilogue = active && active->forLoop && b == active->latch;
        if (visited[b] && !loopEpilogue)
        {
            if (active && (b == active->continuation || b == active->header))
            {
                out.push_back(ASTStatement{SK::CONTINUE});
                return;
            }
            checkDuplicable(b, active);
            copy.begin();
        }
        Next next;
        const auto op = terminator(b).op;
        if (const CFGLoop* natural = naturalLoopAt(b, active)) next = naturalLoop(out, b, *natural, stop, active);
        // FOR*PREP retains the exact evaluation order of the initial expressions.
        else if (op == IROp::FORNPREP || op == IROp::FORGPREP) next = forLoop(out, b, stop, active);
        else next = emitBlock(out, b, stop, active);
        if (!next) return;
        b = *next;
    }
}

// A block shared by several paths (for example the tail of `a and b or c`) is
// emitted once per path: each execution still runs exactly one copy.
// Re-entering an enclosing loop's own header, latch or exit is a multi-level
// transfer, which can't be. A loop header is only reached again through its
// back edge, and a loop's emission relies on its body not being emitted yet.
void FunctionBuilder::checkDuplicable(uint32_t b, const Loop* active) const
{
    auto op = terminator(b).op;
    if (loopAt[b] >= 0) fail(b, "control flow re-enters an emitted loop header");
    if (op == IROp::FORNPREP || op == IROp::FORGPREP) fail(b, "control flow re-enters an emitted for loop");
    for (auto loop = active; loop; loop = loop->parent)
        if (b == loop->header || b == loop->continuation || b == loop->exit || b == loop->latch)
            fail(b, "control flow transfers to an enclosing loop's header, latch or exit");
}

// The natural loop headed by `b`, unless it is the loop being emitted. A
// natural loop whose header is also a FOR*PREP (`repeat for ... end until c`)
// is emitted first; its body then reaches the prep with the loop active.
const CFGLoop* FunctionBuilder::naturalLoopAt(uint32_t b, const Loop* active) const
{
    if (loopAt[b] < 0) return nullptr;
    if (active && (active->header == b || (active->forLoop && active->latch == b))) return nullptr;
    return &cfg.loops[loopAt[b]];
}

FunctionBuilder::Next FunctionBuilder::emitBlock(ASTBlock& out, uint32_t b, uint32_t stop, const Loop* active)
{
    visited[b] = true;
    // The `until` test's loads are folded into the condition.
    if (active && active->repeat && b == active->latch) return std::nullopt;
    instructions(out, b);
    const auto& term = terminator(b);
    switch (term.op)
    {
    case IROp::RETURN:
    {
        ASTStatement s{SK::RETURN};
        s.rhs = range(std::get<IRRegisterRange>(term.operands[0]), b, terminatorIndex(b));
        out.push_back(std::move(s));
        return std::nullopt;
    }
    case IROp::JUMP: return jump(out, b, stop, active);
    case IROp::BRANCH: return branch(out, b, stop, active);
    case IROp::FORNLOOP: case IROp::FORGLOOP:
        if (!active || !active->forLoop) fail(b, "loop latch outside its loop");
        // A branch can enter the iteration epilogue early (for example an
        // inlined return). Execute its instructions, then actually transfer
        // to the next iteration instead of falling through the enclosing if.
        out.push_back(ASTStatement{SK::CONTINUE});
        return std::nullopt;
    default: fail(b, "unsupported terminator");
    }
}

// ---- Jumps and loop transfers ----

FunctionBuilder::Next FunctionBuilder::jump(ASTBlock& out, uint32_t b, uint32_t stop, const Loop* active)
{
    uint32_t next = cfg.blocks[b].successors.at(0);
    if (auto action = loopTransfer(next, active); action && next != stop)
    {
        emitLoopTransfer(out, next, *action, active);
        return std::nullopt;
    }
    if (active && next == active->exit)
    {
        out.push_back(ASTStatement{SK::BREAK});
        return std::nullopt;
    }
    if (active && next == active->continuation)
    {
        if (next == stop) return std::nullopt;
        if (!active->forLoop && !active->repeat)
        {
            out.push_back(ASTStatement{SK::CONTINUE});
            return std::nullopt;
        }
        // An explicit continue target is a separate block containing only
        // the latch (or repeat condition). Ordinary fallthrough emits it.
        if (next != b + 1 && (!active->forLoop || ir.blocks[next].instructions.size() == 1))
        {
            out.push_back(ASTStatement{SK::CONTINUE});
            return std::nullopt;
        }
    }
    return next;
}

// Whether a jump to `target` is a `break` or `continue` of the active loop.
std::optional<SK> FunctionBuilder::loopTransfer(uint32_t target, const Loop* active) const
{
    if (!active) return std::nullopt;
    const uint32_t exit = exitBlock();
    // Follows a chain of empty jumps; a cycle can't reach an exit on a later lap.
    for (uint32_t steps = 0; target < exit && steps <= exit; ++steps)
    {
        if (target == active->exit || (active->skips && active->skips->count(target))) return SK::BREAK;
        if (target == active->header && !active->forLoop) return SK::CONTINUE;
        if (target == active->continuation && (!active->forLoop || ir.blocks[target].instructions.size() == 1))
            return SK::CONTINUE;
        if (!isEmptyJump(target)) return std::nullopt;
        target = cfg.blocks[target].successors[0];
    }
    return std::nullopt;
}

// Emits a transfer to `target`; a skipping exit first records which one.
void FunctionBuilder::emitLoopTransfer(ASTBlock& out, uint32_t target, SK action, const Loop* active)
{
    const uint32_t exit = exitBlock();
    if (action == SK::BREAK && active && active->skips)
        for (uint32_t steps = 0; target < exit && steps <= exit; ++steps)
        {
            if (auto found = active->skips->find(target); found != active->skips->end())
            {
                out.push_back(assign({symbol(active->flag)}, {literal(double(found->second))}));
                break;
            }
            if (target == active->exit || !isEmptyJump(target)) break;
            target = cfg.blocks[target].successors[0];
        }
    out.push_back(ASTStatement{action});
}

// A loop's exit is where its breaks lead: blocks that only jump onward are the
// same exit (breaks may target either, after jump threading).
uint32_t FunctionBuilder::resolveJumps(uint32_t target, uint32_t stop) const
{
    const uint32_t exit = exitBlock();
    for (uint32_t steps = 0; target < exit && target != stop && steps <= exit; ++steps)
    {
        if (!isEmptyJump(target) || loopAt[target] >= 0) break;
        auto next = terminator(target).successor(0).ref;
        if (next == target || visited[next] || loopAt[next] >= 0) break;
        target = next;
    }
    return target;
}

// ---- for loops ----

// Emits the `for` loop prepared by block `b`; returns where the code after it
// continues.
uint32_t FunctionBuilder::forLoop(ASTBlock& out, uint32_t b, uint32_t stop, const Loop* active)
{
    const uint32_t exit = exitBlock();
    visited[b] = true;
    instructions(out, b);
    const auto& term = terminator(b);
    const uint32_t ti = terminatorIndex(b);
    const auto base = registerIndex(term.operands[0]);
    uint32_t header, latch, after;
    ASTStatement loop{term.op == IROp::FORNPREP ? SK::NUMERIC_FOR : SK::GENERIC_FOR};
    if (term.op == IROp::FORNPREP)
    {
        header = term.successor(1).ref;
        after = resolveJumps(term.successor(0).ref, stop);
        // Jump threading and duplicated returns can give the latch's edges
        // different, equivalent targets than the prep's: the back edge may skip
        // a header that only jumps onward (`do continue end`), and either exit
        // may be a copy.
        latch = numericLatch(b, base);
        if (latch == exit) fail(b, "numeric loop has no matching latch");
        auto id = binding(definition(b, ti, base + 2));
        builder.ast.symbols[id].loopVariable = true;
        loop.names = {id};
        loop.rhs = {operand(IRRegister{uint8_t(base + 2)}, b, ti), operand(IRRegister{base}, b, ti),
            operand(IRRegister{uint8_t(base + 1)}, b, ti)};
    }
    else
    {
        latch = term.successor(0).ref;
        const auto& end = terminator(latch);
        if (end.op != IROp::FORGLOOP) fail(b, "generic loop has no matching latch");
        header = end.successor(0).ref;
        after = resolveJumps(end.successor(1).ref, stop);
        for (int v = 0; v < std::get<IRImmediate>(end.operands[1]).value; ++v)
        {
            auto id = binding(definition(latch, terminatorIndex(latch), base + 3 + v));
            builder.ast.symbols[id].loopVariable = true;
            loop.names.push_back(id);
        }
        loop.rhs = {operand(IRRegister{base}, b, ti), operand(IRRegister{uint8_t(base + 1)}, b, ti),
            operand(IRRegister{uint8_t(base + 2)}, b, ti)};
    }
    Loop context{.header = header, .continuation = latch, .exit = after, .forLoop = true, .latch = latch, .parent = active};
    uint32_t join = exit;
    const auto skips = skippingExits(b, header, latch, after, stop, join);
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
    if (flag == none) return after;
    // After the loop, branch on how it was left:
    // `if exit == 1 then ... elseif exit == 2 then ... else <normal exit> end`.
    ASTBlock exits;
    ASTBlock* tail = &exits;
    for (const auto& [target, index] : skips)
    {
        ASTStatement test{SK::IF};
        test.condition = binary(BinaryOp::EQ, symbol(flag), literal(double(index)));
        region(test.body, target, join, active);
        tail->push_back(std::move(test));
        tail = &tail->back().alternative;
    }
    region(*tail, after, join, active);
    for (auto& s : exits) out.push_back(std::move(s));
    return join;
}

// An inlined function's `return` inside the loop leaves it for code that
// rejoins the loop's own continuation further on (at `join`). Those exits
// break with a flag, and the code after the loop branches on it. Returns the
// targets of such exits, numbered from 1; empty when there are none, or when
// they can't be expressed that way.
std::map<uint32_t, int> FunctionBuilder::skippingExits(uint32_t prep, uint32_t header, uint32_t latch, uint32_t after,
    uint32_t stop, uint32_t& join) const
{
    const uint32_t exit = exitBlock();
    std::map<uint32_t, int> skips;
    auto postdominators = [&](uint32_t node) {
        std::vector<uint32_t> chain;
        for (int p = int(node); p >= 0 && uint32_t(p) < exit && chain.size() <= exit; p = cfg.blocks[p].immediatePostDominator)
            chain.push_back(uint32_t(p));
        return chain;
    };
    auto inBody = [&](uint32_t node) { return node > prep && node <= latch; };
    // Edges from nested loops would need multi-level breaks.
    std::vector<bool> nested(ir.blocks.size());
    for (const auto& other : cfg.loops)
        if (inBody(other.header) && other.header != header)
            for (auto node : other.blocks) nested[node] = true;
    for (uint32_t node = prep + 1; node <= latch && node < exit; ++node)
    {
        const auto& code = terminator(node);
        if (code.op != IROp::FORNPREP && code.op != IROp::FORGPREP) continue;
        for (uint32_t inner = node + 1; inner <= latch; ++inner)
        {
            nested[inner] = true;
            const auto& end = terminator(inner);
            if ((end.op == IROp::FORNLOOP || end.op == IROp::FORGLOOP) &&
                registerIndex(end.operands[0]) == registerIndex(code.operands[0]))
                break;
        }
    }
    auto exitChain = postdominators(after);
    bool valid = true;
    for (uint32_t node = prep + 1; valid && node <= latch && node < exit; ++node)
    {
        if (!cfg.blocks[node].reachable) continue;
        for (auto target : cfg.blocks[node].successors)
        {
            if (inBody(target) || target == after || resolveJumps(target, stop) == after) continue;
            auto chain = postdominators(target);
            auto meet = std::find_first_of(chain.begin(), chain.end(), exitChain.begin(), exitChain.end());
            if (meet == chain.end() || *meet == after) continue; // Returns, or runs code then exits normally.
            if (nested[node] || (join != exit && join != *meet))
            {
                valid = false;
                break;
            }
            join = *meet;
            skips.try_emplace(target, int(skips.size() + 1));
        }
    }
    if (!valid || (join < exit && visited[join])) skips.clear();
    return skips;
}

// ---- while and repeat loops ----

// Emits the natural loop headed by `b`; returns where the code after it
// continues.
uint32_t FunctionBuilder::naturalLoop(ASTBlock& out, uint32_t b, const CFGLoop& natural, uint32_t stop, const Loop* active)
{
    const uint32_t exit = exitBlock();
    const uint32_t after = loopFollow(b, natural, stop);
    if (exitsAtHeader(b, natural, after, stop)) return whileLoop(out, b, natural, stop, active);
    // Otherwise `while true do ... end`, or `repeat ... until c` when the loop
    // ends with its only exit test.
    const uint32_t latch = untilLatch(b, natural, after);
    const bool repeat = latch != exit;
    ASTStatement loop{repeat ? SK::REPEAT : SK::WHILE};
    loop.condition = literal(true);
    Loop context{
        .header = b, .continuation = repeat ? latch : b, .exit = after, .repeat = repeat, .latch = latch, .parent = active};
    region(loop.body, b, exit, &context);
    if (repeat) loop.condition = untilCondition(latch, natural);
    out.push_back(std::move(loop));
    return after;
}

// The loop's follow: where all of its exits meet, when they do.
uint32_t FunctionBuilder::loopFollow(uint32_t b, const CFGLoop& natural, uint32_t stop) const
{
    const uint32_t exit = exitBlock();
    const uint32_t after = natural.exits.empty() ? exit : resolveJumps(natural.exits.back(), stop);
    if (auto post = cfg.blocks[b].immediatePostDominator;
        post >= 0 && uint32_t(post) < exit && !contains(natural, uint32_t(post)) && !visited[post])
        return resolveJumps(uint32_t(post), stop);
    if (natural.exits.size() > 1)
    {
        // Inside an endless loop there are no postdominators. Exits that run
        // some code, then jump to the same block, still meet there.
        uint32_t common = exit;
        for (auto e : natural.exits)
        {
            uint32_t target = resolveJumps(e, stop);
            const auto& end = terminator(target);
            if (end.op == IROp::JUMP && target == e && !visited[target]) target = resolveJumps(end.successor(0).ref, stop);
            if (common == exit) common = target;
            else if (common != target)
            {
                common = exit;
                break;
            }
        }
        if (common != exit && !contains(natural, common) && !visited[common]) return common;
    }
    return after;
}

// A header test that leaves the loop is a while condition when it exits to
// the loop's follow; otherwise (`if c then x = 1 break end` first in a
// `while true` loop) its exit block is part of the body.
bool FunctionBuilder::exitsAtHeader(uint32_t b, const CFGLoop& natural, uint32_t after, uint32_t stop) const
{
    const auto& successors = cfg.blocks[b].successors;
    if (terminator(b).op != IROp::BRANCH || successors.size() != 2 ||
        contains(natural, successors[0]) == contains(natural, successors[1]))
        return false;
    return natural.exits.size() == 1 ||
        resolveJumps(contains(natural, successors[0]) ? successors[1] : successors[0], stop) == after;
}

// `while true do if not c then break end ... end`, which the simplifier turns
// into `while c do ... end`.
uint32_t FunctionBuilder::whileLoop(ASTBlock& out, uint32_t b, const CFGLoop& natural, uint32_t stop, const Loop* active)
{
    auto taken = cfg.blocks[b].successors[0], fallthrough = cfg.blocks[b].successors[1];
    const bool continueOnTaken = contains(natural, taken);
    uint32_t body = continueOnTaken ? taken : fallthrough;
    uint32_t after = resolveJumps(continueOnTaken ? fallthrough : taken, stop);
    ASTStatement loop{SK::WHILE};
    loop.condition = literal(true);
    visited[b] = true;
    instructions(loop.body, b);
    ASTStatement guard{SK::IF};
    guard.condition = continueOnTaken ? negate(condition(b)) : condition(b);
    guard.body.push_back(ASTStatement{SK::BREAK});
    loop.body.push_back(std::move(guard));
    Loop context{.header = b, .continuation = b, .exit = after, .latch = exitBlock(), .parent = active};
    region(loop.body, body, b, &context);
    out.push_back(std::move(loop));
    return after;
}

// The block whose test ends a `repeat ... until` loop, or exit when the loop
// can't be one.
uint32_t FunctionBuilder::untilLatch(uint32_t b, const CFGLoop& natural, uint32_t after)
{
    const uint32_t exit = exitBlock();
    if (natural.latches.size() != 1) return exit;
    // An `until` test leaves the loop on one edge and repeats on the other,
    // directly or (unoptimized) through a separate back jump.
    auto l = natural.latches[0];
    const auto& predecessors = cfg.blocks[l].predecessors;
    if (isEmptyJump(l) && predecessors.size() == 1 && contains(natural, predecessors[0]) && predecessors[0] != b)
        l = predecessors[0];
    const auto& end = terminator(l);
    const auto& successors = cfg.blocks[l].successors;
    if (end.op != IROp::BRANCH || successors.size() != 2 || contains(natural, successors[0]) == contains(natural, successors[1]) ||
        (natural.exits.size() != 1 && successors[contains(natural, successors[0]) ? 1 : 0] != after) || l == b)
        return exit;
    // `continue` evaluates the `until` condition, so the test's own
    // instructions must fold into it: loads used only by the test.
    // A value merged at the test comes from a multi-block condition.
    for (auto u : ssa.blocks[l].instructions.back().uses)
        if (ssa.values[u.value].kind == SSAValue::Kind::PHI && ssa.values[u.value].block == l) return exit;
    const auto& code = ir.blocks[l].instructions;
    for (uint32_t i = 0; i + 1 < code.size(); ++i)
    {
        auto op = code[i].op;
        bool load = op == IROp::MOVE || op == IROp::GETUPVAL || op == IROp::GETIMPORT || op == IROp::GETGLOBAL;
        const auto& definitions = ssa.blocks[l].instructions[i].definitions;
        if (!load || definitions.size() != 1 || ssa.blocks[l].liveOut[definitions[0].reg] ||
            groupDefinitions[groups.root(definitions[0].value)] != 1)
            return exit;
    }
    return l;
}

// The `until` condition: the latch's test with its loads folded in.
ASTExpr FunctionBuilder::untilCondition(uint32_t latch, const CFGLoop& natural)
{
    ASTBlock loads;
    instructions(loads, latch);
    auto test = condition(latch);
    for (auto it = loads.rbegin(); it != loads.rend(); ++it)
    {
        if (!isSymbolAssignment(*it)) fail(latch, "unexpected loop condition load");
        substitute(test, it->lhs[0]->symbol, it->rhs[0]);
    }
    // The edge that stays in the loop repeats it.
    auto taken = terminator(latch).successor(0).ref;
    return contains(natural, taken) ? negate(test) : test;
}

// ---- Branches ----

FunctionBuilder::Next FunctionBuilder::branch(ASTBlock& out, uint32_t b, uint32_t stop, const Loop* active)
{
    if (cfg.blocks[b].successors.size() == 1)
    {
        // Equal successors do not make a comparison removable: its
        // metamethod can still produce observable effects.
        ASTStatement test{SK::IF};
        test.condition = condition(b);
        out.push_back(std::move(test));
        return cfg.blocks[b].successors[0];
    }
    const auto plan = planTest(b, exitBlock(), stop, active);
    const uint32_t taken = plan.taken, fallthrough = plan.fallthrough;
    ASTExpr test = emitTest(out, plan, active);
    auto takenAction = loopTransfer(taken, active), fallthroughAction = loopTransfer(fallthrough, active);
    if (takenAction || fallthroughAction)
    {
        ASTStatement guard{SK::IF};
        guard.condition = takenAction ? test : negate(test);
        emitLoopTransfer(guard.body, takenAction ? taken : fallthrough, takenAction ? *takenAction : *fallthroughAction,
            active);
        out.push_back(std::move(guard));
        if (takenAction && fallthroughAction)
        {
            emitLoopTransfer(out, fallthrough, *fallthroughAction, active);
            return std::nullopt;
        }
        return takenAction ? fallthrough : taken;
    }
    return ifStatement(out, b, test, taken, fallthrough, stop, active);
}

// `if test then <taken> else <fallthrough> end`, or a guard for one closed arm.
FunctionBuilder::Next FunctionBuilder::ifStatement(ASTBlock& out, uint32_t b, const ASTExpr& test, uint32_t taken,
    uint32_t fallthrough, uint32_t stop, const Loop* active)
{
    const uint32_t exit = exitBlock();
    uint32_t join = cfg.blocks[b].immediatePostDominator < 0 ? exit : uint32_t(cfg.blocks[b].immediatePostDominator);
    const bool terminalJoin = join == exit || (active && active->isBoundary(join));
    if (active && join == active->exit) join = active->continuation;
    if (active && (join == active->header || join == active->continuation)) join = stop;
    // Returns and loop transfers need not pass through the continuation.
    // Respect the enclosing boundary, then recover a shared successor
    // when strict postdominance can only identify the function/loop exit.
    std::optional<bool> guardArm; // true: the taken arm is closed.
    if (terminalJoin) guardArm = guardedArm(b, taken, fallthrough, stop, active, join);
    if (guardArm)
    {
        uint32_t body = *guardArm ? taken : fallthrough, next = *guardArm ? fallthrough : taken;
        ASTStatement guard{SK::IF};
        guard.condition = *guardArm ? test : negate(test);
        region(guard.body, body, next, active);
        out.push_back(std::move(guard));
        return next;
    }
    ASTStatement statement{SK::IF};
    statement.condition = negate(test);
    region(statement.body, fallthrough, join, active);
    region(statement.alternative, taken, join, active);
    out.push_back(std::move(statement));
    return join;
}

// Finds a closed arm (see armClosed): true for the taken arm, false for the
// fallthrough arm. Without one, moves `join` to where the arms meet, if they
// visibly do.
std::optional<bool> FunctionBuilder::guardedArm(uint32_t b, uint32_t taken, uint32_t fallthrough, uint32_t stop,
    const Loop* active, uint32_t& join)
{
    const uint32_t exit = exitBlock();
    std::optional<bool> result;
    // Lockstep: a short closed arm is found without walking the rest.
    Arm yesArm{1, fallthrough, {taken}, {}}, noArm{2, taken, {fallthrough}, {}};
    bool yesMore = true, noMore = true;
    while (yesMore && noMore)
    {
        yesMore = exploreArm(yesArm, stop, active);
        noMore = exploreArm(noArm, stop, active);
    }
    if (!noMore && armClosed(noArm, stop, active)) result = false;
    else if (!yesMore && armClosed(yesArm, stop, active)) result = true;
    else
    {
        while (exploreArm(yesArm, stop, active)) {}
        while (exploreArm(noArm, stop, active)) {}
        if (armClosed(noArm, stop, active)) result = false;
        else if (armClosed(yesArm, stop, active)) result = true;
    }
    if (!result)
    {
        // Both arms, unbounded.
        Arm yes{4, exit, {taken}, {}}, no{8, exit, {fallthrough}, {}};
        while (exploreArm(yes, stop, active)) {}
        while (exploreArm(no, stop, active)) {}
        if (stop != exit && (reach[stop] & 12)) join = stop;
        // Bytecode blocks are ordered by PC. The first shared forward
        // block is the continuation of a structured source branch, even
        // when either arm also has paths ending in return/continue.
        uint32_t first = exit;
        for (auto node : yes.nodes)
            if ((reach[node] & 8) && node > b && node < first && !visited[node] && !loopTransfer(node, active)) first = node;
        if (first != exit) join = first;
    }
    for (auto node : reachTouched) reach[node] = 0;
    reachTouched.clear();
    return result;
}

// Visits the arm's next block. Returns false when the arm is fully explored.
bool FunctionBuilder::exploreArm(Arm& arm, uint32_t stop, const Loop* active)
{
    const uint32_t exit = exitBlock();
    while (!arm.work.empty())
    {
        auto node = arm.work.back();
        arm.work.pop_back();
        if (node == exit || (reach[node] & arm.bit)) continue;
        if (!reach[node]) reachTouched.push_back(node);
        reach[node] |= arm.bit;
        arm.nodes.push_back(node);
        if (node != arm.boundary && node != stop && !visited[node] && !loopTransfer(node, active))
            for (auto successor : cfg.blocks[node].successors) arm.work.push_back(successor);
        return true;
    }
    return false;
}

// An arm is closed when every path through it ends (return, break,
// continue) or reaches the other arm's entry, and nothing else can
// enter it. It is then `if test then <arm> end`, followed by the
// other arm at this level, however the rest of the region continues.
bool FunctionBuilder::armClosed(const Arm& arm, uint32_t stop, const Loop* active) const
{
    for (auto node : arm.nodes)
    {
        if (node == arm.boundary || visited[node] || loopTransfer(node, active)) continue;
        if (node == stop) return false;
        for (auto pred : cfg.blocks[node].predecessors)
            if (cfg.blocks[pred].reachable && !visited[pred] && (pred == arm.boundary || !(reach[pred] & arm.bit)))
                return false;
    }
    return true;
}

// ---- Short-circuit tests ----
//
// Short-circuit regions are planned from the inside out before either arm is
// emitted. Planning must not create symbols/closures or mark blocks visited:
// an outer test may be unable to absorb a candidate region. `planned` is the
// set of blocks already absorbed by the enclosing plans; each call undoes its
// own marks, so callers keep their view.

FunctionBuilder::TestRegion FunctionBuilder::planTest(uint32_t entry, uint32_t boundary, uint32_t stop, const Loop* active)
{
    const auto& successors = cfg.blocks[entry].successors;
    TestRegion plan{entry, successors[0], successors[1], {entry}, {}};
    const size_t scope = plannedLog.size();
    markPlanned(entry);
    while (plan.taken != boundary && plan.fallthrough != boundary && mergeNextTest(plan, stop, active)) {}
    unmarkPlanned(scope);
    return plan;
}

// Absorbs the test on the plan's taken or fallthrough edge when that test's
// other edge leads where the plan's other edge does (`a and b`, `a or b`).
bool FunctionBuilder::mergeNextTest(TestRegion& plan, uint32_t stop, const Loop* active)
{
    for (bool onTaken : {true, false})
    {
        uint32_t child = onTaken ? plan.taken : plan.fallthrough;
        uint32_t shared = onTaken ? plan.fallthrough : plan.taken;
        if (!canMergeTest(plan.entry, child, shared, stop, active)) continue;
        auto nested = planTest(child, shared, stop, active);
        extendThroughPrefix(nested, child, shared, stop, active);
        bool sharedTaken = nested.taken == shared;
        if (!sharedTaken && nested.fallthrough != shared) continue;
        plan.taken = sharedTaken ? nested.fallthrough : nested.taken;
        plan.fallthrough = shared;
        for (auto n : nested.nodes) markPlanned(n);
        plan.nodes.insert(nested.nodes.begin(), nested.nodes.end());
        plan.steps.push_back({onTaken, sharedTaken, std::make_shared<TestRegion>(std::move(nested))});
        return true;
    }
    return false;
}

bool FunctionBuilder::canMergeTest(uint32_t entry, uint32_t child, uint32_t shared, uint32_t stop, const Loop* active) const
{
    const uint32_t exit = exitBlock();
    if (child <= entry || child == stop || child >= exit || visited[child] || planned[child] ||
        (active && active->isBoundary(child)))
        return false;
    const auto& node = cfg.blocks[child];
    if (terminator(child).op != IROp::BRANCH || node.successors.size() != 2 || loopAt[child] >= 0) return false;
    // Only the plan may enter the child.
    for (auto pred : node.predecessors)
        if (cfg.blocks[pred].reachable && !planned[pred]) return false;
    return shared < exit && enterable(shared) && !nestedGuard(child, shared) && !armUsesTest(child, shared);
}

// Inlined condition evaluation can contain its own ifs. Follows their
// postdominators to the actual outer test, whose plan then starts with that
// code as its prefix.
void FunctionBuilder::extendThroughPrefix(TestRegion& nested, uint32_t child, uint32_t shared, uint32_t stop,
    const Loop* active)
{
    const uint32_t exit = exitBlock();
    uint32_t tail = child;
    while (nested.taken != shared && nested.fallthrough != shared)
    {
        auto next = cfg.blocks[tail].immediatePostDominator;
        if (next <= int32_t(tail) || uint32_t(next) >= exit || uint32_t(next) >= shared || uint32_t(next) == stop ||
            visited[next] || terminator(next).op != IROp::BRANCH || cfg.blocks[next].successors.size() != 2)
            break;
        std::set<uint32_t> prefix;
        if (!collectPrefix(child, uint32_t(next), stop, active, prefix)) break;
        tail = uint32_t(next);
        const size_t prefixScope = plannedLog.size();
        for (auto node : prefix) markPlanned(node);
        // The prefix includes `tail`, which is also the nested entry.
        const auto& sharedPreds = cfg.blocks[shared].predecessors;
        bool reachable = enterable(shared) || std::find(sharedPreds.begin(), sharedPreds.end(), tail) != sharedPreds.end();
        if (reachable) nested = planTest(tail, shared, stop, active);
        unmarkPlanned(prefixScope);
        if (!reachable) break;
        nested.nodes.insert(prefix.begin(), prefix.end());
        nested.prefix = child;
    }
}

// Collects the blocks from `child` up to `next` (included). Returns false
// unless they form a closed region that only `child` enters.
bool FunctionBuilder::collectPrefix(uint32_t child, uint32_t next, uint32_t stop, const Loop* active,
    std::set<uint32_t>& prefix) const
{
    std::vector<uint32_t> work{child};
    bool closed = true;
    while (!work.empty() && closed)
    {
        auto node = work.back();
        work.pop_back();
        if (node == next || !prefix.insert(node).second) continue;
        if (node < child || node >= next || node == stop || visited[node] || (active && active->isBoundary(node)) ||
            loopAt[node] >= 0)
        {
            closed = false;
            break;
        }
        for (auto successor : cfg.blocks[node].successors) work.push_back(successor);
    }
    prefix.insert(next);
    for (auto node : prefix)
        for (auto pred : cfg.blocks[node].predecessors)
            if (cfg.blocks[pred].reachable && !prefix.count(pred) && !planned[pred]) closed = false;
    return closed;
}

// Emits a planned test. Each absorbed test becomes
// `if <test so far> then <child>; r = <child test> else r = false end`, and
// `r` is the test so far. Returns the final test.
ASTExpr FunctionBuilder::emitTest(ASTBlock& out, const TestRegion& plan, const Loop* active)
{
    auto test = condition(plan.entry);
    for (const auto& step : plan.steps)
    {
        auto result = symbol(builder.newSymbol(function->id));
        ASTStatement evaluation{SK::IF};
        evaluation.condition = step.onTaken ? test : negate(test);
        if (step.child->prefix != UINT32_MAX) region(evaluation.body, step.child->prefix, step.child->entry, active);
        visited[step.child->entry] = true;
        instructions(evaluation.body, step.child->entry);
        auto childTest = emitTest(evaluation.body, *step.child, active);
        evaluation.body.push_back(assign({result}, {step.sharedTaken ? negate(childTest) : childTest}));
        evaluation.alternative.push_back(assign({result}, {literal(false)}));
        out.push_back(std::move(evaluation));
        test = result;
    }
    return test;
}

// A nested region ends at `shared` only through an edge from one of its own
// (unplanned, unemitted) blocks.
bool FunctionBuilder::enterable(uint32_t target) const
{
    for (auto pred : cfg.blocks[target].predecessors)
        if (cfg.blocks[pred].reachable && !planned[pred] && !visited[pred]) return true;
    return false;
}

// A condition can't assign a variable. A test that first writes a value live
// at its continuation, then guards a block that leaves the function, is an if
// statement nested in the arm: `if a then x += 1 if b then return end end`,
// not `a and b`.
bool FunctionBuilder::nestedGuard(uint32_t child, uint32_t shared) const
{
    const auto& successors = cfg.blocks[child].successors;
    if (successors[0] != shared && successors[1] != shared) return false;
    uint32_t other = successors[0] == shared ? successors[1] : successors[0];
    if (!cfg.blocks[other].successors.empty()) return false;
    for (const auto& insn : ssa.blocks[child].instructions)
        for (auto d : insn.definitions)
            if (ssa.blocks[shared].liveIn[d.reg]) return true;
    return false;
}

// A test that computes values its own arm then uses is an if nested in the
// outer arm (`if a then local x = f() if x then use(x) end end`); merging it
// into `a and x` would need a flag for the arm's values. With an else arm,
// nesting would repeat the else instead.
bool FunctionBuilder::armUsesTest(uint32_t child, uint32_t shared) const
{
    // Only without an else arm: the arm rejoins `shared` right away.
    if (cfg.blocks[child].immediatePostDominator != int(shared)) return false;
    const auto& successors = cfg.blocks[child].successors;
    uint32_t other = successors[0] == shared ? successors[1] : successors[0];
    const auto& code = ssa.blocks[child].instructions;
    for (size_t i = 0; i + 1 < code.size(); ++i)
        for (auto d : code[i].definitions)
            if (ssa.blocks[other].liveIn[d.reg]) return true;
    return false;
}

void FunctionBuilder::markPlanned(uint32_t node)
{
    if (planned[node]) return;
    planned[node] = true;
    plannedLog.push_back(node);
}

void FunctionBuilder::unmarkPlanned(size_t mark)
{
    for (; plannedLog.size() > mark; plannedLog.pop_back()) planned[plannedLog.back()] = false;
}
} // namespace ast_detail
