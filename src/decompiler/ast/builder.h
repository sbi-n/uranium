#pragma once

// Recovers one ASTFunction per IR function from its SSA form.
//
// Builder (builder.cpp) chooses how each function is recovered: structured
// control flow first (structured.cpp), then a register-level state machine
// (state_machine.cpp), then a stub that raises an error. FunctionBuilder
// holds the state of one attempt.
//
// Conventions: `b` is a block index, `i` an instruction index within block
// `b`, and `exit` (the number of blocks) stands for the function's exit.

#include "nodes.h"

#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>

namespace ast_detail
{
inline uint8_t registerIndex(const IROperand& operand) { return std::get<IRRegister>(operand).index; }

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
    void unite(uint32_t a, uint32_t b)
    {
        a = root(a);
        b = root(b);
        if (a != b) parents[std::max(a, b)] = std::min(a, b);
    }
};

struct Builder;

struct FunctionBuilder
{
    // STRUCTURED recovers ifs and loops from SSA values. REGISTERS is the
    // fallback for control flow that can't be structured: one variable per VM
    // register, and the blocks as states of a dispatch loop. It mirrors the VM
    // directly, so it applies to any compiler-produced function.
    enum class Mode { STRUCTURED, REGISTERS };
    static constexpr ASTSymbolId none = UINT32_MAX;

    FunctionBuilder(Builder& b, uint32_t proto, std::vector<ASTSymbolId> captures, std::vector<bool> cells, Mode mode);
    std::shared_ptr<ASTFunction> run();

    // ---- Shared by both modes (builder.cpp) ----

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
    std::map<SSAValueId, ASTExpr> packs; // Open result packs (`f()`, `...`) by SSA value.
    size_t emitted = 0;                  // Blocks emitted, including duplicated shared tails.

    [[noreturn]] void fail(uint32_t b, const std::string& message) const;
    uint32_t exitBlock() const { return uint32_t(ir.blocks.size()); }
    const IRInstruction& terminator(uint32_t b) const { return ir.blocks[b].instructions.back(); }
    uint32_t terminatorIndex(uint32_t b) const { return uint32_t(ir.blocks[b].instructions.size() - 1); }
    bool isEmptyJump(uint32_t b) const; // The block holds nothing but a jump.
    // The FORNLOOP for the numeric loop prepared in block `prep`, or exit.
    uint32_t numericLatch(uint32_t prep, uint8_t base) const;
    SSAValueId use(uint32_t b, uint32_t i, uint16_t reg) const;
    SSAValueId definition(uint32_t b, uint32_t i, uint16_t reg) const;

    // Instructions to statements and expressions.
    void instructions(ASTBlock& out, uint32_t b); // All but the terminator.
    void instruction(ASTBlock& out, uint32_t b, uint32_t i);
    void classStatement(ASTBlock& out, uint32_t b, uint32_t& i);
    void callInstruction(ASTBlock& out, uint32_t b, uint32_t i);
    ASTExpr operand(const IROperand& op, uint32_t b, uint32_t i);
    std::vector<ASTExpr> range(IRRegisterRange r, uint32_t b, uint32_t i);
    ASTExpr condition(uint32_t b); // The branch condition that takes block b's first successor.
    ASTExpr closure(ASTBlock& out, uint32_t b, uint32_t i, SSAValueId classValue = UINT32_MAX, ASTSymbolId classId = 0);
    ASTExpr upvalue(uint8_t index) const;
    ASTExpr destination(uint32_t b, uint32_t i); // Where the instruction's register operand 0 is stored.
    void assignDestination(ASTBlock& out, uint32_t b, uint32_t i, ASTExpr value);
    ASTExpr indexExpr(ASTExpr base, const IROperand& key, uint32_t b, uint32_t i);
    void results(ASTBlock& out, uint32_t b, uint32_t i, IRRegisterRange r, ASTExpr e);

    // ---- STRUCTURED mode: SSA values to variables (builder.cpp) ----

    // SSA values joined by phis or shared through reference captures form a
    // group, and each group is one variable.
    DisjointSet groups;
    std::map<uint32_t, ASTSymbolId> symbols; // By group root.
    std::vector<uint32_t> groupDefinitions;  // Non-phi SSA definitions per group root.
    std::vector<bool> merged;                // By group root: the group includes a phi.
    // While a shared tail is emitted again, its own temporaries (values that no
    // phi or capture connects to other code) get fresh symbols per copy, so
    // each copy can still fold them into expressions.
    // One scope per copy, innermost last; nested copies see outer copies' values.
    std::vector<std::unordered_map<SSAValueId, ASTSymbolId>> copies;

    std::vector<uint32_t> useCounts; // Reads of each SSA value, phi inputs included.

    void initializeBindings();
    void captureGroups();
    std::optional<ASTSymbolId> releasedBinding(uint32_t b, uint32_t i);
    ASTSymbolId binding(SSAValueId value);
    ASTSymbolId definitionBinding(SSAValueId value); // A fresh symbol per shared-tail copy where possible.

    // ---- STRUCTURED mode: control flow (structured.cpp) ----

    // The innermost loop being emitted, and where its transfers go.
    struct Loop
    {
        uint32_t header;
        uint32_t continuation; // Where `continue` goes.
        uint32_t exit;         // Where `break` goes.
        bool forLoop = false;
        bool repeat = false;
        uint32_t latch = 0;
        const Loop* parent = nullptr; // The enclosing loop context, if any.
        // Exits that skip a for loop's normal exit code: `flag = n; break`.
        const std::map<uint32_t, int>* skips = nullptr;
        ASTSymbolId flag = UINT32_MAX;

        bool isBoundary(uint32_t node) const { return node == header || node == continuation || node == exit; }
    };

    // The block to continue a region with, or nullopt when the region ends.
    using Next = std::optional<uint32_t>;

    // A test that spans several blocks (`a and b`, `a or b and c`), planned
    // before any of it is emitted.
    struct TestRegion
    {
        // The test so far is extended by `child`, the test on its taken
        // (`onTaken`) or fallthrough edge. `sharedTaken`: the child's taken
        // edge leads where the test so far does not continue.
        struct Step
        {
            bool onTaken, sharedTaken;
            std::shared_ptr<TestRegion> child;
        };
        uint32_t entry, taken, fallthrough;
        std::set<uint32_t> nodes;
        std::vector<Step> steps;
        uint32_t prefix = UINT32_MAX; // First block of code that runs before `entry`'s test.
    };

    // One arm of a two-way branch, explored one block per step up to
    // `boundary`. Its blocks are marked with `bit` in `reach`.
    struct Arm
    {
        uint8_t bit;
        uint32_t boundary;
        std::vector<uint32_t> work, nodes;
    };

    std::vector<bool> visited;
    std::vector<int32_t> loopAt; // Natural loop index by header block, or -1.
    // Scratch marks reused by every branch. Each use undoes exactly the marks it
    // set, so a large function doesn't pay O(blocks) per branch.
    std::vector<bool> planned;
    std::vector<uint32_t> plannedLog;
    std::vector<uint8_t> reach;
    std::vector<uint32_t> reachTouched;

    void region(ASTBlock& out, uint32_t start, uint32_t stop, const Loop* active = nullptr);
    Next emitBlock(ASTBlock& out, uint32_t b, uint32_t stop, const Loop* active);
    void checkDuplicable(uint32_t b, const Loop* active) const;
    const CFGLoop* naturalLoopAt(uint32_t b, const Loop* active) const;

    // Jumps and loop transfers.
    Next jump(ASTBlock& out, uint32_t b, uint32_t stop, const Loop* active);
    std::optional<SK> loopTransfer(uint32_t target, const Loop* active) const;
    void emitLoopTransfer(ASTBlock& out, uint32_t target, SK action, const Loop* active);
    uint32_t resolveJumps(uint32_t target, uint32_t stop) const;

    // Loops.
    uint32_t forLoop(ASTBlock& out, uint32_t b, uint32_t stop, const Loop* active);
    std::map<uint32_t, int> skippingExits(uint32_t prep, uint32_t header, uint32_t latch, uint32_t after, uint32_t stop,
        uint32_t& join) const;
    uint32_t naturalLoop(ASTBlock& out, uint32_t b, const CFGLoop& natural, uint32_t stop, const Loop* active);
    uint32_t loopFollow(uint32_t b, const CFGLoop& natural, uint32_t stop) const;
    bool exitsAtHeader(uint32_t b, const CFGLoop& natural, uint32_t after, uint32_t stop) const;
    uint32_t whileLoop(ASTBlock& out, uint32_t b, const CFGLoop& natural, uint32_t stop, const Loop* active);
    uint32_t untilLatch(uint32_t b, const CFGLoop& natural, uint32_t after);
    ASTExpr untilCondition(uint32_t latch, const CFGLoop& natural);

    // Branches.
    Next branch(ASTBlock& out, uint32_t b, uint32_t stop, const Loop* active);
    Next ifStatement(ASTBlock& out, uint32_t b, const ASTExpr& test, uint32_t taken, uint32_t fallthrough, uint32_t stop,
        const Loop* active);
    std::optional<bool> guardedArm(uint32_t b, uint32_t taken, uint32_t fallthrough, uint32_t stop, const Loop* active,
        uint32_t& join);
    bool exploreArm(Arm& arm, uint32_t stop, const Loop* active);
    bool armClosed(const Arm& arm, uint32_t stop, const Loop* active) const;

    // Short-circuit tests.
    TestRegion planTest(uint32_t entry, uint32_t boundary, uint32_t stop, const Loop* active);
    bool mergeNextTest(TestRegion& plan, uint32_t stop, const Loop* active);
    bool canMergeTest(uint32_t entry, uint32_t child, uint32_t shared, uint32_t stop, const Loop* active) const;
    void extendThroughPrefix(TestRegion& nested, uint32_t child, uint32_t shared, uint32_t stop, const Loop* active);
    bool collectPrefix(uint32_t child, uint32_t next, uint32_t stop, const Loop* active, std::set<uint32_t>& prefix) const;
    ASTExpr emitTest(ASTBlock& out, const TestRegion& plan, const Loop* active);
    bool enterable(uint32_t target) const;
    bool nestedGuard(uint32_t child, uint32_t shared) const;
    bool armUsesTest(uint32_t child, uint32_t shared) const;
    void markPlanned(uint32_t node);
    void unmarkPlanned(size_t mark);

    // ---- REGISTERS mode (state_machine.cpp) ----

    // A register captured by reference lives in a one-element table (a cell),
    // replaced by a fresh one where the VM closes its upvalues; closures
    // capture the cell itself. Registers from `spillFrom` on are stored in a
    // table, keeping the locals within limits.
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

    void initializeRegisters();
    ASTExpr registerSlot(uint16_t reg);
    ASTExpr registerValue(uint16_t reg);
    ASTExpr stateIs(double value) const;
    void setState(ASTBlock& out, double value) const;
    void findForRegions();
    ASTBlock states(uint32_t first, uint32_t last, const ForRegion* loop);
    void forStatement(ASTBlock& out, const ForRegion& loop);
    void stateTransfer(ASTBlock& out, uint32_t b, const ForRegion* loop);
    void dispatch();
};

struct Builder
{
    const SSAContext& ssa;
    const ASTOptions& options;
    Builder(const SSAContext& ssa, const ASTOptions& options) : ssa(ssa), options(options) {}
    ASTContext ast;
    uint32_t nextFunction = 0;
    unsigned depth = 0;      // Closures being built, nested.
    unsigned classDepth = 0; // Class methods being built, nested.

    ASTSymbolId newSymbol(uint32_t owner);
    // Tries structured recovery, then the register-level state machine, then
    // an error stub. A failed attempt leaves no symbols or functions behind.
    std::shared_ptr<ASTFunction> build(uint32_t proto, std::vector<ASTSymbolId> captures, std::vector<bool> cells = {});

private:
    std::shared_ptr<ASTFunction> attempt(uint32_t proto, const std::vector<ASTSymbolId>& captures,
        const std::vector<bool>& cells, FunctionBuilder::Mode mode, std::string& error);
    std::shared_ptr<ASTFunction> stub(uint32_t proto, const std::string& error);
};
} // namespace ast_detail
