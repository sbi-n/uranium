// Builder and the parts of FunctionBuilder that both recovery modes share:
// translating instructions into statements and expressions, and (in
// STRUCTURED mode) binding SSA values to variables.

#include "builder.h"

#include <stdexcept>

namespace ast_detail
{
// ---- Builder ----

ASTSymbolId Builder::newSymbol(uint32_t owner)
{
    ASTSymbolId id = uint32_t(ast.symbols.size());
    ast.symbols.push_back({ASTSymbol::Kind::VARIABLE, owner});
    return id;
}

std::shared_ptr<ASTFunction> Builder::build(uint32_t proto, std::vector<ASTSymbolId> captures, std::vector<bool> cells)
{
    if (depth >= 200) throw std::runtime_error("AST: closure nesting exceeds 200");
    cells.resize(captures.size());
    const auto& ir = ssa.cfg.ir.functions.at(proto);
    if (ir.error) return stub(proto, *ir.error);
    std::string error;
    auto requested = options.stateMachines.find(proto);
    const bool structured = !options.allStateMachines && requested == options.stateMachines.end();
    if (structured)
        if (auto result = attempt(proto, captures, cells, FunctionBuilder::Mode::STRUCTURED, error)) return result;
    auto reason = requested != options.stateMachines.end() ? requested->second : error;
    if (auto result = attempt(proto, captures, cells, FunctionBuilder::Mode::REGISTERS, error))
    {
        result->recovery = ASTFunction::Recovery::STATE_MACHINE;
        result->recoveryNote = reason.empty() ? "requested" : reason;
        return result;
    }
    return stub(proto, error);
}

std::shared_ptr<ASTFunction> Builder::attempt(uint32_t proto, const std::vector<ASTSymbolId>& captures,
    const std::vector<bool>& cells, FunctionBuilder::Mode mode, std::string& error)
{
    const auto symbolCount = ast.symbols.size();
    const auto functionCount = nextFunction;
    const auto savedClassDepth = classDepth;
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
}

// Keeps the interface, so callers and enclosing code still recover.
std::shared_ptr<ASTFunction> Builder::stub(uint32_t proto, const std::string& error)
{
    const auto& ir = ssa.cfg.ir.functions.at(proto);
    auto stub = std::make_shared<ASTFunction>();
    stub->id = nextFunction++;
    stub->proto = proto;
    stub->isVararg = ir.isVararg;
    stub->native = ir.native;
    stub->debugname = ir.debugname;
    stub->recovery = ASTFunction::Recovery::STUB;
    stub->recoveryNote = error;
    for (size_t i = 0; i < ir.parameters.size(); ++i)
    {
        auto id = newSymbol(stub->id);
        ast.symbols[id].parameter = true;
        stub->parameters.push_back(id);
    }
    ASTStatement raise{SK::EXPRESSION};
    auto message = literal("uranium: could not decompile this function: " + error);
    raise.rhs = {expr(EK::CALL, {}, {expr(EK::GLOBAL, "error"), message})};
    stub->body.push_back(std::move(raise));
    return stub;
}

// ---- FunctionBuilder: setup ----

FunctionBuilder::FunctionBuilder(Builder& b, uint32_t proto, std::vector<ASTSymbolId> captures, std::vector<bool> cells,
    Mode mode)
    : builder(b), ir(b.ssa.cfg.ir.functions.at(proto)), cfg(b.ssa.cfg.functions.at(proto)), ssa(b.ssa.functions.at(proto)),
      mode(mode), function(std::make_shared<ASTFunction>()), upvalues(std::move(captures)), upvalueCells(std::move(cells)),
      groups(ssa.values.size()), visited(ir.blocks.size()), loopAt(ir.blocks.size(), -1), planned(ir.blocks.size()),
      reach(ir.blocks.size())
{
    function->id = b.nextFunction++;
    function->proto = proto;
    function->isVararg = ir.isVararg;
    function->native = ir.native;
    function->debugname = ir.debugname;
    upvalueCells.resize(upvalues.size());
    if (mode == Mode::REGISTERS) initializeRegisters();
    else initializeBindings();
}

std::shared_ptr<ASTFunction> FunctionBuilder::run()
{
    if (mode == Mode::REGISTERS) dispatch();
    else region(function->body, 0, exitBlock());
    return function;
}

void FunctionBuilder::fail(uint32_t b, const std::string& message) const
{
    throw std::runtime_error("AST: function " + std::to_string(ir.id) + " block " + std::to_string(b) + ": " + message);
}

bool FunctionBuilder::isEmptyJump(uint32_t b) const
{
    const auto& code = ir.blocks[b].instructions;
    return code.size() == 1 && code.back().op == IROp::JUMP;
}

uint32_t FunctionBuilder::numericLatch(uint32_t prep, uint8_t base) const
{
    // Nested loops use distinct control registers, so the latch is the next
    // FORNLOOP on this base.
    for (uint32_t node = prep + 1; node < ir.blocks.size(); ++node)
    {
        const auto& end = terminator(node);
        if (end.op == IROp::FORNLOOP && registerIndex(end.operands[0]) == base) return node;
    }
    return exitBlock();
}

SSAValueId FunctionBuilder::use(uint32_t b, uint32_t i, uint16_t reg) const
{
    for (auto u : ssa.blocks[b].instructions[i].uses)
        if (u.reg == reg) return u.value;
    fail(b, "missing SSA use for register " + std::to_string(reg));
}

SSAValueId FunctionBuilder::definition(uint32_t b, uint32_t i, uint16_t reg) const
{
    for (auto d : ssa.blocks[b].instructions[i].definitions)
        if (d.reg == reg) return d.value;
    fail(b, "missing SSA definition");
}

// ---- STRUCTURED mode: SSA values to variables ----

void FunctionBuilder::initializeBindings()
{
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
    useCounts.assign(ssa.values.size(), 0);
    for (const auto& block : ssa.blocks)
    {
        for (const auto& phi : block.phis)
            for (const auto& input : phi.inputs) ++useCounts[input.value];
        for (const auto& insn : block.instructions)
        {
            for (auto u : insn.uses) ++useCounts[u.value];
            if (insn.packUse) ++useCounts[*insn.packUse];
        }
    }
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
    const auto n = exitBlock();
    constexpr SSAValueId noValue = UINT32_MAX;
    // Scans a block from `offset` until the register's upvalues are closed.
    auto scan = [&](uint32_t node, uint32_t offset, uint16_t reg, auto&& definition) {
        for (uint32_t j = offset; j < ir.blocks[node].instructions.size(); ++j)
        {
            const auto& insn = ir.blocks[node].instructions[j];
            if (insn.op == IROp::CLOSEUPVALS && registerIndex(insn.operands[0]) <= reg) return true;
            for (auto d : ssa.blocks[node].instructions[j].definitions)
                if (d.reg == reg) definition(d.value);
        }
        return false;
    };
    // Walks of one register share work. Once a walk has covered a block, all
    // definitions reachable from it are in that walk's group, so a later walk
    // reaching the block joins it through any one of them (`reachable`).
    struct Register
    {
        std::vector<bool> covered;
        std::vector<SSAValueId> reachable;
    };
    std::map<uint16_t, Register> registers;
    auto analyze = [&](uint16_t reg) -> Register& {
        auto [it, inserted] = registers.try_emplace(reg);
        auto& state = it->second;
        if (!inserted) return state;
        state.covered.assign(n, false);
        state.reachable.assign(n, noValue);
        std::vector<bool> closes(n);
        std::vector<uint32_t> work;
        for (uint32_t node = 0; node < n; ++node)
        {
            if (!cfg.blocks[node].reachable) continue;
            closes[node] = scan(node, 0, reg, [&](SSAValueId value) {
                if (state.reachable[node] == noValue) state.reachable[node] = value;
            });
            if (state.reachable[node] != noValue) work.push_back(node);
        }
        while (!work.empty())
        {
            auto node = work.back();
            work.pop_back();
            for (auto pred : cfg.blocks[node].predecessors)
                if (cfg.blocks[pred].reachable && !closes[pred] && state.reachable[pred] == noValue)
                {
                    state.reachable[pred] = state.reachable[node];
                    work.push_back(pred);
                }
        }
        return state;
    };
    std::vector<uint32_t> work;
    for (uint32_t b = 0; b < n; ++b)
    {
        if (!cfg.blocks[b].reachable) continue;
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
                    auto node = work.back();
                    work.pop_back();
                    if (state.covered[node])
                    {
                        if (state.reachable[node] != noValue) unite(state.reachable[node]);
                        continue;
                    }
                    state.covered[node] = true;
                    if (!scan(node, 0, reg, unite))
                        work.insert(work.end(), cfg.blocks[node].successors.begin(), cfg.blocks[node].successors.end());
                }
            }
        }
    }
}

// A nil load whose value is never read only clears its register. When that
// ends a variable's value (`x = nil` in the source), the variable is released
// in its place, so the old value becomes unreachable as it did originally.
std::optional<ASTSymbolId> FunctionBuilder::releasedBinding(uint32_t b, uint32_t i)
{
    const auto& o = ir.blocks[b].instructions[i].operands;
    if (mode != Mode::STRUCTURED) return std::nullopt;
    // nil itself, or (`x, y = nil` goes through temporaries) a register holding a loaded nil.
    bool nil = std::holds_alternative<IRConstantNil>(o[1]);
    if (auto source = std::get_if<IRRegister>(&o[1]))
    {
        const auto& origin = ssa.values[use(b, i, source->index)];
        if (origin.kind == SSAValue::Kind::INSTRUCTION)
        {
            const auto& load = ir.blocks[origin.block].instructions[origin.instruction];
            nil = load.op == IROp::MOVE && std::holds_alternative<IRConstantNil>(load.operands[1]);
        }
    }
    if (!nil) return std::nullopt;
    const auto reg = registerIndex(o[0]);
    const auto value = definition(b, i, reg);
    const auto root = groups.root(value);
    if (useCounts[value] || merged[root] || groupDefinitions[root] != 1) return std::nullopt;
    for (auto r : ssa.blocks[b].instructions[i].replaced)
    {
        if (r.reg != reg) continue;
        const auto kind = ssa.values[r.value].kind;
        if (kind == SSAValue::Kind::UNDEFINED || kind == SSAValue::Kind::PACK) return std::nullopt;
        return binding(r.value);
    }
    return std::nullopt;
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
        // Name the variable after the debug local live just after the definition.
        const auto& block = ir.blocks[origin.block];
        uint32_t pc = block.instructions[origin.instruction].pc;
        uint32_t next = origin.instruction + 1 < block.instructions.size() ? block.instructions[origin.instruction + 1].pc
                                                                            : block.endpc;
        for (const auto& local : ir.locals)
            if (local.reg.index == origin.reg && next >= local.startpc && pc < local.endpc)
            {
                info.debugname = local.debugname;
                break;
            }
    }
    return id;
}

// ---- Instructions to statements and expressions ----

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
    const uint32_t i = terminatorIndex(b);
    const auto& o = ir.blocks[b].instructions[i].operands;
    auto c = std::get<IRCondition>(o[0]);
    auto lhs = operand(o[1], b, i);
    switch (c)
    {
    case IRCondition::TRUTHY: return lhs;
    case IRCondition::FALSY: return negate(lhs);
    case IRCondition::EQ: case IRCondition::NOT_EQ:
    case IRCondition::LE: case IRCondition::NOT_LE:
    case IRCondition::LT: case IRCondition::NOT_LT:
    {
        auto op = c == IRCondition::EQ ? BinaryOp::EQ
            : c == IRCondition::NOT_EQ ? BinaryOp::NOT_EQ
            : c == IRCondition::LE || c == IRCondition::NOT_LE ? BinaryOp::LE
            : BinaryOp::LT;
        auto e = binary(op, lhs, operand(o[2], b, i));
        return c == IRCondition::NOT_LE || c == IRCondition::NOT_LT ? negate(e) : e;
    }
    case IRCondition::PROTO_MISMATCH: break;
    }
    fail(b, "unknown branch condition");
}

ASTExpr FunctionBuilder::upvalue(uint8_t index) const
{
    auto e = symbol(upvalues.at(index));
    return upvalueCells.at(index) ? expr(EK::INDEX, {}, {e, literal(1.0)}) : e;
}

// `classValue`/`classId`: a method capturing its own class by value captures
// the class binding (`classId`) itself.
ASTExpr FunctionBuilder::closure(ASTBlock& out, uint32_t b, uint32_t i, SSAValueId classValue, ASTSymbolId classId)
{
    const auto& o = ir.blocks[b].instructions[i].operands;
    const auto closureRegister = registerIndex(o[0]);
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
            else if (capture.index == closureRegister) self = captured;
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
                    out.push_back(assign({symbol(snapshot)}, {symbol(captured)}));
                    captured = snapshot;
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

// NEWCLASS, then a CLOSURE + CLASSMEMBER pair per method. Advances `i` past
// the methods.
void FunctionBuilder::classStatement(ASTBlock& out, uint32_t b, uint32_t& i)
{
    const auto& code = ir.blocks[b].instructions;
    const auto& operands = code[i].operands;
    const auto reg = registerIndex(operands[0]);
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
    if (operands.size() == 3) s.condition = operand(operands[2], b, i); // The superclass.
    while (i + 2 < code.size() && code[i + 2].op == IROp::CLASSMEMBER)
    {
        const auto& method = code[i + 1];
        const auto& member = code[i + 2].operands;
        if ((method.op != IROp::CLOSURE && method.op != IROp::DUPCLOSURE) ||
            use(b, i + 2, registerIndex(member[0])) != value ||
            use(b, i + 2, registerIndex(member[2])) != definition(b, i + 1, registerIndex(method.operands[0])))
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

ASTExpr FunctionBuilder::destination(uint32_t b, uint32_t i)
{
    auto reg = registerIndex(ir.blocks[b].instructions[i].operands[0]);
    return mode == Mode::REGISTERS ? registerValue(reg) : symbol(definitionBinding(definition(b, i, reg)));
}

void FunctionBuilder::assignDestination(ASTBlock& out, uint32_t b, uint32_t i, ASTExpr value)
{
    out.push_back(assign({destination(b, i)}, {std::move(value)}));
}

ASTExpr FunctionBuilder::indexExpr(ASTExpr base, const IROperand& key, uint32_t b, uint32_t i)
{
    // Inside class methods, `_name` (the form of private member names) is
    // written with brackets.
    if (auto s = std::get_if<IRConstantString>(&key); s && identifier(s->value) &&
        !(builder.classDepth && s->value.starts_with('_') && !s->value.starts_with("__")))
        return expr(EK::INDEX, s->value, {base});
    return expr(EK::INDEX, {}, {base, operand(key, b, i)});
}

// Stores the results of a call or `...` into the registers `r`.
void FunctionBuilder::results(ASTBlock& out, uint32_t b, uint32_t i, IRRegisterRange r, ASTExpr e)
{
    if (r.count < 0)
    {
        // An open pack: its consumer (a call, return or SETLIST) takes all values.
        e->multret = true;
        // A duplicated block defines its pack again; each copy uses its own.
        packs.insert_or_assign(ssa.blocks[b].instructions[i].packDefinition.value(), e);
    }
    else if (!r.count)
    {
        ASTStatement s{SK::EXPRESSION};
        s.rhs = {e};
        out.push_back(std::move(s));
    }
    else
    {
        std::vector<ASTExpr> lhs;
        for (int n = 0; n < r.count; ++n)
            lhs.push_back(mode == Mode::REGISTERS ? registerValue(uint16_t(r.start + n))
                                                  : symbol(definitionBinding(definition(b, i, r.start + n))));
        e->multret = r.count > 1;
        out.push_back(assign(std::move(lhs), {e}));
    }
}

void FunctionBuilder::callInstruction(ASTBlock& out, uint32_t b, uint32_t i)
{
    const auto& insn = ir.blocks[b].instructions[i];
    const auto& o = insn.operands;
    const auto calleeRegister = registerIndex(o[1]);
    auto fnValue = use(b, i, calleeRegister);
    const auto& origin = ssa.values[fnValue];
    auto args = std::get<IRRegisterRange>(o[2]);
    ASTExpr e;
    const auto* source =
        origin.kind == SSAValue::Kind::INSTRUCTION ? &ir.blocks[origin.block].instructions[origin.instruction] : nullptr;
    if (source && (source->op == IROp::NAMECALL || source->op == IROp::NAMECALLPRIVATE))
    {
        const auto& method = *source;
        auto receiver = mode == Mode::REGISTERS ? registerValue(uint16_t(calleeRegister + 1))
                                                : operand(method.operands[1], origin.block, origin.instruction);
        const auto name = method.op == IROp::NAMECALL
            ? std::get<IRConstantString>(method.operands[2]).value
            : privateName(upvalues.at(std::get<IRUpvalue>(method.operands[3]).index),
                  std::get<IRPrivateMember>(method.operands[2]));
        if (!identifier(name)) fail(b, "NAMECALL method is not an identifier");
        e = expr(EK::METHOD_CALL, name, {receiver});
        // The receiver occupies the first argument register.
        ++args.start;
        if (args.count >= 0) --args.count;
    }
    else e = expr(EK::CALL, {}, {operand(o.at(1), b, i)});
    e->tableCall = insn.tableCall;
    e->argumentsBeforeCallee = insn.argumentsBeforeCallee;
    if (e->argumentsBeforeCallee && origin.kind == SSAValue::Kind::INSTRUCTION && origin.block == b &&
        origin.instruction + 1 == i && !out.empty() && out.back().kind == SK::ASSIGN && out.back().lhs.size() == 1 &&
        out.back().rhs.size() == 1 && out.back().lhs[0]->kind == EK::SYMBOL && e->children[0]->kind == EK::SYMBOL &&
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
    results(out, b, i, std::get<IRRegisterRange>(o[0]), e);
}

void FunctionBuilder::instruction(ASTBlock& out, uint32_t b, uint32_t i)
{
    const auto& insn = ir.blocks[b].instructions[i];
    const auto& o = insn.operands;
    auto get = [&](size_t n) { return operand(o.at(n), b, i); };
    switch (insn.op)
    {
    case IROp::MOVE:
        if (auto released = releasedBinding(b, i))
        {
            auto release = assign({symbol(*released)}, {literal()});
            release.release = true;
            out.push_back(std::move(release));
        }
        else assignDestination(out, b, i, get(1));
        break;
    case IROp::ADD: case IROp::SUB: case IROp::MUL: case IROp::DIV: case IROp::IDIV: case IROp::MOD: case IROp::POW:
    case IROp::AND: case IROp::OR:
    {
        static constexpr BinaryOp ops[] = {BinaryOp::ADD, BinaryOp::SUB, BinaryOp::MUL, BinaryOp::DIV, BinaryOp::IDIV,
            BinaryOp::MOD, BinaryOp::POW, BinaryOp::AND, BinaryOp::OR};
        auto lhs = get(1);
        assignDestination(out, b, i, binary(ops[int(insn.op) - int(IROp::ADD)], std::move(lhs), get(2)));
        break;
    }
    case IROp::CONCAT:
    {
        auto values = range(std::get<IRRegisterRange>(o[1]), b, i);
        auto e = values.back();
        for (size_t n = values.size() - 1; n-- > 0;) e = binary(BinaryOp::CONCAT, values[n], e);
        assignDestination(out, b, i, e);
        break;
    }
    case IROp::NOT: case IROp::MINUS: case IROp::LENGTH:
    {
        auto op = insn.op == IROp::NOT ? UnaryOp::NOT : insn.op == IROp::MINUS ? UnaryOp::NEGATE : UnaryOp::LENGTH;
        assignDestination(out, b, i, unary(op, get(1)));
        break;
    }
    case IROp::GETGLOBAL: assignDestination(out, b, i, expr(EK::GLOBAL, std::get<IRConstantString>(o[1]).value)); break;
    case IROp::SETGLOBAL: out.push_back(assign({expr(EK::GLOBAL, std::get<IRConstantString>(o[0]).value)}, {get(1)})); break;
    case IROp::GETUPVAL: assignDestination(out, b, i, get(1)); break;
    case IROp::SETUPVAL: out.push_back(assign({get(0)}, {get(1)})); break;
    case IROp::CLOSEUPVALS:
        // Closures created so far keep their cells; later ones get new cells.
        if (mode == Mode::REGISTERS)
            for (auto reg = registerIndex(o[0]); reg < cellRegisters.size(); ++reg)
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
        for (size_t n = 2; n < o.size(); ++n) e = indexExpr(e, o[n], b, i);
        assignDestination(out, b, i, e);
        break;
    }
    case IROp::GETTABLE: assignDestination(out, b, i, indexExpr(get(1), o[2], b, i)); break;
    case IROp::SETTABLE:
    {
        auto value = get(2);
        if (value->kind == EK::SYMBOL && builder.ast.symbols[value->symbol].captured)
        {
            auto snapshot = builder.newSymbol(function->id);
            out.push_back(assign({symbol(snapshot)}, {value}));
            value = symbol(snapshot);
        }
        out.push_back(assign({indexExpr(get(0), o[1], b, i)}, {value}));
        break;
    }
    case IROp::GETPRIVATE:
    {
        auto name = privateName(upvalues.at(std::get<IRUpvalue>(o[3]).index), std::get<IRPrivateMember>(o[2]));
        assignDestination(out, b, i, expr(EK::INDEX, name, {get(1)}));
        break;
    }
    case IROp::SETPRIVATE:
    {
        auto name = privateName(upvalues.at(std::get<IRUpvalue>(o[2]).index), std::get<IRPrivateMember>(o[1]));
        out.push_back(assign({expr(EK::INDEX, name, {get(0)})}, {get(3)}));
        break;
    }
    case IROp::NEWTABLE: assignDestination(out, b, i, expr(EK::TABLE)); break;
    case IROp::DUPTABLE: assignDestination(out, b, i, get(1)); break;
    case IROp::SETLIST:
    {
        ASTStatement s{SK::SETLIST};
        s.lhs = {get(0)};
        s.firstIndex = std::get<IRImmediate>(o[1]).value;
        s.rhs = range(std::get<IRRegisterRange>(o[2]), b, i);
        out.push_back(std::move(s));
        break;
    }
    case IROp::CLOSURE: case IROp::DUPCLOSURE:
    {
        if (mode == Mode::REGISTERS)
        {
            // Scope the capture snapshots to the closure's creation.
            ASTStatement scope{SK::DO};
            auto value = closure(scope.body, b, i);
            scope.body.push_back(assign({destination(b, i)}, {value}));
            if (scope.body.size() == 1) out.push_back(std::move(scope.body[0]));
            else out.push_back(std::move(scope));
            break;
        }
        auto id = destination(b, i)->symbol;
        auto& info = builder.ast.symbols[id];
        const auto& debugname = builder.ssa.cfg.ir.functions.at(std::get<IRFunctionRef>(o[1]).ref).debugname;
        if (debugname && (info.kind != ASTSymbol::Kind::FUNCTION || !info.debugname)) info.debugname = debugname;
        info.kind = ASTSymbol::Kind::FUNCTION;
        assignDestination(out, b, i, closure(out, b, i));
        break;
    }
    case IROp::NAMECALL: case IROp::NAMECALLPRIVATE:
        // Reconstructed together with its CALL. The VM copies the receiver now.
        if (mode == Mode::REGISTERS) out.push_back(assign({registerValue(uint16_t(registerIndex(o[0]) + 1))}, {get(1)}));
        break;
    case IROp::CALL: callInstruction(out, b, i); break;
    case IROp::VARARGS:
        if (auto r = std::get<IRRegisterRange>(o[0]); r.count != 0) results(out, b, i, r, expr(EK::VARARGS));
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
} // namespace ast_detail
