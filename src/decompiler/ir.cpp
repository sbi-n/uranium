#include "ir.h"
#include "text.h"

#include <algorithm>
#include <cstring>
#include <iomanip>
#include <limits>
#include <locale>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>

#include "Luau/Bytecode.h"
#include "Luau/BytecodeUtils.h"
#include "lgc.h"
#include "lstate.h"
#include "lua.h"
#include "lualib.h"

namespace
{
std::string stringValue(const TString* value)
{
    return {getstr(value), value->len};
}

const char* opName(IROp op)
{
    static constexpr const char* names[] = {
        "MOVE", "ADD", "SUB", "MUL", "DIV", "IDIV", "MOD", "POW", "AND", "OR",
        "CONCAT", "NOT", "MINUS", "LENGTH", "GETGLOBAL", "SETGLOBAL", "GETUPVAL", "SETUPVAL",
        "CLOSEUPVALS", "GETIMPORT", "GETTABLE", "SETTABLE", "NEWTABLE", "DUPTABLE", "SETLIST",
        "NEWCLASS", "CLASSMEMBER", "GETPRIVATE", "SETPRIVATE", "NAMECALLPRIVATE",
        "CLOSURE", "DUPCLOSURE", "NAMECALL", "CALL", "VARARGS", "JUMP", "BRANCH", "RETURN",
        "FORNPREP", "FORNLOOP", "FORGPREP", "FORGLOOP",
    };
    static_assert(std::size(names) == size_t(IROp::FORGLOOP) + 1);
    return names[size_t(op)];
}

std::string operandText(const IROperand& operand)
{
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(std::numeric_limits<double>::max_digits10);
    std::visit([&](const auto& value) {
        using T = std::decay_t<decltype(value)>;
        if constexpr (std::is_same_v<T, IRRegister>) out << 'r' << unsigned(value.index);
        else if constexpr (std::is_same_v<T, IRUpvalue>) out << 'u' << unsigned(value.index);
        else if constexpr (std::is_same_v<T, IRBlockRef>) out << 'b' << value.ref;
        else if constexpr (std::is_same_v<T, IRFunctionRef>) out << 'f' << value.ref;
        else if constexpr (std::is_same_v<T, IRTableRef>) out << 't' << value.ref;
        else if constexpr (std::is_same_v<T, IRImmediate>) out << '#' << value.value;
        else if constexpr (std::is_same_v<T, IRRegisterRange>)
        {
            if (value.count == 0) out << "[]";
            else if (value.count == -1) out << "[r" << value.start << "..top]";
            else out << "[r" << value.start << "..r" << value.start + value.count - 1 << ']';
        }
        else if constexpr (std::is_same_v<T, IRCondition>)
        {
            static constexpr const char* names[] = {"truthy", "falsy", "eq", "le", "lt", "not_eq", "not_le", "not_lt", "proto_mismatch"};
            out << names[size_t(value)];
        }
        else if constexpr (std::is_same_v<T, IRCapture>)
        {
            static constexpr const char* names[] = {"value r", "ref r", "upvalue u"};
            out << names[size_t(value.kind)] << unsigned(value.index);
        }
        else if constexpr (std::is_same_v<T, IRClassShape>)
        {
            out << (value.open ? "open class " : "class ") << value.name << " {";
            for (const auto& field : value.publicFields) out << ' ' << field;
            out << " } private=" << value.privateFields;
        }
        else if constexpr (std::is_same_v<T, IRPrivateMember>)
            out << (value.method ? "private_method " : "private_field ") << unsigned(value.offset);
        else if constexpr (std::is_same_v<T, IRConstantNil>) out << "nil";
        else if constexpr (std::is_same_v<T, IRConstantBool>) out << (value.value ? "true" : "false");
        else if constexpr (std::is_same_v<T, IRConstantNumber>) out << value.value;
        else if constexpr (std::is_same_v<T, IRConstantString>) out << quote(value.value);
        else if constexpr (std::is_same_v<T, IRConstantVector>)
        {
            out << "vector(";
            for (size_t i = 0; i < value.value.size(); ++i)
                out << (i ? ", " : "") << value.value[i];
            out << ')';
        }
    }, operand);
    return out.str();
}

// One bytecode instruction with its AUX word and, for closures, the child
// function (`length` includes the CAPTURE words that follow).
struct Decoded
{
    uint32_t pc;
    uint32_t length;
    LuauOpcode op;
    Instruction word;
    uint32_t aux;
    const Proto* child;
};

using FunctionIds = std::unordered_map<const Proto*, uint32_t>;

// The parts of a function's interface that need no decoding.
IRFunction interfaceOf(const Proto* proto, uint32_t id)
{
    IRFunction function{};
    function.id = id;
    if (proto->debugname) function.debugname = stringValue(proto->debugname);
    function.maxstacksize = proto->maxstacksize;
    function.upvalueCount = proto->nups;
    function.isVararg = proto->is_vararg != 0;
    return function;
}

// Lifts one function: decodes its bytecode, splits it into basic blocks, and
// translates each instruction. Throws on anything a compiler wouldn't emit.
struct FunctionLifter
{
    lua_State* state;
    const Proto* proto;
    const FunctionIds& ids;
    IRFunction function{};
    std::unordered_map<const LuaTable*, uint32_t> tableIds{};
    static constexpr uint32_t noBlock = UINT32_MAX;
    std::vector<uint32_t> blockIds{}; // By bytecode PC: the block starting there, or noBlock.
    // By bytecode PC of a CALL: it is a fast call's fallback, or a constructor call.
    std::vector<bool> fastcalls{}, tableCalls{};

    [[noreturn]] void fail(uint32_t pc, const std::string& message) const
    {
        throw std::runtime_error("function f" + std::to_string(function.id) + " pc " + std::to_string(pc) + ": " + message);
    }

    const TValue& constant(int64_t index) const
    {
        if (index < 0 || index >= proto->sizek)
            throw std::runtime_error("constant index out of range");
        return proto->k[index];
    }

    IRRegister reg(unsigned index) const
    {
        if (index >= proto->maxstacksize)
            throw std::runtime_error("register index out of range");
        return {uint8_t(index)};
    }

    IRUpvalue upval(unsigned index) const
    {
        if (index >= proto->nups)
            throw std::runtime_error("upvalue index out of range");
        return {uint8_t(index)};
    }

    IRRegisterRange range(unsigned start, int count) const
    {
        if (count < -1 || start > proto->maxstacksize || (count > 0 && start + count > proto->maxstacksize))
            throw std::runtime_error("register range out of bounds");
        return {uint16_t(start), count};
    }

    IROperand value(const TValue& v)
    {
        switch (ttype(&v))
        {
        case LUA_TNIL: return IRConstantNil{};
        case LUA_TBOOLEAN: return IRConstantBool{bool(bvalue(&v))};
        case LUA_TNUMBER: return IRConstantNumber{nvalue(&v)};
        case LUA_TSTRING: return IRConstantString{stringValue(tsvalue(&v))};
        case LUA_TVECTOR:
        {
            // Float vector components span Value::v and TValue::extra.
            LUA_VECTOR_TYPE components[LUA_VECTOR_SIZE];
            std::memcpy(components, condvectordouble(vvalue(&v), &v), sizeof(components));
            IRConstantVector result;
            for (auto component : components)
                result.value.push_back(component);
            return result;
        }
        case LUA_TFUNCTION:
            if (clvalue(&v)->isC) break;
            return IRFunctionRef{ids.at(clvalue(&v)->l.p)};
        case LUA_TTABLE:
        {
            const LuaTable* table = hvalue(&v);
            auto [it, inserted] = tableIds.emplace(table, uint32_t(function.tables.size()));
            uint32_t id = it->second;
            if (!inserted) return IRTableRef{id};
            function.tables.emplace_back();
            // Hash order depends on the VM; order entries by their key text so
            // that dumps and reconstructed constructors are deterministic.
            std::vector<std::pair<std::string, std::pair<IROperand, IROperand>>> entries;
            auto append = [&](IROperand key, const TValue& item) {
                auto text = operandText(key);
                entries.emplace_back(std::move(text), std::pair{std::move(key), value(item)});
            };
            for (int i = 0; i < table->sizearray; ++i)
                if (!ttisnil(&table->array[i]))
                    append(IRConstantNumber{double(i + 1)}, table->array[i]);
            for (int i = 0; i < sizenode(table); ++i)
            {
                const LuaNode& node = table->node[i];
                if (ttisnil(&node.val)) continue;
                TValue keyValue;
                getnodekey(state, &keyValue, &node);
                append(value(keyValue), node.val);
            }
            std::sort(entries.begin(), entries.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
            IRTable result;
            result.entries.reserve(entries.size());
            for (auto& entry : entries) result.entries.push_back(std::move(entry.second));
            function.tables[id] = std::move(result);
            return IRTableRef{id};
        }
        }
        throw std::runtime_error("unsupported constant type " + std::to_string(ttype(&v)));
    }

    std::vector<Decoded> decode() const
    {
        std::vector<Decoded> result;
        for (uint32_t pc = 0; pc < uint32_t(proto->sizecode);)
        {
            Instruction word = proto->code[pc];
            const unsigned opcode = LUAU_INSN_OP(word);
            if (opcode >= LOP__COUNT) fail(pc, "unknown opcode");
            const auto op = LuauOpcode(opcode);
            uint32_t length = Luau::getOpLength(op);
            if (length > uint32_t(proto->sizecode) - pc) fail(pc, "missing AUX word");
            uint32_t aux = length == 2 ? proto->code[pc + 1] : 0;
            const Proto* child = nullptr;
            if (op == LOP_NEWCLOSURE)
            {
                int index = LUAU_INSN_D(word);
                if (index < 0 || index >= proto->sizep) fail(pc, "child function index out of range");
                child = proto->p[index];
            }
            else if (op == LOP_DUPCLOSURE)
            {
                const TValue& v = constant(LUAU_INSN_D(word));
                if (!ttisfunction(&v) || clvalue(&v)->isC) fail(pc, "expected a Luau closure constant");
                child = clvalue(&v)->l.p;
            }
            if (child)
            {
                length += child->nups;
                if (length > uint32_t(proto->sizecode) - pc) fail(pc, "missing closure captures");
                for (uint32_t i = 1; i < length; ++i)
                {
                    Instruction capture = proto->code[pc + i];
                    unsigned kind = LUAU_INSN_A(capture);
                    if (LUAU_INSN_OP(capture) != LOP_CAPTURE || kind > LCT_UPVAL || (op == LOP_DUPCLOSURE && kind == LCT_REF))
                        fail(pc + i, "invalid closure capture");
                }
            }
            result.push_back({pc, length, op, word, aux, child});
            pc += length;
        }
        return result;
    }

    IRFunction run()
    {
        function = interfaceOf(proto, ids.at(proto));
        // The entry proto's LPF_NATIVE_FUNCTION only reports that some child is native.
        function.native = function.id != 0 && (proto->flags & LPF_NATIVE_FUNCTION);
        readLocals();
        const auto code = decode();
        if (code.empty()) fail(0, "empty function");
        splitBlocks(code);
        const auto size = uint32_t(proto->sizecode);
        fastcalls.assign(size, false);
        tableCalls.assign(size, false);
        size_t blockIndex = 0;
        for (const auto& insn : code)
        {
            while (insn.pc >= function.blocks[blockIndex].endpc) ++blockIndex;
            IRBlock& block = function.blocks[blockIndex];
            translate(insn, block);
            // A block that falls through into the next one ends with an explicit jump.
            uint32_t next = insn.pc + insn.length;
            if (next == block.endpc && (block.instructions.empty() || !block.instructions.back().isTerminator()))
            {
                if (next == size) fail(insn.pc, "function falls off the end");
                block.instructions.push_back({IROp::JUMP, insn.pc, {blockRef(next)}});
            }
        }
        return std::move(function);
    }

    // Parameters, with their debug names, and the other debug locals.
    void readLocals()
    {
        for (unsigned i = 0; i < proto->numparams; ++i)
        {
            IRParameter parameter{reg(i), std::nullopt};
            for (int j = 0; j < proto->sizelocvars; ++j)
            {
                const LocVar& local = proto->locvars[j];
                if (local.reg == i && local.startpc == 0)
                {
                    parameter.debugname = stringValue(local.varname);
                    break;
                }
            }
            function.parameters.push_back(std::move(parameter));
        }
        for (int i = 0; i < proto->sizelocvars; ++i)
        {
            const auto& local = proto->locvars[i];
            if (local.startpc)
                function.locals.push_back({reg(local.reg), uint32_t(local.startpc), uint32_t(local.endpc), stringValue(local.varname)});
        }
    }

    static bool hasJumpTarget(const Decoded& insn)
    {
        return Luau::isJumpD(insn.op) || insn.op == LOP_JUMPX || (insn.op == LOP_LOADB && LUAU_INSN_C(insn.word));
    }

    // Creates the basic blocks. One starts at the entry, at each jump target,
    // and after each jump or return.
    void splitBlocks(const std::vector<Decoded>& code)
    {
        const auto size = uint32_t(proto->sizecode);
        std::vector<bool> starts(size), leaders(size);
        leaders[0] = true;
        for (const auto& insn : code)
        {
            starts[insn.pc] = true;
            if (hasJumpTarget(insn))
            {
                int target = Luau::getJumpTarget(insn.word, insn.pc);
                if (target < 0 || target >= proto->sizecode) fail(insn.pc, "jump target out of range");
                leaders[target] = true;
            }
            if ((hasJumpTarget(insn) || insn.op == LOP_RETURN) && insn.pc + insn.length < size) leaders[insn.pc + insn.length] = true;
        }
        blockIds.assign(size, noBlock);
        for (uint32_t pc = 0; pc < size; ++pc)
        {
            if (!leaders[pc]) continue;
            if (!starts[pc]) fail(pc, "jump into AUX or CAPTURE data");
            uint32_t id = uint32_t(function.blocks.size());
            blockIds[pc] = id;
            function.blocks.push_back({id, pc, size, {}});
            if (id) function.blocks[id - 1].endpc = pc;
        }
    }

    IRBlockRef blockRef(uint32_t pc) const
    {
        if (pc >= uint32_t(proto->sizecode) || blockIds[pc] == noBlock) fail(pc, "missing successor block");
        return {blockIds[pc]};
    }

    // Appends the IR for one bytecode instruction to `block`.
    void translate(const Decoded& insn, IRBlock& block)
    {
        const auto size = uint32_t(proto->sizecode);
        const auto [pc, length, op, word, aux, child] = insn;
        unsigned a = LUAU_INSN_A(word), b = LUAU_INSN_B(word), c = LUAU_INSN_C(word);
        int d = LUAU_INSN_D(word);
        uint32_t next = pc + length;
        auto emit = [&](IROp irOp, std::vector<IROperand> operands) -> IRInstruction& {
            block.instructions.push_back({irOp, pc, std::move(operands)});
            return block.instructions.back();
        };
        auto k = [&](int64_t index) { return value(constant(index)); };
        auto target = [&] { return blockRef(uint32_t(Luau::getJumpTarget(word, pc))); };
        // A conditional jump: to the target when `condition` holds, else to the next instruction.
        auto branch = [&](IRCondition condition, std::vector<IROperand> operands) {
            operands.insert(operands.begin(), condition);
            operands.push_back(target());
            operands.push_back(blockRef(next));
            emit(IROp::BRANCH, std::move(operands));
        };
        static constexpr IROp arithmetic[] = {IROp::ADD, IROp::SUB, IROp::MUL, IROp::DIV, IROp::MOD, IROp::POW};
        switch (op)
        {
        case LOP_NOP: case LOP_COVERAGE: case LOP_PREPVARARGS:
            break;
        // Execute the ordinary fallback, but retain its argument-before-
        // callee evaluation order when reconstructing the call expression.
        case LOP_FASTCALL: case LOP_FASTCALL1: case LOP_FASTCALL2:
        case LOP_FASTCALL2K: case LOP_FASTCALL3: case LOP_FASTPCALL:
            if (pc + 1 + c < size) fastcalls[pc + 1 + c] = true;
            break;
        case LOP_LOADNIL: emit(IROp::MOVE, {reg(a), IRConstantNil{}}); break;
        case LOP_LOADB:
            emit(IROp::MOVE, {reg(a), IRConstantBool{b != 0}});
            if (c) emit(IROp::JUMP, {target()});
            break;
        case LOP_LOADN: emit(IROp::MOVE, {reg(a), IRConstantNumber{double(d)}}); break;
        case LOP_LOADK: emit(IROp::MOVE, {reg(a), k(d)}); break;
        case LOP_LOADKX: emit(IROp::MOVE, {reg(a), k(aux)}); break;
        case LOP_MOVE: emit(IROp::MOVE, {reg(a), reg(b)}); break;
        case LOP_GETGLOBAL: emit(IROp::GETGLOBAL, {reg(a), k(aux)}); break;
        case LOP_SETGLOBAL: emit(IROp::SETGLOBAL, {k(aux), reg(a)}); break;
        case LOP_GETUPVAL: emit(IROp::GETUPVAL, {reg(a), upval(b)}); break;
        case LOP_SETUPVAL: emit(IROp::SETUPVAL, {upval(b), reg(a)}); break;
        case LOP_CLOSEUPVALS: emit(IROp::CLOSEUPVALS, {reg(a)}); break;
        case LOP_GETIMPORT:
        {
            unsigned count = aux >> 30;
            if (!count) fail(pc, "empty import path");
            auto& imported = emit(IROp::GETIMPORT, {reg(a)});
            for (unsigned i = 0; i < count; ++i)
                imported.operands.push_back(k((aux >> (20 - 10 * i)) & 1023));
            break;
        }
        case LOP_GETTABLE: emit(IROp::GETTABLE, {reg(a), reg(b), reg(c)}); break;
        case LOP_SETTABLE: emit(IROp::SETTABLE, {reg(b), reg(c), reg(a)}); break;
        case LOP_GETTABLEKS: case LOP_GETUDATAKS:
            emit(IROp::GETTABLE, {reg(a), reg(b), k(op == LOP_GETUDATAKS ? aux & 0xffff : aux)});
            break;
        case LOP_SETTABLEKS: case LOP_SETUDATAKS:
            emit(IROp::SETTABLE, {reg(b), k(op == LOP_SETUDATAKS ? aux & 0xffff : aux), reg(a)});
            break;
        case LOP_GETTABLEN: emit(IROp::GETTABLE, {reg(a), reg(b), IRConstantNumber{double(c + 1)}}); break;
        case LOP_SETTABLEN: emit(IROp::SETTABLE, {reg(b), IRConstantNumber{double(c + 1)}, reg(a)}); break;
        case LOP_NEWTABLE:
            if (b > 32) fail(pc, "table capacity out of range");
            emit(IROp::NEWTABLE, {reg(a), IRImmediate{b ? int64_t(1) << (b - 1) : 0}, IRImmediate{aux}});
            break;
        case LOP_DUPTABLE: emit(IROp::DUPTABLE, {reg(a), k(d)}); break;
        case LOP_SETLIST: emit(IROp::SETLIST, {reg(a), IRImmediate{aux}, range(b, int(c) - 1)}); break;
        case LOP_NEWCLOSURE: case LOP_DUPCLOSURE:
        {
            auto& closure = emit(op == LOP_NEWCLOSURE ? IROp::CLOSURE : IROp::DUPCLOSURE, {reg(a), IRFunctionRef{ids.at(child)}});
            for (uint32_t i = 1; i < length; ++i)
            {
                Instruction capture = proto->code[pc + i];
                auto kind = IRCapture::Kind(LUAU_INSN_A(capture));
                unsigned index = LUAU_INSN_B(capture);
                if (kind == IRCapture::Kind::UPVALUE) upval(index);
                else reg(index);
                closure.operands.push_back(IRCapture{kind, uint8_t(index)});
            }
            break;
        }
        case LOP_NAMECALL: case LOP_NAMECALLUDATA:
            reg(a + 1);
            emit(IROp::NAMECALL, {reg(a), reg(b), k(op == LOP_NAMECALLUDATA ? aux & 0xffff : aux)});
            break;
        case LOP_CALL: case LOP_CALLFB:
        {
            auto& call = emit(IROp::CALL, {range(a, int(c) - 1), reg(a), range(a + 1, int(b) - 1)});
            call.argumentsBeforeCallee = fastcalls[pc];
            call.tableCall = tableCalls[pc];
            break;
        }
        case LOP_GETVARARGS: emit(IROp::VARARGS, {range(a, int(b) - 1)}); break;
        case LOP_RETURN: emit(IROp::RETURN, {range(a, int(b) - 1)}); break;
        case LOP_JUMP: case LOP_JUMPBACK: case LOP_JUMPX: emit(IROp::JUMP, {target()}); break;
        case LOP_JUMPIF: case LOP_JUMPIFNOT:
            branch(op == LOP_JUMPIF ? IRCondition::TRUTHY : IRCondition::FALSY, {reg(a)});
            break;
        case LOP_JUMPIFEQ: case LOP_JUMPIFLE: case LOP_JUMPIFLT:
        case LOP_JUMPIFNOTEQ: case LOP_JUMPIFNOTLE: case LOP_JUMPIFNOTLT:
        {
            static constexpr IRCondition conditions[] = {IRCondition::EQ, IRCondition::LE, IRCondition::LT,
                IRCondition::NOT_EQ, IRCondition::NOT_LE, IRCondition::NOT_LT};
            branch(conditions[op - LOP_JUMPIFEQ], {reg(a), reg(aux & 255)});
            break;
        }
        case LOP_JUMPXEQKNIL: case LOP_JUMPXEQKB: case LOP_JUMPXEQKN: case LOP_JUMPXEQKS:
        {
            IROperand rhs = IRConstantNil{};
            if (op == LOP_JUMPXEQKB) rhs = IRConstantBool{bool(aux & 1)};
            else if (op != LOP_JUMPXEQKNIL) rhs = k(aux & 0xffffff);
            branch(aux >> 31 ? IRCondition::NOT_EQ : IRCondition::EQ, {reg(a), std::move(rhs)});
            break;
        }
        case LOP_ADD: case LOP_SUB: case LOP_MUL: case LOP_DIV: case LOP_MOD: case LOP_POW:
            emit(arithmetic[op - LOP_ADD], {reg(a), reg(b), reg(c)});
            break;
        case LOP_ADDK: case LOP_SUBK: case LOP_MULK: case LOP_DIVK: case LOP_MODK: case LOP_POWK:
            emit(arithmetic[op - LOP_ADDK], {reg(a), reg(b), k(c)});
            break;
        case LOP_SUBRK: case LOP_DIVRK: emit(op == LOP_SUBRK ? IROp::SUB : IROp::DIV, {reg(a), k(b), reg(c)}); break;
        case LOP_IDIV: emit(IROp::IDIV, {reg(a), reg(b), reg(c)}); break;
        case LOP_IDIVK: emit(IROp::IDIV, {reg(a), reg(b), k(c)}); break;
        case LOP_AND: case LOP_OR: emit(op == LOP_AND ? IROp::AND : IROp::OR, {reg(a), reg(b), reg(c)}); break;
        case LOP_ANDK: case LOP_ORK: emit(op == LOP_ANDK ? IROp::AND : IROp::OR, {reg(a), reg(b), k(c)}); break;
        case LOP_CONCAT: emit(IROp::CONCAT, {reg(a), range(b, int(c) - int(b) + 1)}); break;
        case LOP_NOT: case LOP_MINUS: case LOP_LENGTH:
        {
            static constexpr IROp unary[] = {IROp::NOT, IROp::MINUS, IROp::LENGTH};
            emit(unary[op - LOP_NOT], {reg(a), reg(b)});
            break;
        }
        case LOP_FORNPREP: case LOP_FORNLOOP:
            emit(op == LOP_FORNPREP ? IROp::FORNPREP : IROp::FORNLOOP, {reg(a), target(), blockRef(next)});
            break;
        case LOP_FORGPREP: case LOP_FORGPREP_NEXT: case LOP_FORGPREP_INEXT: emit(IROp::FORGPREP, {reg(a), target()}); break;
        case LOP_FORGLOOP: emit(IROp::FORGLOOP, {reg(a), IRImmediate{aux & 255}, target(), blockRef(next)}); break;
        case LOP_CMPPROTO: branch(IRCondition::PROTO_MISMATCH, {reg(a), IRImmediate{aux}}); break;
        case LOP_NEWCLASS:
        {
            if (aux >= uint32_t(proto->sizek) || !ttisclass(&constant(aux)) || c > 1) fail(pc, "invalid experimental class shape");
            const auto* cls = classvalue(&constant(aux));
            IRClassShape shape{stringValue(cls->name), {}, cls->numberofprivatefields, c != 0};
            for (uint32_t j = 0; j < cls->numberofinstancemembers - cls->numberofprivatefields; ++j)
                shape.publicFields.push_back(stringValue(cls->offsettomember[j]));
            auto& ins = emit(IROp::NEWCLASS, {reg(a), std::move(shape)});
            if (b != 255) ins.operands.push_back(reg(b));
            break;
        }
        case LOP_NEWCLASSMEMBER:
            if (b > LCMV_PRIVATE || (b == LCMV_PRIVATE && aux > 255)) fail(pc, "invalid class member");
            emit(IROp::CLASSMEMBER, {reg(a), b == LCMV_PUBLIC ? k(aux) : IRPrivateMember{uint8_t(aux), true}, reg(c)});
            break;
        case LOP_CONSTRUCT:
            if (aux >= proto->feedbackvecsize || proto->feedbackvec[aux].kind != FeedbackVectorSlotKind::CONSTRUCT)
                fail(pc, "missing constructor feedback");
            emit(IROp::DUPTABLE, {reg(a), k(proto->feedbackvec[aux].construct.shape)});
            break;
        case LOP_FINCONSTRUCT: // The following CALL implements the ordinary constructor path.
            if (next + c >= size || LUAU_INSN_OP(proto->code[next + c]) != LOP_CALL) fail(pc, "missing constructor call");
            tableCalls[next + c] = true;
            break;
        case LOP_GETPRIVATEFIELD: case LOP_SETPRIVATEFIELD:
        {
            IRPrivateMember member{uint8_t(aux), bool(LUAU_INSN_AUX_STATIC(aux))};
            if (op == LOP_SETPRIVATEFIELD)
                emit(IROp::SETPRIVATE, {reg(b), member, upval(c), reg(a)});
            else
            {
                bool namecall = LUAU_INSN_AUX_NAMECALL(aux);
                if (namecall) reg(a + 1);
                emit(namecall ? IROp::NAMECALLPRIVATE : IROp::GETPRIVATE, {reg(a), reg(b), member, upval(c)});
            }
            break;
        }
        case LOP_BREAK: case LOP_NATIVECALL: case LOP_CAPTURE: case LOP__COUNT:
            fail(pc, "unexpected runtime opcode or standalone CAPTURE");
        default:
            fail(pc, "unsupported opcode " + std::to_string(op));
        }
    }
};

} // namespace

bool IRInstruction::isTerminator() const
{
    return op == IROp::RETURN || successorCount() != 0;
}

unsigned IRInstruction::successorCount() const
{
    switch (op)
    {
    case IROp::JUMP: case IROp::FORGPREP: return 1;
    case IROp::BRANCH: case IROp::FORNPREP: case IROp::FORNLOOP: case IROp::FORGLOOP: return 2;
    default: return 0;
    }
}

IRBlockRef IRInstruction::successor(unsigned index) const
{
    unsigned count = successorCount();
    if (index < count && operands.size() >= count)
        if (auto target = std::get_if<IRBlockRef>(&operands[operands.size() - count + index])) return *target;
    throw std::runtime_error("IR: invalid successor operand");
}

IRContext lift(std::string_view bytecode, bool recoverFunctions)
{
    if (bytecode.empty()) throw std::runtime_error("empty bytecode");
    std::unique_ptr<lua_State, decltype(&lua_close)> state(luaL_newstate(), lua_close);
    if (!state) throw std::runtime_error("could not create Luau state");
    if (luau_load(state.get(), "=stdin", bytecode.data(), bytecode.size(), 0) != 0)
    {
        const char* error = lua_tostring(state.get(), -1);
        throw std::runtime_error(error ? error : "could not load Luau bytecode");
    }
    const TValue* loaded = state->top - 1;
    if (!ttisfunction(loaded) || clvalue(loaded)->isC)
        throw std::runtime_error("expected a Luau closure");

    // Functions are numbered breadth-first from the entry, through child
    // functions and function constants.
    FunctionIds ids;
    std::vector<const Proto*> protos;
    auto add = [&](const Proto* proto) {
        if (ids.emplace(proto, uint32_t(protos.size())).second) protos.push_back(proto);
    };
    add(clvalue(loaded)->l.p);
    for (size_t i = 0; i < protos.size(); ++i)
    {
        const Proto* proto = protos[i];
        for (int j = 0; j < proto->sizep; ++j) add(proto->p[j]);
        for (int j = 0; j < proto->sizek; ++j)
            if (ttisfunction(&proto->k[j]) && !clvalue(&proto->k[j])->isC) add(clvalue(&proto->k[j])->l.p);
    }
    IRContext context;
    context.nativeModule = protos[0]->flags & LPF_NATIVE_MODULE;
    context.debugInfo = protos[0]->lineinfo != nullptr;
    context.functions.reserve(protos.size());
    for (const Proto* proto : protos)
    {
        try
        {
            context.functions.push_back(FunctionLifter{state.get(), proto, ids}.run());
        }
        catch (const std::exception& error)
        {
            if (!recoverFunctions) throw;
            // Keep the function's interface so that callers and closures still
            // reconstruct; its body becomes a single empty return.
            IRFunction stub = interfaceOf(proto, ids.at(proto));
            stub.error = error.what();
            for (unsigned i = 0; i < proto->numparams && i < proto->maxstacksize; ++i)
                stub.parameters.push_back({{uint8_t(i)}, std::nullopt});
            stub.blocks.push_back({0, 0, uint32_t(proto->sizecode), {{IROp::RETURN, 0, {IRRegisterRange{0, 0}}}}});
            context.functions.push_back(std::move(stub));
        }
    }
    return context;
}

std::string dump(const IRContext& context)
{
    std::ostringstream out;
    out.imbue(std::locale::classic());
    for (const auto& function : context.functions)
    {
        out << "function f" << function.id;
        if (function.debugname) out << ' ' << quote(*function.debugname);
        out << '(';
        for (size_t i = 0; i < function.parameters.size(); ++i)
        {
            const auto& parameter = function.parameters[i];
            out << (i ? ", " : "") << operandText(parameter.reg);
            if (parameter.debugname) out << ':' << quote(*parameter.debugname);
        }
        if (function.isVararg) out << (function.parameters.empty() ? "..." : ", ...");
        out << ") [stack=" << unsigned(function.maxstacksize) << ", upvalues=" << unsigned(function.upvalueCount);
        if (function.native) out << ", native";
        if (!function.id && context.nativeModule) out << ", native module";
        out << "]\n";
        if (function.error) out << "  ; not lifted: " << *function.error << '\n';
        for (size_t i = 0; i < function.tables.size(); ++i)
        {
            out << "  t" << i << " = {";
            const auto& entries = function.tables[i].entries;
            for (size_t j = 0; j < entries.size(); ++j)
                out << (j ? ", " : "") << '[' << operandText(entries[j].first) << "] = " << operandText(entries[j].second);
            out << "}\n";
        }
        for (const auto& block : function.blocks)
        {
            out << "  b" << block.id << " [" << block.startpc << ", " << block.endpc << "):\n";
            for (const auto& insn : block.instructions)
            {
                out << "    " << insn.pc << ": " << opName(insn.op);
                for (size_t i = 0; i < insn.operands.size(); ++i)
                    out << (i ? ", " : " ") << operandText(insn.operands[i]);
                out << '\n';
            }
        }
        out << '\n';
    }
    return out.str();
}
