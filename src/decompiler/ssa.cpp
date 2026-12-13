#include "ssa.h"

#include <algorithm>
#include <stdexcept>

namespace
{
struct Effects
{
    std::vector<uint16_t> reads, writes;
    std::optional<uint16_t> packStart;
    bool readsPack = false;
    bool capturesDestination = false;
};

Effects effects(const IRInstruction& insn, uint16_t stack, std::optional<uint16_t> openPack)
{
    Effects e;
    auto read = [&](uint16_t r) { e.reads.push_back(r); };
    auto write = [&](uint16_t r) { e.writes.push_back(r); };
    auto range = [&](IRRegisterRange r, bool dest) {
        int end = r.start + r.count;
        if (r.count < 0)
        {
            if (dest)
            {
                e.packStart = r.start;
                return;
            }
            if (!openPack || *openPack < r.start) throw std::runtime_error("SSA: dynamic range has no reaching result pack");
            e.readsPack = true;
            end = *openPack;
        }
        for (int i = r.start; i < end; ++i) (dest ? e.writes : e.reads).push_back(uint16_t(i));
    };
    auto operand = [&](const IROperand& op) {
        if (auto r = std::get_if<IRRegister>(&op)) read(r->index);
        if (auto r = std::get_if<IRRegisterRange>(&op)) range(*r, false);
    };
    const auto& o = insn.operands;
    switch (insn.op)
    {
    case IROp::CLOSEUPVALS: case IROp::JUMP: break;
    case IROp::CALL:
        operand(o[1]); operand(o[2]); range(std::get<IRRegisterRange>(o[0]), true); break;
    case IROp::VARARGS: range(std::get<IRRegisterRange>(o[0]), true); break;
    case IROp::NAMECALL: case IROp::NAMECALLPRIVATE:
        operand(o[1]);
        write(std::get<IRRegister>(o[0]).index); write(std::get<IRRegister>(o[0]).index + 1); break;
    case IROp::CLOSURE: case IROp::DUPCLOSURE:
    {
        auto dest = std::get<IRRegister>(o[0]).index;
        write(dest);
        for (size_t i = 2; i < o.size(); ++i)
        {
            auto capture = std::get<IRCapture>(o[i]);
            if (capture.kind == IRCapture::Kind::UPVALUE) continue;
            if (capture.index == dest) e.capturesDestination = true;
            else read(capture.index);
        }
        break;
    }
    case IROp::FORNPREP: case IROp::FORNLOOP: case IROp::FORGPREP: case IROp::FORGLOOP:
    {
        auto base = std::get<IRRegister>(o[0]).index;
        for (int i = 0; i < 3; ++i) read(base + i);
        if (insn.op == IROp::FORNPREP || insn.op == IROp::FORGPREP)
            for (int i = 0; i < 3; ++i) write(base + i);
        if (insn.op == IROp::FORNLOOP) write(base + 2);
        if (insn.op == IROp::FORGLOOP)
        {
            write(base + 2);
            for (int i = 0; i < std::get<IRImmediate>(o[1]).value; ++i) write(base + 3 + i);
        }
        break;
    }
    case IROp::CLASSMEMBER: case IROp::SETPRIVATE:
    case IROp::SETGLOBAL: case IROp::SETUPVAL: case IROp::SETTABLE: case IROp::SETLIST:
    case IROp::BRANCH: case IROp::RETURN:
        for (const auto& op : o) operand(op);
        break;
    default:
        write(std::get<IRRegister>(o[0]).index);
        for (size_t i = 1; i < o.size(); ++i) operand(o[i]);
        break;
    }
    for (auto* values : {&e.reads, &e.writes})
    {
        std::sort(values->begin(), values->end());
        values->erase(std::unique(values->begin(), values->end()), values->end());
        if (!values->empty() && values->back() >= stack) throw std::runtime_error("SSA: register out of range");
    }
    return e;
}

// Builds one function's SSA form.
struct SSABuilder
{
    const IRFunction& ir;
    const CFGFunction& cfg;
    const uint32_t n;      // Blocks.
    const uint16_t stack;  // Registers.
    SSAFunction result{};
    std::vector<std::vector<Effects>> access{};  // Per instruction, by block.
    // By block and register: read before any write in the block (`uses`), or written (`defs`).
    std::vector<std::vector<bool>> uses{}, defs{};

    SSABuilder(const IRFunction& ir, const CFGFunction& cfg)
        : ir(ir), cfg(cfg), n(uint32_t(ir.blocks.size())), stack(ir.maxstacksize), access(n),
          uses(n, std::vector<bool>(stack)), defs(uses)
    {
        result.blocks.resize(n);
    }

    SSAFunction run()
    {
        collectDefinitions();
        computeLiveness();
        placePhis();
        rename();
        for (auto& block : result.blocks)
            for (auto& phi : block.phis)
                std::sort(phi.inputs.begin(), phi.inputs.end(), [](const auto& a, const auto& b) { return a.predecessor < b.predecessor; });
        return std::move(result);
    }

    SSAValueId newValue(SSAValue::Kind kind, uint16_t reg, uint32_t b, uint32_t i)
    {
        auto id = SSAValueId(result.values.size());
        result.values.push_back({kind, reg, b, i});
        return id;
    }

    // Entry values, then each instruction's definitions (and result packs), and
    // the registers each block reads and writes.
    void collectDefinitions()
    {
        for (uint16_t r = 0; r < stack; ++r)
            result.entryValues.push_back(newValue(r < ir.parameters.size() ? SSAValue::Kind::PARAMETER : SSAValue::Kind::UNDEFINED, r, 0, 0));
        for (uint32_t b = 0; b < n; ++b)
        {
            auto& block = result.blocks[b];
            block.liveIn.resize(stack);
            block.liveOut.resize(stack);
            block.instructions.resize(ir.blocks[b].instructions.size());
            if (!cfg.blocks[b].reachable) continue;
            // The compiler keeps each open result sequence in a single block.
            std::optional<SSAValueId> openPack;
            for (uint32_t i = 0; i < ir.blocks[b].instructions.size(); ++i)
            {
                const auto& source = ir.blocks[b].instructions[i];
                auto& insn = block.instructions[i];
                const auto& effect = access[b].emplace_back(effects(source, stack,
                    openPack ? std::optional{result.values[*openPack].reg} : std::nullopt));
                if (effect.readsPack) insn.packUse = openPack;
                if (effect.readsPack || source.op == IROp::CALL) openPack.reset();
                if (effect.packStart)
                {
                    openPack = newValue(SSAValue::Kind::PACK, *effect.packStart, b, i);
                    insn.packDefinition = openPack;
                }
                for (auto r : effect.reads)
                    if (!defs[b][r]) uses[b][r] = true;
                for (auto r : effect.writes)
                {
                    defs[b][r] = true;
                    insn.definitions.push_back({r, newValue(SSAValue::Kind::INSTRUCTION, r, b, i)});
                }
            }
        }
    }

    void computeLiveness()
    {
        bool changed;
        do
        {
            changed = false;
            for (uint32_t b = n; b-- > 0;)
            {
                if (!cfg.blocks[b].reachable) continue;
                auto& block = result.blocks[b];
                for (uint16_t r = 0; r < stack; ++r)
                {
                    bool out = false;
                    for (auto s : cfg.blocks[b].successors) out = out || result.blocks[s].liveIn[r];
                    bool in = uses[b][r] || (out && !defs[b][r]);
                    changed |= in != block.liveIn[r] || out != block.liveOut[r];
                    block.liveIn[r] = in;
                    block.liveOut[r] = out;
                }
            }
        } while (changed);
    }

    // A phi for each register at the iterated dominance frontier of its
    // definitions, where the register is live.
    void placePhis()
    {
        for (uint16_t r = 0; r < stack; ++r)
        {
            std::vector<uint32_t> work;
            std::vector<bool> placed(n), queued(n);
            for (uint32_t b = 0; b < n; ++b)
                if (cfg.blocks[b].reachable && defs[b][r])
                {
                    work.push_back(b);
                    queued[b] = true;
                }
            while (!work.empty())
            {
                auto b = work.back();
                work.pop_back();
                for (auto frontier : cfg.blocks[b].dominanceFrontier)
                    if (!placed[frontier] && result.blocks[frontier].liveIn[r])
                    {
                        auto& phi = result.blocks[frontier].phis.emplace_back(SSAPhi{r, newValue(SSAValue::Kind::PHI, r, frontier, 0), {}});
                        if (frontier == 0) phi.inputs.push_back({std::nullopt, result.entryValues[r]});
                        placed[frontier] = true;
                        if (!queued[frontier])
                        {
                            work.push_back(frontier);
                            queued[frontier] = true;
                        }
                    }
            }
        }
    }

    // Connects each use to its reaching definition: a preorder walk of the
    // dominator tree with a stack of definitions per register.
    void rename()
    {
        std::vector<std::vector<uint32_t>> children(n);
        for (uint32_t b = 1; b < n; ++b)
            if (cfg.blocks[b].reachable && cfg.blocks[b].immediateDominator >= 0)
                children[cfg.blocks[b].immediateDominator].push_back(b);
        std::vector<std::vector<SSAValueId>> stacks(stack);
        for (uint16_t r = 0; r < stack; ++r) stacks[r].push_back(result.entryValues[r]);
        // Renames block `b`; returns the registers whose definitions it pushed.
        auto renameBlock = [&](uint32_t b) {
            std::vector<uint16_t> pushed;
            auto push = [&](uint16_t r, SSAValueId v) {
                stacks[r].push_back(v);
                pushed.push_back(r);
            };
            for (auto& phi : result.blocks[b].phis) push(phi.reg, phi.result);
            for (uint32_t i = 0; i < access[b].size(); ++i)
            {
                auto& insn = result.blocks[b].instructions[i];
                for (auto r : access[b][i].reads) insn.uses.push_back({r, stacks[r].back()});
                for (auto d : insn.definitions)
                {
                    insn.replaced.push_back({d.reg, stacks[d.reg].back()});
                    push(d.reg, d.value);
                }
                // A self-capture reads the closure just written by this instruction.
                if (access[b][i].capturesDestination) insn.uses.push_back(insn.definitions.front());
            }
            for (auto s : cfg.blocks[b].successors)
                for (auto& phi : result.blocks[s].phis) phi.inputs.push_back({b, stacks[phi.reg].back()});
            return pushed;
        };
        // An explicit stack: a long function's dominator tree is about as deep
        // as its statement count.
        struct Visit
        {
            uint32_t block;
            size_t next;
            std::vector<uint16_t> pushed;
        };
        std::vector<Visit> walk;
        walk.push_back({0, 0, renameBlock(0)});
        while (!walk.empty())
        {
            auto& visit = walk.back();
            if (visit.next < children[visit.block].size())
            {
                uint32_t child = children[visit.block][visit.next++];
                walk.push_back({child, 0, renameBlock(child)});
                continue;
            }
            for (auto it = visit.pushed.rbegin(); it != visit.pushed.rend(); ++it) stacks[*it].pop_back();
            walk.pop_back();
        }
    }
};
} // namespace

SSAContext buildSSA(CFGContext cfg)
{
    SSAContext result{std::move(cfg), {}};
    for (size_t f = 0; f < result.cfg.ir.functions.size(); ++f)
        result.functions.push_back(SSABuilder(result.cfg.ir.functions[f], result.cfg.functions[f]).run());
    return result;
}
