#include "cfg.h"

#include <algorithm>
#include <map>
#include <stdexcept>

namespace
{
using Graph = std::vector<std::vector<uint32_t>>; // Adjacency lists.

void appendUnique(std::vector<uint32_t>& values, uint32_t value)
{
    if (std::find(values.begin(), values.end(), value) == values.end()) values.push_back(value);
}

// Cooper, Harvey and Kennedy, "A Simple, Fast Dominance Algorithm". `order`
// holds the nodes reachable from order[0] in reverse postorder.
std::vector<int> dominators(const std::vector<uint32_t>& order, const Graph& predecessors)
{
    const size_t size = predecessors.size();
    std::vector<int> rpo(size, -1), idom(size, -1);
    for (size_t i = 0; i < order.size(); ++i) rpo[order[i]] = int(i);
    idom[order[0]] = int(order[0]);
    auto intersect = [&](uint32_t a, uint32_t b) {
        while (a != b)
        {
            while (rpo[a] > rpo[b]) a = uint32_t(idom[a]);
            while (rpo[b] > rpo[a]) b = uint32_t(idom[b]);
        }
        return a;
    };
    for (bool changed = true; changed;)
    {
        changed = false;
        for (size_t i = 1; i < order.size(); ++i)
        {
            uint32_t node = order[i];
            int next = -1;
            for (auto pred : predecessors[node])
                if (rpo[pred] >= 0 && idom[pred] >= 0) next = next < 0 ? int(pred) : int(intersect(pred, uint32_t(next)));
            if (next != idom[node])
            {
                idom[node] = next;
                changed = true;
            }
        }
    }
    idom[order[0]] = -1;
    return idom;
}

std::vector<uint32_t> reversePostorder(uint32_t root, const Graph& successors)
{
    std::vector<uint32_t> order;
    std::vector<bool> seen(successors.size());
    std::vector<std::pair<uint32_t, size_t>> stack{{root, 0}};
    seen[root] = true;
    while (!stack.empty())
    {
        auto& [node, next] = stack.back();
        if (next < successors[node].size())
        {
            uint32_t successor = successors[node][next++];
            if (!seen[successor])
            {
                seen[successor] = true;
                stack.emplace_back(successor, 0);
            }
            continue;
        }
        order.push_back(node);
        stack.pop_back();
    }
    std::reverse(order.begin(), order.end());
    return order;
}

// Edges from each block's terminator. A branch whose targets are equal has
// one successor.
CFGFunction connect(const IRFunction& function)
{
    const uint32_t n = uint32_t(function.blocks.size());
    if (!n) throw std::runtime_error("CFG: function has no entry block");
    CFGFunction cfg;
    cfg.blocks.resize(n);
    for (uint32_t b = 0; b < n; ++b)
    {
        const auto& block = function.blocks[b];
        if (block.id != b || block.instructions.empty() || !block.instructions.back().isTerminator())
            throw std::runtime_error("CFG: invalid block");
        const auto& term = block.instructions.back();
        for (unsigned i = 0; i < term.successorCount(); ++i)
        {
            auto target = term.successor(i).ref;
            if (target >= n) throw std::runtime_error("CFG: invalid successor");
            auto& successors = cfg.blocks[b].successors;
            if (!successors.empty() && successors.front() == target) continue;
            successors.push_back(target);
            cfg.blocks[target].predecessors.push_back(b);
        }
    }
    return cfg;
}

// Marks the blocks reachable from the entry and computes their dominators and
// dominance frontiers. Returns the reachable blocks in reverse postorder.
std::vector<uint32_t> computeDominators(CFGFunction& cfg)
{
    const uint32_t n = uint32_t(cfg.blocks.size());
    Graph forward(n), backward(n);
    for (uint32_t b = 0; b < n; ++b) forward[b] = cfg.blocks[b].successors;
    const auto order = reversePostorder(0, forward);
    for (auto b : order)
    {
        cfg.blocks[b].reachable = true;
        for (auto s : cfg.blocks[b].successors) backward[s].push_back(b);
    }
    const auto idom = dominators(order, backward);
    for (auto b : order) cfg.blocks[b].immediateDominator = idom[b];
    for (uint32_t b = 0; b < n; ++b)
        for (auto p : cfg.blocks[b].predecessors)
        {
            if (!cfg.blocks[b].reachable || !cfg.blocks[p].reachable) continue;
            for (int runner = int(p); runner >= 0 && runner != cfg.blocks[b].immediateDominator;
                 runner = cfg.blocks[runner].immediateDominator)
                appendUnique(cfg.blocks[runner].dominanceFrontier, b);
        }
    return order;
}

// Preorder intervals of the dominator tree answer "a dominates b" in O(1).
struct DominatorTree
{
    std::vector<uint32_t> enter, leave;

    DominatorTree(const CFGFunction& cfg, const std::vector<uint32_t>& order)
        : enter(cfg.blocks.size()), leave(cfg.blocks.size())
    {
        Graph children(cfg.blocks.size());
        for (auto b : order)
            if (cfg.blocks[b].immediateDominator >= 0) children[cfg.blocks[b].immediateDominator].push_back(b);
        uint32_t clock = 0;
        std::vector<std::pair<uint32_t, size_t>> stack{{0, 0}};
        enter[0] = clock++;
        while (!stack.empty())
        {
            auto& [node, next] = stack.back();
            if (next < children[node].size())
            {
                uint32_t child = children[node][next++];
                enter[child] = clock++;
                stack.emplace_back(child, 0);
                continue;
            }
            leave[node] = clock++;
            stack.pop_back();
        }
    }

    bool dominates(uint32_t a, uint32_t b) const { return enter[a] <= enter[b] && leave[b] <= leave[a]; }
};

// Postdominators use a synthetic exit (index n). An endless loop (often a
// function's last statement) never reaches it, so one block of each such
// loop gets an extra edge to the exit: the deepest block in reverse
// postorder, which is on a cycle. Code before the loop then keeps its own
// postdominators instead of all of them collapsing to the exit.
void computePostDominators(CFGFunction& cfg, const std::vector<uint32_t>& order)
{
    const uint32_t n = uint32_t(cfg.blocks.size());
    std::vector<bool> reachesExit(n), virtualExit(n);
    std::vector<uint32_t> work;
    auto propagate = [&] {
        while (!work.empty())
        {
            uint32_t b = work.back();
            work.pop_back();
            if (reachesExit[b]) continue;
            reachesExit[b] = true;
            for (auto p : cfg.blocks[b].predecessors)
                if (cfg.blocks[p].reachable) work.push_back(p);
        }
    };
    for (auto b : order)
        if (cfg.blocks[b].successors.empty()) work.push_back(b);
    propagate();
    for (size_t i = order.size(); i-- > 0;)
        if (!reachesExit[order[i]])
        {
            virtualExit[order[i]] = true;
            work.push_back(order[i]);
            propagate();
        }
    Graph reverse(n + 1), reversePredecessors(n + 1);
    for (auto b : order)
    {
        if (cfg.blocks[b].successors.empty() || virtualExit[b])
        {
            reverse[n].push_back(b);
            reversePredecessors[b].push_back(n);
        }
        for (auto s : cfg.blocks[b].successors)
        {
            reverse[s].push_back(b);
            reversePredecessors[b].push_back(s);
        }
    }
    const auto ipdom = dominators(reversePostorder(n, reverse), reversePredecessors);
    for (auto b : order) cfg.blocks[b].immediatePostDominator = ipdom[b];
}

// Natural loops: a back edge goes to a block that dominates its source.
void findLoops(CFGFunction& cfg, const DominatorTree& tree)
{
    const uint32_t n = uint32_t(cfg.blocks.size());
    std::map<uint32_t, CFGLoop> loops;
    for (uint32_t b = 0; b < n; ++b)
        if (cfg.blocks[b].reachable)
            for (auto h : cfg.blocks[b].successors)
                if (tree.dominates(h, b))
                {
                    auto& loop = loops.try_emplace(h, CFGLoop{h, {h}, {}, {}}).first->second;
                    loop.latches.push_back(b);
                }
    std::vector<uint32_t> inLoop(n, UINT32_MAX); // Header of the last loop that visited each block.
    std::vector<uint32_t> work;
    for (auto& [header, loop] : loops)
    {
        // Collect all blocks that reach a latch without passing through the header.
        inLoop[header] = header;
        work = loop.latches;
        while (!work.empty())
        {
            auto node = work.back();
            work.pop_back();
            if (inLoop[node] == header) continue;
            inLoop[node] = header;
            loop.blocks.push_back(node);
            for (auto p : cfg.blocks[node].predecessors)
                if (cfg.blocks[p].reachable) work.push_back(p);
        }
        std::sort(loop.blocks.begin(), loop.blocks.end());
        for (auto b : loop.blocks)
            for (auto s : cfg.blocks[b].successors)
                if (inLoop[s] != header) appendUnique(loop.exits, s);
        std::sort(loop.exits.begin(), loop.exits.end());
        cfg.loops.push_back(std::move(loop));
    }
}

CFGFunction analyze(const IRFunction& function)
{
    CFGFunction cfg = connect(function);
    const auto order = computeDominators(cfg);
    const DominatorTree tree(cfg, order);
    computePostDominators(cfg, order);
    findLoops(cfg, tree);
    return cfg;
}
} // namespace

CFGContext buildCFG(IRContext ir)
{
    CFGContext result{std::move(ir), {}};
    result.functions.reserve(result.ir.functions.size());
    for (auto& function : result.ir.functions)
    {
        // The ordinary call fallback is valid for every function identity, so
        // a prototype guard becomes a jump to it.
        for (auto& block : function.blocks)
        {
            if (block.instructions.empty()) continue;
            auto& term = block.instructions.back();
            if (term.op != IROp::BRANCH || term.operands.empty()) continue;
            if (auto condition = std::get_if<IRCondition>(&term.operands.front());
                condition && *condition == IRCondition::PROTO_MISMATCH)
                term = {IROp::JUMP, term.pc, {term.successor(0)}};
        }
        result.functions.push_back(analyze(function));
    }
    return result;
}
