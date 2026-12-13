// The AST stage: SSA form to Luau syntax trees. Its parts live in ast/:
//
//   nodes.*            building, inspecting and walking AST nodes
//   builder.*          per-function recovery, and instructions to statements
//   structured.cpp     if/while/repeat/for and short-circuit conditions
//   state_machine.cpp  the fallback for control flow that can't be structured
//   simplify.cpp       folding temporaries and tables, tidying conditions/loops
//   declarations.cpp   where locals are declared, and Luau's local limit
//   printer.cpp        the AST as source text (printAST)

#include "ast.h"
#include "ast/builder.h"
#include "ast/passes.h"

#include <stdexcept>

ASTContext buildAST(const SSAContext& ssa, const ASTOptions& options)
{
    using namespace ast_detail;
    if (ssa.functions.empty()) throw std::runtime_error("AST: missing entry function");
    if (ssa.cfg.ir.functions[0].upvalueCount) throw std::runtime_error("AST: entry chunk has unbound upvalues");
    Builder builder{ssa, options};
    auto& ast = builder.ast;
    ast.nativeModule = ssa.cfg.ir.nativeModule;
    ast.functionNames = ssa.cfg.ir.debugInfo;
    ast.entry = builder.build(0, {});
    // Release statements don't count as writes while simplifying: they must
    // not keep a variable from being folded away (see dropReleases).
    while (simplify(ast.entry->body, ast, usage(ast, false))) {}
    dropReleases(ast.entry->body, usage(ast, false));
    lowerOpenLists(ast.entry->body, ast, ast.entry->id);
    declareFunction(*ast.entry, ast);
    return std::move(ast);
}
