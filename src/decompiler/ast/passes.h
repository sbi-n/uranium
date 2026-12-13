#pragma once

// The passes that turn freshly recovered functions into readable source.

#include "nodes.h"

namespace ast_detail
{
// Folds temporaries into expressions, rebuilds table constructors, and
// simplifies conditions and loops (simplify.cpp). Returns whether anything
// changed; callers repeat until nothing does.
bool simplify(ASTBlock& block, ASTContext& ast, const Usage& uses);

// Removes the release statements (ASTStatement::release) of variables that
// simplification folded away; `uses` must not count releases.
void dropReleases(ASTBlock& block, const Usage& uses);

// Rewrites a SETLIST that still has an open last value (`{x, f()}` whose
// values needed statements) as `table.move(table.pack(...))`
// (declarations.cpp).
void lowerOpenLists(ASTBlock& block, ASTContext& ast, uint32_t owner);

// Declares each local in the smallest scope that contains all of its uses,
// and keeps scopes within Luau's local limit (declarations.cpp).
void declareFunction(ASTFunction& fn, ASTContext& ast);
} // namespace ast_detail
