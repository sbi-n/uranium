<div align="center">
<img src="assets/logo.svg" alt="fontlib" width="96">
</div>

# Uranium

a Luau bytecode disassembler/decompiler

## Quick Start

Download the CLI from [GitHub Releases](https://github.com/sbi-n/uranium/releases).
Builds are available for `windows-x86_64`, `macos-aarch64`, and `linux-x86_64`.
Extract the `.tar.gz` (Linux/macOS) or `.zip` (Windows) archive and run `uranium --help`.
Linux binaries target Ubuntu 24.04 or newer compatible systems; macOS binaries target macOS 15 or newer.

Push a version tag, such as `v1.0.0`, to build, test, and publish all three archives
automatically. Pushes to `main` and pull requests also build and
test all three platforms and upload archives as Actions artifacts.

## Build

Setup

```bash
brew install cmake ninja
```

Build

```bash
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build --target uranium ir_tests decompiler_tests -j 4
./build/uranium --help
ctest --test-dir build --output-on-failure
```

Luau is fetched by CMake (`FetchContent`) from a pinned release tag, `URANIUM_LUAU_TAG` in
`CMakeLists.txt` (currently `0.749`), and verified against `URANIUM_LUAU_SHA256`. To upgrade, change
both:

```bash
curl -sL https://github.com/luau-lang/luau/archive/refs/tags/<tag>.tar.gz | shasum -a 256
```

To build against a local Luau checkout instead, configure with
`-DFETCHCONTENT_SOURCE_DIR_LUAU=/path/to/luau`.

## IR

The C++ lifter accepts bytecode from the bundled Luau compiler and returns an owning value:

```cpp
#include "ir.h"
#include "Luau/Compiler.h"

IRContext ir = lift(Luau::compile("return 1 + input"));
std::string text = dump(ir);
```

Function `f0` is the entry point. Function references index `IRContext::functions`; block
and table references index the current function's vectors. PCs count bytecode words,
and block ranges are `[startpc, endpc)`. Every block ends with an explicit terminator.
Load and arithmetic variants share IR operations; constants retain their Luau types.

| Operation | Operands, in order |
| --- | --- |
| `MOVE`, unary, binary | destination, source operand(s) |
| `GETGLOBAL`, `GETUPVAL`, `GETIMPORT` | destination, name/upvalue/import path components |
| `SETGLOBAL`, `SETUPVAL` | name/upvalue, value |
| `GETTABLE` / `SETTABLE` | destination, table, key / table, key, value |
| `NEWTABLE`, `DUPTABLE`, `SETLIST` | destination, hash capacity, array capacity / destination, template / table, first index, values |
| `CLOSURE`, `DUPCLOSURE` | destination, function, captures in upvalue order |
| `NEWCLASS`, `CLASSMEMBER` | destination, class shape, optional superclass / class, member name or private slot, closure |
| `GETPRIVATE`, `SETPRIVATE`, `NAMECALLPRIVATE` | field load, store, or method lookup with a private slot and declaring-class upvalue |
| `NAMECALL` | destination, receiver, method name; also copies receiver to destination + 1 |
| `CALL` | result range, function register, argument range |
| `VARARGS`, `RETURN` | result/return range |
| `CLOSEUPVALS` | first register whose captures must be closed |
| `JUMP`, `BRANCH` | target / condition, operand(s), taken target, fallthrough target |
| `FORNPREP`, `FORNLOOP` | loop base register, taken target, fallthrough target |
| `FORGPREP`, `FORGLOOP` | loop base, target / loop base, variable count, taken target, fallthrough target |

Register ranges use `count = -1` for the dynamic stack top and `0` for no values.
Captures distinguish values, register references, and inherited upvalues. Table templates
are copied before the temporary VM closes. `IRImmediate` (`#` in dumps)
represents metadata, including the VM function ID for `PROTO_MISMATCH`. `IRFunction::native`
records the `@native` attribute and `IRContext::nativeModule` the `--!native` hot comment.

Fast-call hints use their ordinary fallback instructions; their `CALL` retains
`argumentsBeforeCallee` so expression reconstruction preserves the fallback lookup order.
Coverage counters, NOPs, and vararg stack setup are omitted. Runtime-only instructions and invalid instruction boundaries raise `std::runtime_error`. Input must be compiler-produced bytecode: the Luau loader is
not a validator for arbitrary binary data. `lift(bytecode, true)` instead replaces a function that
can't be lifted with a stub (a single empty `RETURN`) whose `IRFunction::error` holds the message;
only a load failure still throws.

## Decompiler

```cpp
#include "decompiler.h"

std::string source = decompile(bytecode);
```

Link against `uranium_decompiler`. The API returns source rather than writing to stdout;
bytecode that the Luau loader rejects throws `std::runtime_error`. Every function of loadable
bytecode is recovered:

1. Structured control flow, as described below.
2. When a function's control flow can't be structured, a register-level state machine: one local per
   VM register, and the basic blocks as states of a `while true do ... end` loop (`if state == n then
   ... end`). `for` loops remain `for` statements. Registers captured by reference are kept in
   one-element tables that are replaced where the VM closes upvalues, so closures created in loops
   still get their own variables. Registers past 120 are stored in a table.
3. When a function's bytecode can't be lifted at all, a stub with the same parameters that raises
   `error("uranium: could not decompile this function: ...")`.

`decompile` compiles its own output with the bundled compiler. If the compiler rejects it (for
example, a scope over Luau's limits), the function containing the error is emitted as a state machine,
and this repeats until the output compiles; if none does, the first output is returned after a
`-- uranium: warning:` comment with the compiler's message. A state machine starts with a
`-- uranium:` comment giving the reason. `buildAST` reports which recovery each function used in
`ASTFunction::recovery`, and `ASTOptions` can request state machines explicitly.

The CLI requires an input file or `-` for standard input. By default it reads compiled
Luau bytecode and writes decompiled source to standard output. Use `--source` to compile
Luau source before decompiling, or `--ir` to print the lifted IR instead. Source input also accepts
the bundled compiler’s experimental class declarations, value exports, and `if local` / `while local`
bindings (including their `const` forms). Conditional bindings and exports can decompile to
equivalent control flow and module return values.

```bash
./build/uranium --help
./build/uranium compiled.bytecode
./build/uranium compiled.bytecode > recovered.luau
./build/uranium --source example.luau
./build/uranium --ir compiled.bytecode
./build/uranium --source --ir example.luau
./build/uranium --source - < example.luau
```

The stages are independently available through `cfg.h`, `ssa.h`, and `ast.h`:

```cpp
auto cfg = buildCFG(lift(bytecode));
auto ssa = buildSSA(std::move(cfg));
auto ast = buildAST(ssa);
std::string source = printAST(ast);
```

- CFG: edges from IR terminators, dominators, postdominators, dominance frontiers, and natural
  loops. `buildCFG` lowers prototype guards in the owned IR to ordinary fallback jumps.
- SSA: register liveness, pruned phi placement, dominator-tree renaming, and explicit
  definitions and uses for scalar registers and open result packs. Phi inputs record the
  incoming block or function entry.
- AST: lexical declarations, expressions, conditions, `if`/`elseif`, `while`, `repeat`,
  numeric/generic `for`, `break`/`continue`, tables, methods, closures, and multiple returns.
  Expressions carry typed literals and operators. Reference captures remain shared,
  and value captures remain snapshots.

Output uses current Luau syntax where the bytecode determines it:

- String interpolation: `` `{name} has {#items} items` `` for the `("%*..."):format(...)` call an
  interpolated string compiles to.
- Compound assignment: `x += 1`, `t.name ..= "!"`, `count //= 2`, when the target is a local, a
  global, or a local table indexed by a constant or a local (so evaluating it once is unobservable).
- `if … then … else` expressions, `//`, `continue`, and generalized iteration (`for k, v in t`).
- `@native` on functions and the `--!native` hot comment.
- `const` and `const function` for initialized bindings with a single write across the chunk,
  including writes inside closures. Updating a table field keeps its binding eligible for `const`.
- Function statements (`function M.update()`, `function M:update()` when the first parameter is
  named `self`, `function onEvent()` for globals). With debug info (debug level 1 or 2), every
  function keeps the name the bytecode gives it, as `debug.info`, tracebacks and error messages
  report it: a named function is never inlined into a call argument, an anonymous one is never
  given a name, and where no other syntax fits, `({name = function() end}).name` keeps the name.
- `x = nil` where the program released a variable's value, so weak tables see the same values.
- Experimental class bytecode (Luau 0.749, version 100) reconstructs class declarations,
  public and private members, constructors, and `open class` / `extends`. Private slots receive
  consistent generated names. Running this output requires a Luau runtime with classes enabled.

Bindings use [Lua Expert v2](https://blog.lua.expert/posts/v2/)-style value-based names.
String-key accesses use the property name (`hello` for both `t.hello` and `t["hello"]`).
Calls use their last valid identifier string argument, including service/child lookups,
attribute lookups, and `Instance.new`. `require` uses the module binding or property;
`GetChildren()` becomes `Children`, `Clone()` becomes `clone`, and two-result `pcall`
assignments use `ok` and `result`. `a and b` takes the name of `b`, and `a or b` that of `a`. Valid local and function debug names take precedence
when available, except for parameters, table constructors, and numeric loop indices.

Parameters use `p1`, `p2`, ...; tables use `t1`, `t2`, ...; numeric literals use `n1`,
`n2`, ...; other unnamed bindings and functions use `v1`, `v2`, .... These counters are
independent, start at one for the output chunk, and follow printed declaration order,
including nested function bodies. Numeric loops use `i`, `j`, ... according to nesting.
Repeated names become `hello2`, `hello3`, ...; names ending in a digit use an underscore
(`hello2_2`). Global-name conflicts receive a leading underscore. Generated names skip
reserved semantic names and globals. Names can be reused in separate lexical
scopes; captures and recursive references retain their binding's chosen name.
Globals and property/method names retain their semantic names.

Single-use temporary values are substituted directly into arguments, table keys/values,
returns, and other expressions when evaluation order can be preserved. Immutable aliases
can also be substituted into branches and loops. Shared or mutable bindings, capture
snapshots, and temporaries needed to preserve side effects retain their declarations.
Argument copies reuse the original binding when it cannot change before the use,
including loop variables, parameters reassigned later, and read-only captures.
Property arguments are folded into the call when their evaluation order is preserved.
Nested builtin calls and their arguments are folded using Luau's fast-call evaluation
order, including multiple-return arguments and results stored in table fields.
Single-use callbacks passed as arguments, including `pcall(function(...) ... end)` and
`task.spawn(function(...) ... end)`, are embedded directly in the call, even when they
have a debug name. Single-use functions stored in table fields or constructors are
embedded there as well. Shared and recursive callbacks keep their named declarations;
closures defined outside a loop retain their identity across iterations.

For example:

```lua
local n1 = 1

const function add(p1)
    n1 += p1
    return n1
end

return add(2)
```

The decompiler recovers source structure from compiler-produced bytecode. Comments,
type annotations, local names absent from debug information, and code removed or transformed
by compiler optimizations cannot be recovered exactly. Code that the compiler shares between paths
(the tail of `a and b or c`) is repeated in each path. A `return` of a function inlined at `-O2` that
leaves a loop becomes `exit = n` and `break`, followed by a branch on `exit`. When more locals would be
in scope than Luau allows, statements whose locals aren't used later are grouped in `do ... end`, and a
long-lived local is declared before the group. A table constructor whose values need statements, and
which ends in a multiple-result call, is filled with `table.move(table.pack(...), ...)`. Tests recompile
and execute recovered chunks, compare results with the originals, and cover optimization levels 0–2
with and without debug information.

## Abstract

IR -> CFG -> SSA -> AST

Logo author: commons:User:Pumbaa (original work by commons:User:Greg Robson) - http://commons.wikimedia.org/wiki/Category:Electron_shell_diagrams (corresponding labeled version), CC BY-SA 2.0 uk, https://commons.wikimedia.org/w/index.php?curid=22302376

## Third-party licenses

uranium binaries include [Luau](https://github.com/luau-lang/luau), distributed under the MIT License:

```text
MIT License

Copyright (c) 2019-2026 Roblox Corporation
Copyright (c) 1994–2019 Lua.org, PUC-Rio.

Permission is hereby granted, free of charge, to any person obtaining a copy of
this software and associated documentation files (the "Software"), to deal in
the Software without restriction, including without limitation the rights to
use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies
of the Software, and to permit persons to whom the Software is furnished to do
so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
