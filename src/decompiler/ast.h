#pragma once

#include "ssa.h"

#include <map>
#include <memory>

using ASTSymbolId = uint32_t;
struct ASTExpression;
struct ASTFunction;
using ASTExpr = std::shared_ptr<ASTExpression>;
using ASTLiteral = std::variant<std::monostate, bool, double, std::string>;

enum class ASTUnaryOp { NOT, NEGATE, LENGTH };
enum class ASTBinaryOp { ADD, SUB, MUL, DIV, IDIV, MOD, POW, AND, OR, CONCAT, EQ, NOT_EQ, LT, LE };

struct ASTSymbol
{
    enum class Kind { VARIABLE, UPVALUE, FUNCTION };
    Kind kind = Kind::VARIABLE;
    uint32_t owner = 0;
    bool parameter = false;
    bool loopVariable = false;
    bool captured = false;
    std::optional<std::string> debugname;
};

struct ASTTableField { ASTExpr key; ASTExpr value; }; // A null key is a list field.

struct ASTExpression
{
    enum class Kind { LITERAL, SYMBOL, GLOBAL, UNARY, BINARY, INDEX, CALL, METHOD_CALL, FUNCTION, TABLE, VARARGS, CONDITIONAL };
    Kind kind;
    std::string name; // Globals, named indices, and method calls.
    ASTLiteral literal;
    ASTUnaryOp unaryOp = ASTUnaryOp::NOT;
    ASTBinaryOp binaryOp = ASTBinaryOp::ADD;
    ASTSymbolId symbol = 0;
    std::vector<ASTExpr> children;
    std::vector<ASTTableField> fields;
    std::shared_ptr<ASTFunction> function;
    bool multret = false;
    bool argumentsBeforeCallee = false; // CALL: retain the fast-call evaluation order.
    bool tableCall = false; // CALL preceded by FINCONSTRUCT (callee { ... }).
};

struct ASTStatement
{
    enum class Kind { ASSIGN, LOCAL, CLASS, EXPRESSION, IF, WHILE, REPEAT, NUMERIC_FOR, GENERIC_FOR, RETURN, BREAK, CONTINUE, SETLIST, DO };
    explicit ASTStatement(Kind kind) : kind(kind) {}
    Kind kind;
    std::vector<ASTExpr> lhs;
    std::vector<ASTExpr> rhs;
    ASTExpr condition;
    std::vector<ASTSymbolId> names;
    std::vector<ASTStatement> body;
    std::vector<ASTStatement> alternative;
    struct Class
    {
        IRClassShape shape;
        ASTSymbolId owner;
        std::vector<std::string> methodNames; // In the same order as the closures in rhs.
        bool declaration = false;
    };
    std::shared_ptr<Class> classInfo;
    int64_t firstIndex = 1; // SETLIST: table index of the first value.
    // ASSIGN `x = nil` where the program cleared the register holding x's
    // value, which releases the value (weak tables observe it). Removed when x
    // itself is folded away.
    bool release = false;
};
using ASTBlock = std::vector<ASTStatement>;

struct ASTFunction
{
    uint32_t id;
    uint32_t proto = 0; // Index of the source function in the IR.
    // How the body was recovered: structured control flow, a register-level
    // state machine when the control flow could not be structured, or a stub
    // that raises an error when even that failed (for example a lift error).
    enum class Recovery { STRUCTURED, STATE_MACHINE, STUB };
    Recovery recovery = Recovery::STRUCTURED;
    std::string recoveryNote; // Why structured recovery failed, if it did.
    std::vector<ASTSymbolId> parameters;
    bool isVararg;
    bool native = false; // Printed with the @native attribute.
    // The name the bytecode gives the function (debug.info, tracebacks). Only
    // `local function n`, `function a.b.n` and a `{n = function}` field name a
    // function, so the printer uses those forms exactly for named functions.
    std::optional<std::string> debugname;
    ASTBlock body;
};

struct ASTContext
{
    std::vector<ASTSymbol> symbols;
    std::shared_ptr<ASTFunction> entry;
    bool nativeModule = false; // Printed as the --!native hot comment.
    bool functionNames = false; // The bytecode has debug info, so function names are observable.
};

struct ASTOptions
{
    // Functions (by IR index) to emit as register-level state machines, with the reason.
    std::map<uint32_t, std::string> stateMachines;
    bool allStateMachines = false;
};

ASTContext buildAST(const SSAContext& ssa, const ASTOptions& options = {});

// Where each function's text was printed, as byte offsets [begin, end).
struct ASTPrintedFunction
{
    uint32_t proto;
    size_t begin, end;
};
std::string printAST(const ASTContext& ast, std::vector<ASTPrintedFunction>* functions = nullptr);
