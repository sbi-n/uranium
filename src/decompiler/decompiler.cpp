#include "decompiler.h"
#include "ast.h"

#include "Luau/Common.h"
#include "Luau/Compiler.h"

#include <charconv>
#include <functional>
#include <optional>
#include <stdexcept>

LUAU_FASTFLAG(DebugLuauUserDefinedClasses)

namespace
{
struct CompileError
{
    size_t line; // 1-based; 0 when the compiler reported no location.
    std::string message;
};

bool hasClass(const ASTBlock& body)
{
    std::function<bool(const ASTExpr&)> expression = [&](const ASTExpr& e) {
        if (!e) return false;
        if (e->function && hasClass(e->function->body)) return true;
        for (const auto& child : e->children) if (expression(child)) return true;
        for (const auto& field : e->fields) if (expression(field.key) || expression(field.value)) return true;
        return false;
    };
    for (const auto& s : body)
    {
        if (s.kind == ASTStatement::Kind::CLASS || hasClass(s.body) || hasClass(s.alternative) || expression(s.condition)) return true;
        for (const auto& e : s.lhs) if (expression(e)) return true;
        for (const auto& e : s.rhs) if (expression(e)) return true;
    }
    return false;
}

// Compiles recovered source with the bundled compiler. Class declarations need
// the experimental grammar; everything else uses the default one.
std::optional<CompileError> check(const std::string& source, bool classes)
{
    Luau::CompileOptions options;
    options.optimizationLevel = 0;
    options.debugLevel = 0;
    const bool saved = FFlag::DebugLuauUserDefinedClasses.value;
    FFlag::DebugLuauUserDefinedClasses.value = saved || classes;
    std::string bytecode;
    try
    {
        bytecode = Luau::compile(source, options);
    }
    catch (...)
    {
        FFlag::DebugLuauUserDefinedClasses.value = saved;
        throw;
    }
    FFlag::DebugLuauUserDefinedClasses.value = saved;
    if (bytecode.empty() || bytecode[0] != 0) return std::nullopt;
    // A failed compilation returns a zero byte, then ":line: message".
    std::string_view text(bytecode);
    text.remove_prefix(1);
    CompileError error{0, std::string(text)};
    if (text.starts_with(':'))
        if (auto end = text.find(':', 1); end != std::string_view::npos)
        {
            std::from_chars(text.data() + 1, text.data() + end, error.line);
            error.message = std::string(text.substr(std::min(end + 2, text.size())));
        }
    return error;
}

// The innermost function printed around the start of `line`.
uint32_t functionAt(const std::string& source, size_t line, const std::vector<ASTPrintedFunction>& functions)
{
    size_t offset = 0;
    for (size_t current = 1; current < line; ++current)
    {
        auto next = source.find('\n', offset);
        if (next == std::string::npos) break;
        offset = next + 1;
    }
    const ASTPrintedFunction* best = nullptr;
    for (const auto& function : functions)
        if (function.begin <= offset && offset < function.end && (!best || function.end - function.begin < best->end - best->begin))
            best = &function;
    return best ? best->proto : 0;
}
} // namespace

std::string decompile(std::string_view bytecode)
{
    const auto ssa = buildSSA(buildCFG(lift(bytecode, true)));
    // Structured recovery can produce source the compiler rejects (for
    // example too many locals). The function holding the first error is then
    // emitted as a register-level state machine, until the source compiles.
    ASTOptions options;
    std::string first;
    std::optional<CompileError> firstError;
    for (unsigned attempt = 0; attempt < 64; ++attempt)
    {
        std::vector<ASTPrintedFunction> functions;
        std::string source;
        bool classes = false;
        try
        {
            auto ast = buildAST(ssa, options);
            classes = hasClass(ast.entry->body);
            source = printAST(ast, &functions);
        }
        catch (const std::exception&)
        {
            if (options.allStateMachines) throw;
            options.allStateMachines = true;
            continue;
        }
        auto error = check(source, classes);
        if (!error) return source;
        if (!firstError) { first = source; firstError = error; }
        auto culprit = functionAt(source, error->line, functions);
        if (options.allStateMachines) break;
        if (!options.stateMachines.try_emplace(culprit, "recovered source did not compile: " + error->message).second)
            options.allStateMachines = true;
    }
    if (first.empty()) throw std::runtime_error("could not recover source");
    return "-- uranium: warning: the recovered source does not compile: " + std::to_string(firstError->line) + ": " +
        firstError->message + "\n" + first;
}
