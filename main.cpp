#include <exception>
#include <fstream>
#include <iostream>
#include <iterator>
#include <optional>
#include <stdexcept>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#include "Luau/Compiler.h"
#include "src/decompiler/decompiler.h"
#include "src/decompiler/ir.h"

LUAU_FASTFLAG(DebugLuauUserDefinedClasses)
LUAU_FASTFLAG(LuauExperimentalIfLocalSyntax)
LUAU_FASTFLAG(LuauExperimentalWhileLocalSyntax)
LUAU_FASTFLAG(LuauExportValueSyntax)

namespace
{
struct Arguments
{
    bool sourceInput = false; // --source
    bool irOutput = false;    // --ir
    std::string path;         // "-" for standard input.
};

// Returns nullopt when --help was printed.
std::optional<Arguments> parseArguments(int argc, char** argv)
{
    Arguments arguments;
    for (int i = 1; i < argc; ++i)
    {
        std::string_view arg = argv[i];
        if (arg == "--source") arguments.sourceInput = true;
        else if (arg == "--ir") arguments.irOutput = true;
        else if (arg == "--help" || arg == "-h")
        {
            std::cout << "Usage: uranium [--source] [--ir] <file|->\n"
                "  --source  Compile Luau source before decompiling\n"
                "  --ir      Print lifted IR instead of source\n"
                "  -         Read standard input\n";
            return std::nullopt;
        }
        else if (!arguments.path.empty() || (arg.starts_with('-') && arg != "-"))
            throw std::runtime_error("invalid arguments; use --help");
        else arguments.path = arg;
    }
    if (arguments.path.empty()) throw std::runtime_error("missing input file; use --help");
    return arguments;
}

std::string readInput(const std::string& path)
{
    std::string input;
    if (path == "-")
    {
#ifdef _WIN32
        // Bytecode is binary: text mode would translate CRLF and stop at 0x1A.
        _setmode(_fileno(stdin), _O_BINARY);
#endif
        input.assign(std::istreambuf_iterator<char>(std::cin), {});
        return input;
    }
    std::ifstream file(path, std::ios::binary);
    if (!file) throw std::runtime_error("could not open " + path);
    input.assign(std::istreambuf_iterator<char>(file), {});
    if (file.bad()) throw std::runtime_error("could not read " + path);
    return input;
}

std::string compileSource(const std::string& input)
{
    auto bytecode = Luau::compile(input);
    if (!bytecode.empty() && bytecode.front() != 0) return bytecode;

    // Retry with the bundled preview grammar. Existing code can still use
    // contextual keywords as ordinary names under the default grammar.
    FFlag::DebugLuauUserDefinedClasses.value = true;
    FFlag::LuauExperimentalIfLocalSyntax.value = true;
    FFlag::LuauExperimentalWhileLocalSyntax.value = true;
    FFlag::LuauExportValueSyntax.value = true;
    return Luau::compile(input);
}
} // namespace

int main(int argc, char** argv)
{
    try
    {
        auto arguments = parseArguments(argc, argv);
        if (!arguments) return 0;
        std::string input = readInput(arguments->path);
        std::string bytecode = arguments->sourceInput ? compileSource(input) : std::move(input);
        std::cout << (arguments->irOutput ? dump(lift(bytecode)) : decompile(bytecode));
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
