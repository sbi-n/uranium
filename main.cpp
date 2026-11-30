#include <exception>
#include <fstream>
#include <iostream>
#include <iterator>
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

static std::string compileSource(const std::string& input)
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

int main(int argc, char** argv)
{
    try
    {
        bool sourceInput = false, irOutput = false;
        std::string path;
        for (int i = 1; i < argc; ++i)
        {
            std::string_view arg = argv[i];
            if (arg == "--source") sourceInput = true;
            else if (arg == "--ir") irOutput = true;
            else if (arg == "--help" || arg == "-h")
            {
                std::cout << "Usage: uranium [--source] [--ir] <file|->\n"
                    "  --source  Compile Luau source before decompiling\n"
                    "  --ir      Print lifted IR instead of source\n"
                    "  -         Read standard input\n";
                return 0;
            }
            else if (!path.empty() || (arg.starts_with('-') && arg != "-")) throw std::runtime_error("invalid arguments; use --help");
            else path = arg;
        }
        if (path.empty()) throw std::runtime_error("missing input file; use --help");
        std::string input;
        if (path == "-")
        {
#ifdef _WIN32
            // Bytecode is binary: text mode would translate CRLF and stop at 0x1A.
            _setmode(_fileno(stdin), _O_BINARY);
#endif
            input.assign(std::istreambuf_iterator<char>(std::cin), {});
        }
        else
        {
            std::ifstream file(path, std::ios::binary);
            if (!file) throw std::runtime_error("could not open " + path);
            input.assign(std::istreambuf_iterator<char>(file), {});
            if (file.bad()) throw std::runtime_error("could not read " + path);
        }
        std::string bytecode = sourceInput ? compileSource(input) : std::move(input);
        std::cout << (irOutput ? dump(lift(bytecode)) : decompile(bytecode));
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
