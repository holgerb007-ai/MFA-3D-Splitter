#include "FileAccess.hpp"

#include "SceneReader.hpp"

#include <fstream>
#include <stdexcept>

#if defined(_WIN32)
#include <windows.h>

#include <shellapi.h>
#endif

namespace mfa::split
{
    std::vector<std::string> Utf8Arguments(int argc, char **argv)
    {
        std::vector<std::string> arguments(argv, argv + argc);
#if defined(_WIN32)
        int count = 0;
        wchar_t **wide = CommandLineToArgvW(GetCommandLineW(), &count);
        if (wide != nullptr)
        {
            arguments.clear();
            for (int index = 0; index < count; ++index)
            {
                arguments.push_back(ToUtf8(std::filesystem::path(wide[index])));
            }
            LocalFree(wide);
        }
#endif
        return arguments;
    }

    std::vector<std::uint8_t> ReadFileBytes(const std::filesystem::path &path)
    {
        std::ifstream file(path, std::ios::binary | std::ios::ate);
        const auto size = file ? static_cast<std::streamoff>(file.tellg()) : std::streamoff{-1};
        if (size < 0)
        {
            throw std::runtime_error("Could not open " + ToUtf8(path));
        }
        std::vector<std::uint8_t> bytes(static_cast<std::size_t>(size));
        file.seekg(0);
        if (!file.read(reinterpret_cast<char *>(bytes.data()), size))
        {
            throw std::runtime_error("Could not read " + ToUtf8(path));
        }
        return bytes;
    }

    void WriteFileBytes(const std::filesystem::path &path, const std::vector<std::uint8_t> &bytes)
    {
        std::ofstream file(path, std::ios::binary | std::ios::trunc);
        file.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        file.close();
        if (!file)
        {
            throw std::runtime_error("Could not write " + ToUtf8(path));
        }
    }
} // namespace mfa::split
