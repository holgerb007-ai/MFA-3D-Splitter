#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace mfa::split
{
    // The command line in UTF-8, program name included. Windows hands main() its arguments in the system's code page,
    // which loses the characters that the code page does not have.
    [[nodiscard]] std::vector<std::string> Utf8Arguments(int argc, char **argv);

    // Whole files. lib3mf opens paths itself, but built with MinGW it cannot open one that has an umlaut in it, so it
    // gets the data instead. Both throw std::runtime_error.
    [[nodiscard]] std::vector<std::uint8_t> ReadFileBytes(const std::filesystem::path &path);
    void WriteFileBytes(const std::filesystem::path &path, const std::vector<std::uint8_t> &bytes);
} // namespace mfa::split
