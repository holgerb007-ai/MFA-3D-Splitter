#pragma once

#include "SplitJob.hpp"

#include <filesystem>

// Keeps the split settings for the next start, in a small text file of "name = value" lines. The file exists only
// while "Remember" is on, so without it every start begins with the defaults.
class SettingsStore
{
public:
    // %APPDATA%\MFA 3D Splitter\settings.txt, or mfa3dsplitter/settings.txt in $XDG_CONFIG_HOME (~/.config). Empty
    // when the system names no such folder.
    [[nodiscard]]
    static std::filesystem::path DefaultPath();

    // An empty path keeps nothing.
    explicit SettingsStore(std::filesystem::path path) : _path(std::move(path)) {}

    // Reads the file into `settings`. False when there is none. Unknown names and values out of range are skipped.
    [[nodiscard]]
    bool Load(SplitSettings & settings) const;

    // False when the file could not be written.
    [[nodiscard]]
    bool Save(SplitSettings const & settings) const;

    void Remove() const;

private:
    std::filesystem::path _path{};
};
