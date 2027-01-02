#include "SettingsStore.hpp"

#include "split/Printers.hpp"

#include <cstdlib>
#include <fstream>
#include <locale>
#include <sstream>
#include <string>

//======================================================================================================================

std::filesystem::path SettingsStore::DefaultPath()
{
#if defined(_WIN32)
    auto const *folder = _wgetenv(L"APPDATA");
    return folder == nullptr || *folder == 0 ? std::filesystem::path{}
                                             : std::filesystem::path(folder) / "MFA 3D Splitter" / "settings.txt";
#else
    auto const *config = std::getenv("XDG_CONFIG_HOME");
    if (config != nullptr && *config == '/')
    {
        return std::filesystem::path(config) / "mfa3dsplitter" / "settings.txt";
    }
    auto const *home = std::getenv("HOME");
    return home == nullptr || *home == 0 ? std::filesystem::path{}
                                         : std::filesystem::path(home) / ".config" / "mfa3dsplitter" / "settings.txt";
#endif
}

//======================================================================================================================

bool SettingsStore::Load(SplitSettings & settings) const
{
    if (_path.empty())
    {
        return false;
    }
    std::ifstream file{_path};
    if (file.is_open() == false)
    {
        return false;
    }
    for (std::string line; std::getline(file, line);)
    {
        auto const equals = line.find(" = ");
        if (equals == std::string::npos)
        {
            continue;
        }
        auto const name = line.substr(0, equals);
        auto value = line.substr(equals + 3);
        while (value.empty() == false && (value.back() == '\r' || value.back() == ' '))
        {
            value.pop_back();
        }
        auto const number = [&value](auto & target, double const minimum, double const maximum) -> void
        {
            // Not the user's locale: a decimal comma would end "0.2" after the zero.
            std::istringstream stream{value};
            stream.imbue(std::locale::classic());
            double read = 0.0;
            if (stream >> read && read >= minimum && read <= maximum)
            {
                target = static_cast<std::remove_reference_t<decltype(target)>>(read);
            }
        };
        auto const flag = [&value](bool & target) -> void
        {
            if (value == "on" || value == "off")
            {
                target = value == "on";
            }
        };
        if (name == "resolution") number(settings.resolution, 16, 512);
        else if (name == "smoothing") number(settings.wallSmoothing, 0, 5);
        else if (name == "size") number(settings.scale, 0.05, 20);
        else if (name == "clearance") number(settings.clearance, 0, 2);
        else if (name == "refine") flag(settings.refine);
        else if (name == "lay-flat") flag(settings.layFlat);
        else if (name == "outside-up") flag(settings.visibleSideUp);
        else if (name == "pegs") flag(settings.pegs);
        else if (name == "free-stuck") flag(settings.cutStuck);
        else if (name == "glue-details") flag(settings.glueDetails);
        else if (name == "build-guide") flag(settings.buildGuide);
        else if (name == "printer")
        {
            auto const *printer = mfa::split::FindPrinter(value);
            settings.printer = printer == nullptr ? "" : printer->name;
        }
    }
    return true;
}

//======================================================================================================================

bool SettingsStore::Save(SplitSettings const & settings) const
{
    if (_path.empty())
    {
        return false;
    }
    std::error_code error{};
    std::filesystem::create_directories(_path.parent_path(), error);
    std::ofstream file{_path, std::ios::trunc};
    file.imbue(std::locale::classic());
    auto const flag = [](bool const on) -> char const * { return on ? "on" : "off"; };
    file << "resolution = " << settings.resolution << "\nsmoothing = " << settings.wallSmoothing
         << "\nrefine = " << flag(settings.refine) << "\nlay-flat = " << flag(settings.layFlat)
         << "\noutside-up = " << flag(settings.visibleSideUp) << "\nprinter = " << settings.printer
         << "\nsize = " << settings.scale << "\nclearance = " << settings.clearance
         << "\npegs = " << flag(settings.pegs)
         << "\nfree-stuck = " << flag(settings.cutStuck) << "\nglue-details = " << flag(settings.glueDetails)
         << "\nbuild-guide = " << flag(settings.buildGuide) << "\n";
    file.close();
    return file.fail() == false;
}

//======================================================================================================================

void SettingsStore::Remove() const
{
    std::error_code error{};
    if (_path.empty() == false)
    {
        std::filesystem::remove(_path, error);
    }
}

//======================================================================================================================
