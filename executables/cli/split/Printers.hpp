#pragma once

#include "Layout.hpp"

#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace mfa::split
{
    // A Bambu Lab printer the output can be laid out for, whatever printer the source project was made for. The names
    // are those of Bambu Studio's own presets, which bring all other settings.
    struct Printer
    {
        const char *name;           // "P1P"; the printer model is "Bambu Lab " + name
        double width, depth;        // mm, the printable area from (0, 0)
        double height;              // mm
        int extruders;
        const char *process;        // the 0.20 mm print preset
        const char *filament;       // ending of the generic PLA, PETG and TPU presets
        const char *hotFilament;    // ending of the generic ABS and ASA presets, null when the printer has none
    };

    std::span<const Printer> Printers();

    // By name, ignoring case, spaces, '-' and '_'; "X1C" is the X1 Carbon. Null when there is no such printer.
    const Printer *FindPrinter(std::string_view name);

    // The project settings (Metadata/project_settings.config) to write for `printer`: its bed and presets, with the
    // colors and materials of the source's filaments, or one PLA per palette color without them. A source that is
    // already for this printer is returned as it is. `warnings` tells what could not be taken over.
    std::string SettingsForPrinter(const Printer &printer, const std::optional<std::string> &source,
                                   const std::vector<Rgb> &palette, std::vector<std::string> &warnings);
} // namespace mfa::split
