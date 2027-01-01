#include "Printers.hpp"

#include "ColorInput.hpp"

#include <algorithm>
#include <array>
#include <cstdio>

namespace mfa::split
{
    namespace
    {
        // From Bambu Studio's profiles (resources/profiles/BBL, version 02.09): printable_area, printable_height,
        // default_print_profile and the "Generic ..." filaments compatible with the 0.4 mm nozzle.
        constexpr std::array<Printer, 16> Table{{
            {"P1P", 256, 256, 250, 1, "0.20mm Standard @BBL P1P", " @BBL P1P", " @BBL P1P"},
            {"P1S", 256, 256, 250, 1, "0.20mm Standard @BBL X1C", "", ""},
            {"P2S", 256, 256, 256, 1, "0.20mm Standard @BBL P2S", " @BBL P2S", " @BBL P2S"},
            {"P3C", 256, 256, 260, 1, "0.20mm Standard @BBL P3C", " @BBL P3C", " @BBL P3C 0.4 nozzle"},
            {"X1", 256, 256, 250, 1, "0.20mm Standard @BBL X1C", "", ""},
            {"X1 Carbon", 256, 256, 250, 1, "0.20mm Standard @BBL X1C", "", ""},
            {"X1E", 256, 256, 250, 1, "0.20mm Standard @BBL X1C", "", " @BBL X1E"},
            {"X2D", 256, 256, 261, 2, "0.20mm Standard @BBL X2D", " @BBL X2D 0.4 nozzle", " @BBL X2D 0.4 nozzle"},
            {"A1", 256, 256, 256, 1, "0.20mm Standard @BBL A1", " @BBL A1", " @BBL A1"},
            {"A1 mini", 180, 180, 180, 1, "0.20mm Standard @BBL A1M", " @BBL A1M", nullptr},
            {"A2L", 330, 320, 325, 1, "0.20mm Standard @BBL A2L", " @BBL A2L", nullptr},
            {"H2S", 340, 320, 340, 1, "0.20mm Standard @BBL H2S", " @BBL H2S", " @BBL H2S 0.4 nozzle"},
            {"H2D", 350, 320, 325, 2, "0.20mm Standard @BBL H2D", " @BBL H2D", " @BBL H2D"},
            {"H2D Pro", 350, 320, 325, 2, "0.20mm Standard @BBL H2DP", " @BBL H2DP", " @BBL H2DP"},
            {"H2C", 330, 320, 325, 2, "0.20mm Standard @BBL H2C", " @BBL H2C 0.4 nozzle", " @BBL H2C 0.4 nozzle"},
            {"H3C", 330, 320, 325, 1, "0.20mm Standard @BBL H3C", " @BBL H3C", " @BBL H3C 0.4 nozzle"},
        }};

        std::string Normalized(std::string_view name)
        {
            std::string out;
            for (const char c : name)
            {
                if (c != ' ' && c != '-' && c != '_')
                {
                    out += c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
                }
            }
            return out;
        }

        // The strings of `key`, a string or an array of strings. Empty without the key, or with escapes in it: none of
        // the values read here have any.
        std::vector<std::string> JsonStrings(const std::string &json, const std::string &key)
        {
            std::vector<std::string> values;
            auto at = json.find("\"" + key + "\"");
            if (at == std::string::npos)
            {
                return values;
            }
            at = json.find_first_not_of(" \t\r\n:", at + key.size() + 2);
            if (at == std::string::npos || (json[at] != '[' && json[at] != '"'))
            {
                return values;
            }
            const bool array = json[at] == '[';
            if (array)
            {
                ++at;
            }
            while ((at = json.find_first_not_of(" \t\r\n,", at)) != std::string::npos && json[at] == '"')
            {
                const auto end = json.find('"', at + 1);
                if (end == std::string::npos)
                {
                    break;
                }
                values.push_back(json.substr(at + 1, end - at - 1));
                if (values.back().find('\\') != std::string::npos)
                {
                    return {};
                }
                at = end + 1;
                if (!array)
                {
                    break;
                }
            }
            return values;
        }

        std::string Quoted(const std::string &value) { return "\"" + value + "\""; }

        std::string Quoted(const std::vector<std::string> &values)
        {
            std::string out = "[";
            for (const auto &value : values)
            {
                out += (out.size() > 1 ? ", " : "") + Quoted(value);
            }
            return out + "]";
        }

        std::string Number(double value)
        {
            char buffer[32];
            std::snprintf(buffer, sizeof(buffer), "%.0f", value);
            return buffer;
        }
    } // namespace

    std::span<const Printer> Printers() { return Table; }

    const Printer *FindPrinter(std::string_view name)
    {
        auto wanted = Normalized(name);
        if (wanted.starts_with("bambulab"))
        {
            wanted.erase(0, 8);
        }
        if (wanted == "x1c")
        {
            wanted = "x1carbon";
        }
        const auto found = std::ranges::find_if(Table, [&](const Printer &printer) { return Normalized(printer.name) == wanted; });
        return found == Table.end() ? nullptr : &*found;
    }

    std::string SettingsForPrinter(const Printer &printer, const std::optional<std::string> &source,
                                   const std::vector<Rgb> &palette, std::vector<std::string> &warnings)
    {
        const std::string model = std::string("Bambu Lab ") + printer.name;
        std::vector<std::string> colors, materials;
        if (source)
        {
            const auto sourceModel = JsonStrings(*source, "printer_model");
            if (!sourceModel.empty() && sourceModel.front() == model)
            {
                return *source;
            }
            colors = JsonStrings(*source, "filament_colour");
            materials = JsonStrings(*source, "filament_type");
        }
        if (colors.empty())
        {
            for (const auto &color : palette)
            {
                colors.push_back(ToHex(color));
            }
            materials.clear();
        }
        const auto count = colors.size();
        materials.resize(count, "PLA");

        std::vector<std::string> presets;
        for (auto &material : materials)
        {
            const bool hot = material == "ABS" || material == "ASA";
            if (!(material == "PLA" || material == "PETG" || material == "TPU" || (hot && printer.hotFilament)))
            {
                const auto warning = "The output for the " + std::string(printer.name) + " has Generic PLA instead of " +
                                     material + ": choose the filament in the slicer.";
                if (std::ranges::find(warnings, warning) == warnings.end())
                {
                    warnings.push_back(warning);
                }
                material = "PLA";
            }
            presets.push_back("Generic " + material + (material == "ABS" || material == "ASA" ? printer.hotFilament : printer.filament));
        }

        // Bambu Studio fills in everything that is not listed in different_settings_to_system from its own presets
        // with the names given here. Per filament lists are cut to the length of filament_diameter.
        const auto width = Number(printer.width), depth = Number(printer.depth);
        const auto each = [&](const char *value) { return Quoted(std::vector<std::string>(count, value)); };
        const auto perExtruder = [&](const char *value)
        { return Quoted(std::vector<std::string>(static_cast<std::size_t>(printer.extruders), value)); };
        const auto perPreset = Quoted(std::vector<std::string>(count + 2, ""));
        std::vector<std::string> indices;
        for (std::size_t index = 0; index < count; ++index)
        {
            indices.push_back(std::to_string(index + 1));
        }
        // Bambu Studio's defaults for changing colors (mm^3): without them it would not purge at all.
        std::vector<std::string> flush;
        for (std::size_t index = 0; index < count * count * static_cast<std::size_t>(printer.extruders); ++index)
        {
            flush.push_back(index / count % count == index % count ? "0" : "280");
        }
        std::string json = "{\n";
        const auto add = [&](const char *key, const std::string &value)
        { json += (json.size() > 2 ? ",\n    " : "    ") + Quoted(std::string(key)) + ": " + value; };
        const auto bedType = source ? JsonStrings(*source, "curr_bed_type") : std::vector<std::string>{};
        if (!bedType.empty())
        {
            add("curr_bed_type", Quoted(bedType.front()));
        }
        add("different_settings_to_system", perPreset);
        add("extruder_type", perExtruder("Direct Drive"));
        add("filament_colour", Quoted(colors));
        add("filament_diameter", each("1.75"));
        add("filament_extruder_variant", each("Direct Drive Standard"));
        add("filament_self_index", Quoted(indices));
        add("filament_settings_id", Quoted(presets));
        add("filament_type", Quoted(materials));
        add("flush_multiplier", perExtruder("1"));
        add("flush_volumes_matrix", Quoted(flush));
        add("flush_volumes_vector", Quoted(std::vector<std::string>(count * 2, "140")));
        add("from", Quoted(std::string("project")));
        add("inherits_group", perPreset);
        add("name", Quoted(std::string("project_settings")));
        add("nozzle_diameter", perExtruder("0.4"));
        add("print_settings_id", Quoted(std::string(printer.process)));
        add("printable_area", Quoted({"0x0", width + "x0", width + "x" + depth, "0x" + depth}));
        add("printable_height", Quoted(Number(printer.height)));
        add("printer_model", Quoted(model));
        add("printer_settings_id", Quoted(model + " 0.4 nozzle"));
        add("printer_technology", Quoted(std::string("FFF")));
        add("printer_variant", Quoted(std::string("0.4")));
        add("single_extruder_multi_material", Quoted(std::string("1")));
        add("version", Quoted(std::string("02.06.00.51")));
        return json + "\n}\n";
    }
} // namespace mfa::split
