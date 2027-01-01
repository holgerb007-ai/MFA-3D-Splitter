// Writes small Bambu Studio style painted projects and reads their colors back.
#include "split/ColorInput.hpp"

#include <zip.h>

#include <filesystem>
#include <functional>
#include <iostream>
#include <string>
#include <utility>

namespace
{
    int failures = 0;

    void Check(bool ok, const std::string &what, std::size_t value)
    {
        std::cout << (ok ? "  ok    " : "  FAIL  ") << what << " (" << value << ")\n";
        failures += ok ? 0 : 1;
    }

    constexpr int Side = 100; // a sheet of 2 * Side * Side triangles

    // Loads a sheet whose triangles carry the given paint codes, in a project with a white and a red filament.
    mfa::split::ColorInputReport Load(const std::function<std::string(int)> &paint, std::size_t &colors)
    {
        std::string model = R"(<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources>
<object id="1" type="model"><mesh><vertices>)";
        for (int y = 0; y <= Side; ++y)
        {
            for (int x = 0; x <= Side; ++x)
            {
                model += "<vertex x=\"" + std::to_string(x) + "\" y=\"" + std::to_string(y) + "\" z=\"0\"/>";
            }
        }
        model += "</vertices><triangles>";
        int count = 0;
        const auto add = [&](int a, int b, int c)
        {
            model += "<triangle v1=\"" + std::to_string(a) + "\" v2=\"" + std::to_string(b) + "\" v3=\"" +
                     std::to_string(c) + "\" paint_color=\"" + paint(count++) + "\"/>";
        };
        for (int y = 0; y < Side; ++y)
        {
            for (int x = 0; x < Side; ++x)
            {
                const int a = y * (Side + 1) + x;
                add(a, a + 1, a + Side + 2);
                add(a, a + Side + 2, a + Side + 1);
            }
        }
        model += "</triangles></mesh></object></resources><build><item objectid=\"1\"/></build></model>";

        const std::pair<const char *, std::string> files[] = {
            {"[Content_Types].xml",
             R"(<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>)"},
            {"_rels/.rels",
             R"(<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>)"},
            {"3D/3dmodel.model", model},
            {"Metadata/project_settings.config", R"({"filament_colour": ["#FFFFFF", "#C12E1F"]})"}};
        const auto path = std::filesystem::temp_directory_path() / "mfa_split_paint_test.3mf";
        zip_t *archive = zip_open(path.string().c_str(), ZIP_CREATE | ZIP_TRUNCATE, nullptr);
        for (const auto &[name, text] : files)
        {
            zip_file_add(archive, name, zip_source_buffer(archive, text.data(), text.size(), 0), ZIP_FL_OVERWRITE);
        }
        Check(archive != nullptr && zip_close(archive) == 0, "wrote the project", model.size());

        mfa::split::ColorInputReport report;
        colors = mfa::split::LoadLabeledMesh(path, 6.0, report).palette.size();
        std::filesystem::remove(path);
        return report;
    }
} // namespace

int main()
{
    std::size_t colors = 0;

    // Every triangle is split in four, two levels deep, in a pattern of its own: 16 leaves of white (4) or red (8).
    const auto many = Load(
        [](int triangle)
        {
            std::string code;
            for (int child = 0; child < 4; ++child)
            {
                for (int leaf = 0; leaf < 4; ++leaf)
                {
                    code += (triangle >> (4 * child + leaf)) & 1 ? '8' : '4';
                }
                code += '3';
            }
            return code + '3';
        },
        colors);
    Check(many.source == "Bambu/Orca paint" && colors == 2, "thousands of different paint codes: colors", colors);
    Check(many.unknownPaintTriangles == 0, "all of them readable", many.unknownPaintTriangles);

    // Filament 12 is not in the project, and "F" is not a valid code.
    const auto stale = Load([](int i) { return i % 10 == 0 ? "9C" : i % 10 == 1 ? "F" : i % 2 ? "4" : "8"; }, colors);
    Check(stale.source == "Bambu/Orca paint" && colors == 2, "some unreadable paint: colors", colors);
    Check(stale.unknownPaintTriangles == 2 * Side * Side / 5, "counted", stale.unknownPaintTriangles);
    return failures == 0 ? 0 : 1;
}
