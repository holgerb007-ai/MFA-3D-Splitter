#include "FitTest.hpp"

#include "Printers.hpp"
#include "ThreeMfWriter.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>

namespace mfa::split
{
    namespace
    {
        // Raised digits made of bars like those of a pocket calculator; 0.8 mm is two lines of a 0.4 mm nozzle.
        constexpr double DigitWidth = 2.8, DigitHeight = 5.0, Stroke = 0.8, DigitGap = 0.8, Raised = 0.6;

        manifold::Manifold Box(double x, double y, double z, double width, double depth, double height)
        {
            return manifold::Manifold::Cube({width, depth, height}).Translate({x, y, z});
        }

        // `text` of digits and points with its lower left corner at (x, y), standing on height z.
        void AddText(std::vector<manifold::Manifold> &solids, const std::string &text, double x, double y, double z)
        {
            // Bits: top, upper right, lower right, bottom, lower left, upper left, middle.
            constexpr unsigned Segments[10] = {0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f};
            constexpr double Sink = 0.2; // into the bar, so the digits are one piece with it
            const double right = DigitWidth - Stroke, middle = 0.5 * (DigitHeight - Stroke), top = DigitHeight - Stroke;
            const double tall = middle + Stroke;
            const double bars[7][4] = {{0, top, DigitWidth, Stroke},    {right, middle, Stroke, tall},
                                       {right, 0, Stroke, tall},        {0, 0, DigitWidth, Stroke},
                                       {0, 0, Stroke, tall},            {0, middle, Stroke, tall},
                                       {0, middle, DigitWidth, Stroke}};
            for (const char c : text)
            {
                if (c < '0' || c > '9')
                {
                    solids.push_back(Box(x, y, z - Sink, Stroke, Stroke, Raised + Sink));
                    x += Stroke + DigitGap;
                    continue;
                }
                for (int bar = 0; bar < 7; ++bar)
                {
                    if (Segments[c - '0'] >> bar & 1u)
                    {
                        solids.push_back(Box(x + bars[bar][0], y + bars[bar][1], z - Sink, bars[bar][2], bars[bar][3],
                                             Raised + Sink));
                    }
                }
                x += DigitWidth + DigitGap;
            }
        }
    } // namespace

    FitTestResult WriteFitTest(const FitTestOptions &options)
    {
        const auto &joints = options.jointOptions;
        if (options.clearances.empty())
        {
            throw std::runtime_error("The fit test needs at least one clearance");
        }
        const double widest = *std::max_element(options.clearances.begin(), options.clearances.end());
        const double wall = (std::max)(joints.pocketWall, 1.2), edge = 2.0;
        const double pocket = joints.pegSize + 2.0 * widest;
        const double textWidth = 3.0 * DigitWidth + Stroke + 3.0 * DigitGap;
        const double cell = (std::max)(textWidth, pocket) + 2.0 * edge;
        const double height = joints.pegLength + widest + wall;
        const double depth = edge + DigitHeight + edge + pocket + (std::max)(edge, wall);

        FitTestResult result;
        // The bar: pockets open at the top, each with its clearance written in front of it.
        std::vector<manifold::Manifold> bar{Box(0, 0, 0, cell * static_cast<double>(options.clearances.size()), depth,
                                                height)};
        for (std::size_t index = 0; index < options.clearances.size(); ++index)
        {
            const int hundredths = static_cast<int>(std::lround(options.clearances[index] * 100.0));
            const auto digits = std::to_string(1000 + hundredths % 1000);
            AddText(bar, digits.substr(1, 1) + "." + digits.substr(2),
                    cell * (static_cast<double>(index) + 0.5) - 0.5 * textWidth, edge, height);
        }
        auto solid = manifold::Manifold::BatchBoolean(bar, manifold::OpType::Add);
        for (std::size_t index = 0; index < options.clearances.size(); ++index)
        {
            solid -= PocketSolid({cell * (static_cast<double>(index) + 0.5), edge + DigitHeight + edge + 0.5 * pocket,
                                  height},
                                 {0, 0, -1}, joints.pegSize, joints.pegLength, options.clearances[index], 1.0);
        }
        const auto add = [&](const manifold::Manifold &piece)
        {
            result.parts.push_back({0, piece, piece.Volume(), piece.SurfaceArea()});
        };
        add(solid);

        // The handles: a block to hold, with the peg on top as it would stand on a part.
        const double block = joints.pegSize + 7.0, blockHeight = 8.0;
        for (int handle = 0; handle < 2; ++handle)
        {
            add(Box(0, 0, 0, block, block, blockHeight) +
                PegSolid({0.5 * block, 0.5 * block, blockHeight}, {0, 0, 1}, joints.pegSize, joints.pegLength, 1.0));
        }

        const std::vector<Rgb> palette{{0x8c, 0x96, 0xa5}};
        std::optional<std::string> settings;
        std::vector<std::string> warnings;
        if (!options.layoutOptions.printer.empty())
        {
            const auto *printer = FindPrinter(options.layoutOptions.printer);
            if (!printer)
            {
                throw std::runtime_error("Unknown printer: " + options.layoutOptions.printer);
            }
            settings = SettingsForPrinter(*printer, std::nullopt, palette, warnings);
        }
        LayoutOptions layout;
        layout.printer = options.layoutOptions.printer;
        result.layout = PlanLayout(result.parts, palette, ReadBedArea(settings), layout, -1);
        WriteSplitModel(options.output, result.parts, palette, "Fit test", settings, result.layout);
        return result;
    }

} // namespace mfa::split
