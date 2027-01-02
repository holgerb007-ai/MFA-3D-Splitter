#pragma once

#include "Joints.hpp"
#include "Layout.hpp"

#include <filesystem>
#include <vector>

namespace mfa::split
{
    struct FitTestOptions
    {
        std::filesystem::path output;
        std::vector<double> clearances{0.10, 0.15, 0.20, 0.25, 0.30}; // mm, one pocket each
        JointOptions jointOptions;   // pegSize, pegLength and pocketWall, the same as for a split
        LayoutOptions layoutOptions; // printer
    };

    struct FitTestResult
    {
        std::vector<Part> parts; // the bar with the marked pockets, then the two handles with a peg each
        Layout layout;
    };

    // Writes a small plate to print once per filament: a bar with one pocket per clearance, each marked with its
    // value, and two handles with a peg. The clearance whose pocket holds the peg well is the one to split with.
    FitTestResult WriteFitTest(const FitTestOptions &options);

} // namespace mfa::split
