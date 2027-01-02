#pragma once

#include "Geometry.hpp"
#include "Joints.hpp"
#include "Layout.hpp"
#include "PartExtraction.hpp"

#include <filesystem>
#include <string>
#include <vector>

namespace mfa::split
{
    // Writes how to put the model together: one HTML page, pictures included, that any browser shows and prints. It
    // starts with the base and has one picture per part that shows where the part comes from. `joints` must have run
    // (see JointOptions::IsEnabled), its steps are the order.
    void WriteBuildGuide(const std::filesystem::path &path, const std::vector<Part> &parts,
                         const std::vector<Rgb> &palette, const JointReport &joints, const Layout &layout,
                         const std::string &name);

    // "model_split.3mf" -> "model_split_guide.html", in the same folder.
    std::filesystem::path BuildGuidePath(const std::filesystem::path &output);

} // namespace mfa::split
