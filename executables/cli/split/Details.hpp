#pragma once

#include "PartExtraction.hpp"

#include <cstddef>
#include <vector>

namespace mfa::split
{
    // Off by default: the parts then stay as they were cut.
    struct DetailOptions
    {
        bool enabled = false;
        double maxWidth = 3.5;     // mm, how wide the strokes of a detail may be; broader ones print well where they are
        double minArea = 4.0;      // mm^2 of outer surface; less cannot be handled
        double minThickness = 0.8; // mm, what a detail has to be to be printed and glued
        double maxThickness = 12.0;
    };

    struct DetailReport
    {
        std::size_t separated = 0;
    };

    // Finds the fine islands of a part, such as the letter on a cap that stands free in the recess for the disc around
    // it: small patches of outer surface with other colors all around them, on top of a thin column. Each one is cut off
    // with a plane at the foot of its column and becomes a part of its own, right after the one it came from, with
    // Part::detailUp set. Printed lying on that plane it needs no supports.
    // `whole` is the solid the parts were cut from (PartReport::solid).
    void SeparateDetails(std::vector<Part> &parts, const manifold::Manifold &whole, int surfaceId,
                         const DetailOptions &options, DetailReport &report, const LogFunction &log);
} // namespace mfa::split
