#include "Details.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <numeric>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>

namespace mfa::split
{
    namespace
    {
        Vec3 Normalized(const Vec3 &v)
        {
            const double length = Length(v);
            return length > 0.0 ? Scale(v, 1.0 / length) : Vec3{0, 0, 0};
        }

        // A connected patch of a part's outer surface.
        struct Patch
        {
            double area = 0.0;
            double rim = 0.0;       // mm, length of its border
            Vec3 facing{0, 0, 0};   // area-weighted sum of its normals
            std::vector<Vec3> points;

            // How wide the strokes are that make it up: exact for a long strip.
            [[nodiscard]] double Width() const { return rim > 0.0 ? 2.0 * area / rim : 1e9; }
        };

        std::vector<Patch> OuterPatches(const manifold::Manifold &solid, int surfaceId)
        {
            const auto mesh = solid.GetMeshGL64();
            std::vector<Vec3> positions(mesh.NumVert());
            for (std::size_t vertex = 0; vertex < positions.size(); ++vertex)
            {
                const auto *xyz = &mesh.vertProperties[vertex * mesh.numProp];
                positions[vertex] = {xyz[0], xyz[1], xyz[2]};
            }
            std::vector<Triangle> triangles;
            for (std::size_t run = 0; run + 1 < mesh.runIndex.size(); ++run)
            {
                if (static_cast<int>(mesh.runOriginalID[run]) != surfaceId)
                {
                    continue;
                }
                for (auto corner = mesh.runIndex[run]; corner + 2 < mesh.runIndex[run + 1]; corner += 3)
                {
                    triangles.push_back({static_cast<std::uint32_t>(mesh.triVerts[corner]),
                                         static_cast<std::uint32_t>(mesh.triVerts[corner + 1]),
                                         static_cast<std::uint32_t>(mesh.triVerts[corner + 2])});
                }
            }

            // Patches are joined along edges; a border edge has one outer triangle.
            std::vector<std::size_t> parent(triangles.size());
            std::iota(parent.begin(), parent.end(), std::size_t{0});
            const auto find = [&](std::size_t index)
            {
                while (parent[index] != index)
                {
                    index = parent[index] = parent[parent[index]];
                }
                return index;
            };
            std::unordered_map<std::uint64_t, std::pair<std::size_t, int>> edges;
            const auto key = [](std::uint32_t a, std::uint32_t b)
            { return (std::uint64_t{(std::min)(a, b)} << 32) | (std::max)(a, b); };
            for (std::size_t triangle = 0; triangle < triangles.size(); ++triangle)
            {
                for (int corner = 0; corner < 3; ++corner)
                {
                    auto [edge, fresh] = edges.try_emplace(
                        key(triangles[triangle][corner], triangles[triangle][(corner + 1) % 3]), triangle, 0);
                    ++edge->second.second;
                    if (!fresh)
                    {
                        parent[find(triangle)] = find(edge->second.first);
                    }
                }
            }
            std::unordered_map<std::size_t, std::size_t> indexOf;
            std::vector<Patch> patches;
            for (std::size_t triangle = 0; triangle < triangles.size(); ++triangle)
            {
                const auto [found, fresh] = indexOf.try_emplace(find(triangle), patches.size());
                if (fresh)
                {
                    patches.emplace_back();
                }
                auto &patch = patches[found->second];
                const auto area = Scale(AreaVector(positions, triangles[triangle]), 0.5);
                patch.area += Length(area);
                patch.facing = Add(patch.facing, area);
                for (int corner = 0; corner < 3; ++corner)
                {
                    const auto a = triangles[triangle][corner], b = triangles[triangle][(corner + 1) % 3];
                    patch.points.push_back(positions[a]);
                    if (edges.at(key(a, b)).second == 1)
                    {
                        patch.rim += Length(Sub(positions[a], positions[b]));
                    }
                }
            }
            return patches;
        }

        double OuterArea(const std::vector<Patch> &patches)
        {
            return std::accumulate(patches.begin(), patches.end(), 0.0,
                                   [](double sum, const Patch &patch) { return sum + patch.area; });
        }

        manifold::vec3 ToManifold(const Vec3 &v) { return {v[0], v[1], v[2]}; }

        // The rotation that turns a unit vector to +Z, as rows.
        std::array<Vec3, 3> Upright(const Vec3 &up)
        {
            const auto side = std::abs(up[2]) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
            const auto x = Normalized(Cross(side, up));
            return {x, Cross(up, x), up};
        }

        manifold::mat3x4 Matrix(const std::array<Vec3, 3> &rows)
        {
            return {{rows[0][0], rows[1][0], rows[2][0]},
                    {rows[0][1], rows[1][1], rows[2][1]},
                    {rows[0][2], rows[1][2], rows[2][2]},
                    {0.0, 0.0, 0.0}};
        }

        // A connected area at one height, with its holes.
        struct Outline
        {
            manifold::Polygons loops; // the outer one first
            double area = 0.0;
            double rim = 0.0;
            Bounds box;
        };

        bool Contains(const manifold::Polygons &loops, double x, double y)
        {
            bool inside = false;
            for (const auto &loop : loops)
            {
                for (std::size_t index = 0; index < loop.size(); ++index)
                {
                    const auto &a = loop[index], &b = loop[(index + 1) % loop.size()];
                    if ((a.y > y) != (b.y > y) && x < a.x + (b.x - a.x) * (y - a.y) / (b.y - a.y))
                    {
                        inside = !inside;
                    }
                }
            }
            return inside;
        }

        std::vector<Outline> Outlines(const manifold::Polygons &loops)
        {
            std::vector<Outline> outlines, holes;
            for (const auto &loop : loops)
            {
                Outline outline;
                outline.loops.push_back(loop);
                for (std::size_t index = 0; index < loop.size(); ++index)
                {
                    const auto &a = loop[index], &b = loop[(index + 1) % loop.size()];
                    outline.area += 0.5 * (a.x * b.y - a.y * b.x);
                    outline.rim += std::hypot(b.x - a.x, b.y - a.y);
                    outline.box.Add({a.x, a.y, 0.0});
                }
                (outline.area > 0.0 ? outlines : holes).push_back(std::move(outline));
            }
            for (auto &hole : holes)
            {
                Outline *around = nullptr;
                for (auto &outline : outlines)
                {
                    if (Contains({outline.loops.front()}, hole.loops[0][0].x, hole.loops[0][0].y) &&
                        (around == nullptr || Length(outline.box.Size()) < Length(around->box.Size())))
                    {
                        around = &outline;
                    }
                }
                if (around != nullptr)
                {
                    around->loops.push_back(std::move(hole.loops[0]));
                    around->area += hole.area;
                    around->rim += hole.rim;
                }
            }
            return outlines;
        }

        // The share of an outline that has one of the others right next to it.
        double Enclosed(const Outline &outline, const std::vector<manifold::Polygons> &others)
        {
            constexpr double Reach = 0.25, Step = 0.2; // mm
            double enclosed = 0.0;
            for (const auto &loop : outline.loops)
            {
                for (std::size_t index = 0; index < loop.size(); ++index)
                {
                    const auto &a = loop[index], &b = loop[(index + 1) % loop.size()];
                    const double dx = b.x - a.x, dy = b.y - a.y, length = std::hypot(dx, dy);
                    if (!(length > 0.0))
                    {
                        continue;
                    }
                    const int count = static_cast<int>(length / Step) + 1;
                    for (int k = 0; k < count; ++k)
                    {
                        const double t = (k + 0.5) / count;
                        // Solid lies to the left of every loop.
                        const double x = a.x + t * dx + Reach * dy / length, y = a.y + t * dy - Reach * dx / length;
                        if (std::any_of(others.begin(), others.end(),
                                        [&](const auto &loops) { return Contains(loops, x, y); }))
                        {
                            enclosed += length / count;
                        }
                    }
                }
            }
            return outline.rim > 0.0 ? enclosed / outline.rim : 0.0;
        }

        // Where to look for details: a small area of the surface and the way it faces.
        struct Spot
        {
            Vec3 up{0, 0, 1};
            std::vector<Vec3> points;
        };

        struct Found
        {
            std::size_t part = 0;
            Vec3 up{0, 0, 1};
            double foot = 0.0;    // where the plane is that it is cut off with, along `up`
            Vec3 middle{0, 0, 0}; // of the box around it, standing upright
        };

        constexpr double Around = 3.0; // mm looked at around a spot

        // The details of the parts at one spot: what stands out above a plane, is narrow there, does not widen toward
        // its foot and has other colors around it. The lowest plane that still separates it is taken.
        std::vector<Found> Search(const Spot &spot, const std::vector<Part> &parts, const DetailOptions &options)
        {
            const auto rows = Upright(spot.up);
            Bounds box;
            for (const auto &point : spot.points)
            {
                box.Add({Dot(rows[0], point), Dot(rows[1], point), Dot(rows[2], point)});
            }
            for (int axis = 0; axis < 3; ++axis)
            {
                box.min[axis] -= Around;
                box.max[axis] += Around;
            }
            const auto crop = manifold::Manifold::Cube(ToManifold(box.Size())).Translate(ToManifold(box.min));
            std::vector<manifold::Manifold> near(parts.size());
            for (std::size_t part = 0; part < parts.size(); ++part)
            {
                const auto turned = parts[part].solid.Transform(Matrix(rows));
                if (turned.BoundingBox().DoesOverlap(crop.BoundingBox()))
                {
                    near[part] = turned ^ crop;
                }
            }

            constexpr double Step = 0.1;      // mm
            constexpr int Above = 5;          // steps up, where the foot is compared with what stands on it
            constexpr double Widening = 1.05; // a cone carries itself; a letter does not widen
            const int levels = static_cast<int>((box.max[2] - Around - box.min[2]) / Step);
            const auto heightOf = [&](int level) { return box.min[2] + level * Step; };
            const auto overlap = [](const Bounds &a, const Bounds &b)
            {
                return a.min[0] < b.max[0] && b.min[0] < a.max[0] && a.min[1] < b.max[1] && b.min[1] < a.max[1];
            };
            const auto inside = [&](double minX, double minY, double maxX, double maxY)
            {
                constexpr double Edge = 0.01;
                return minX > box.min[0] + Edge && minY > box.min[1] + Edge && maxX < box.max[0] - Edge &&
                       maxY < box.max[1] - Edge;
            };

            std::vector<std::vector<std::optional<manifold::Polygons>>> slices(parts.size());
            const auto sliceOf = [&](std::size_t part, int level) -> const manifold::Polygons &
            {
                slices[part].resize(static_cast<std::size_t>((std::max)(levels, 0) + Above + 1));
                auto &slice = slices[part][static_cast<std::size_t>(level)];
                if (!slice)
                {
                    slice = near[part].Slice(heightOf(level) + 0.01);
                }
                return *slice;
            };

            std::vector<Found> found;
            for (std::size_t part = 0; part < parts.size(); ++part)
            {
                if (near[part].IsEmpty() || parts[part].IsDetail())
                {
                    continue;
                }
                std::vector<Bounds> taken;
                for (int level = 1; level < levels; ++level)
                {
                    for (const auto &outline : Outlines(sliceOf(part, level)))
                    {
                        const auto &size = outline.box;
                        if (outline.area < options.minArea || 2.0 * outline.area > options.maxWidth * outline.rim ||
                            !inside(size.min[0], size.min[1], size.max[0], size.max[1]) ||
                            std::any_of(taken.begin(), taken.end(),
                                        [&](const auto &other) { return overlap(other, size); }))
                        {
                            continue;
                        }
                        double higher = 0.0;
                        for (const auto &other : Outlines(sliceOf(part, level + Above)))
                        {
                            higher += overlap(other.box, size) ? other.area : 0.0;
                        }
                        if (outline.area > Widening * higher)
                        {
                            continue;
                        }
                        std::vector<manifold::Polygons> others;
                        for (std::size_t other = 0; other < parts.size(); ++other)
                        {
                            if (other != part && !near[other].IsEmpty())
                            {
                                others.push_back(sliceOf(other, level));
                            }
                        }
                        if (Enclosed(outline, others) < 0.7)
                        {
                            continue;
                        }

                        // Is it free of the rest everywhere above the plane?
                        const double foot = heightOf(level);
                        const auto x = outline.loops[0][0].x, y = outline.loops[0][0].y;
                        for (const auto &piece : near[part].TrimByPlane({0, 0, 1}, foot).Decompose())
                        {
                            const auto whole = piece.BoundingBox();
                            if (whole.min.z > foot + 0.005 || whole.min.x > x || whole.max.x < x || whole.min.y > y ||
                                whole.max.y < y || !inside(whole.min.x, whole.min.y, whole.max.x, whole.max.y) ||
                                whole.max.z > box.max[2] - 0.01 || whole.max.z - foot > options.maxThickness)
                            {
                                continue;
                            }
                            const double volume = piece.Volume();
                            if (volume < options.minThickness * outline.area)
                            {
                                continue;
                            }
                            const Bounds footprint{{whole.min.x, whole.min.y, 0.0}, {whole.max.x, whole.max.y, 0.0}};
                            taken.push_back(footprint);
                            // A part that is a detail as a whole needs no cut, not higher up either.
                            if (volume > 0.25 * parts[part].volume)
                            {
                                break;
                            }
                            const auto middle = whole.Center();
                            found.push_back({part, spot.up, foot, {middle.x, middle.y, middle.z}});
                            break;
                        }
                    }
                }
            }
            return found;
        }

        // The detail and the rest of its part, or nothing when it does not come off cleanly.
        std::optional<std::pair<manifold::Manifold, manifold::Manifold>> CutOff(const Found &found,
                                                                                const manifold::Manifold &solid)
        {
            const auto rows = Upright(found.up);
            std::optional<manifold::Manifold> detail;
            double nearest = 0.5; // mm
            for (auto &piece : solid.TrimByPlane(ToManifold(found.up), found.foot).Decompose())
            {
                const auto middle = piece.Transform(Matrix(rows)).BoundingBox().Center();
                const double distance = Length(Sub({middle.x, middle.y, middle.z}, found.middle));
                if (distance < nearest)
                {
                    nearest = distance;
                    detail = std::move(piece);
                }
            }
            if (!detail)
            {
                return std::nullopt;
            }
            // Crumbs of a few thousandths of a mm^3 can come off where the surfaces meet.
            std::vector<manifold::Manifold> rest;
            for (auto &piece : (solid - *detail).Decompose())
            {
                if (piece.Volume() > 0.01)
                {
                    rest.push_back(std::move(piece));
                }
            }
            if (rest.size() != 1)
            {
                return std::nullopt;
            }
            return std::pair{std::move(*detail), std::move(rest.front())};
        }

        // What is left below the detail is a thin stub, in a recess of its part and in a hole of the part around it. It
        // prints no better than the detail did, so it goes to the part around: that gets a closed face to glue the
        // detail to, and the recess gets an even floor.
        bool FillBelow(std::vector<Part> &parts, std::size_t from, const manifold::Manifold &rest,
                       const manifold::Manifold &whole, const Vec3 &up, double foot, const manifold::Manifold &detail)
        {
            constexpr double Step = 0.1, MaxDepth = 6.0, MinDepth = 0.3, Overlap = 0.4, Coarse = 0.25; // mm
            const auto turn = Matrix(Upright(up));
            const auto sole = detail.Transform(turn).Slice(foot + 0.01);
            auto outlines = Outlines(sole);
            if (outlines.empty())
            {
                return false;
            }
            // Specks beside the sole do not count.
            std::iter_swap(outlines.begin(), std::max_element(outlines.begin(), outlines.end(), [](const auto &a, const auto &b)
                                                              { return a.area < b.area; }));
            auto box = outlines[0].box;
            box.Add({box.min[0] - 1.0, box.min[1] - 1.0, foot - MaxDepth});
            box.Add({box.max[0] + 1.0, box.max[1] + 1.0, foot});
            box.max[2] = foot;
            const auto crop = manifold::Manifold::Cube(ToManifold(box.Size())).Translate(ToManifold(box.min));
            std::vector<manifold::Manifold> near(parts.size());
            for (std::size_t part = 0; part < parts.size(); ++part)
            {
                const auto turned = parts[part].solid.Transform(turn);
                if (part != from && turned.BoundingBox().DoesOverlap(crop.BoundingBox()))
                {
                    near[part] = turned ^ crop;
                }
            }

            // Down to where the part itself is around more than half of it.
            std::vector<double> around(parts.size(), 0.0);
            double depth = 0.0;
            while (depth + Step <= MaxDepth)
            {
                double enclosed = 0.0;
                for (std::size_t part = 0; part < parts.size(); ++part)
                {
                    if (!near[part].IsEmpty())
                    {
                        const double share = Enclosed(outlines[0], {near[part].Slice(foot - depth - Step)});
                        around[part] += share;
                        enclosed += share;
                    }
                }
                if (enclosed < 0.5)
                {
                    break;
                }
                depth += Step;
            }
            const auto to = static_cast<std::size_t>(std::max_element(around.begin(), around.end()) - around.begin());
            if (depth < MinDepth || around[to] <= 0.0)
            {
                return false;
            }

            // A little wider than the sole, as the stub is not straight. A coarse outline is enough and keeps the walls
            // simple.
            manifold::Polygons coarse;
            for (const auto &loop : outlines[0].loops)
            {
                manifold::SimplePolygon points;
                for (const auto &point : loop)
                {
                    if (points.empty() || (std::hypot(point.x - points.back().x, point.y - points.back().y) > Coarse &&
                                           std::hypot(point.x - points[0].x, point.y - points[0].y) > Coarse))
                    {
                        points.push_back(point);
                    }
                }
                if (points.size() > 2)
                {
                    coarse.push_back(std::move(points));
                }
            }
            const auto column = manifold::Manifold::Extrude(coarse, depth).Translate({0.0, 0.0, foot - depth});
            std::vector<manifold::Manifold> columns{column};
            constexpr int Directions = 12;
            for (int index = 0; index < Directions; ++index)
            {
                const double angle = 2.0 * 3.14159265358979323846 * index / Directions;
                columns.push_back(column.Translate({Overlap * std::cos(angle), Overlap * std::sin(angle), 0.0}));
            }
            const auto rows = Upright(up);
            const manifold::mat3x4 back{{rows[0][0], rows[0][1], rows[0][2]},
                                        {rows[1][0], rows[1][1], rows[1][2]},
                                        {rows[2][0], rows[2][1], rows[2][2]},
                                        {0.0, 0.0, 0.0}};
            const auto tool = manifold::Manifold::BatchBoolean(columns, manifold::OpType::Add).Transform(back);

            // Flakes that come loose go along with the stub.
            auto pieces = (rest - tool).Decompose();
            if (pieces.empty())
            {
                return false;
            }
            std::iter_swap(pieces.begin(),
                           std::max_element(pieces.begin(), pieces.end(),
                                            [](const auto &a, const auto &b) { return a.Volume() < b.Volume(); }));
            double loose = 0.0;
            for (std::size_t index = 1; index < pieces.size(); ++index)
            {
                loose += pieces[index].Volume();
            }
            const auto &kept = pieces.front();

            // The part around it is cut anew out of the whole solid, as what the others leave. Joining the stub to it
            // would leave a seam inside that the clearance takes for walls.
            constexpr double Margin = 0.5; // mm
            const auto old = parts[to].solid.BoundingBox();
            auto left = whole ^ manifold::Manifold::Cube(old.Size() + 2.0 * Margin).Translate(old.min - Margin);
            left = left - detail - kept;
            for (std::size_t part = 0; part < parts.size(); ++part)
            {
                if (part != from && part != to && parts[part].solid.BoundingBox().DoesOverlap(left.BoundingBox()))
                {
                    left = left - parts[part].solid;
                }
            }
            auto grown = left.Decompose();
            if (grown.empty())
            {
                return false;
            }
            std::iter_swap(grown.begin(), std::max_element(grown.begin(), grown.end(), [](const auto &a, const auto &b)
                                                           { return a.Volume() < b.Volume(); }));
            // It has to be what it was, and the stub.
            const double expected = parts[to].solid.Volume() + rest.Volume() - kept.Volume();
            if (loose > 2.0 || std::abs(grown.front().Volume() - expected) > 0.5)
            {
                return false;
            }
            parts[from].solid = kept;
            parts[to].solid = grown.front();
            parts[to].volume = parts[to].solid.Volume();
            if (parts[to].volume < 0.25 * parts[from].volume)
            {
                parts[to].wayOut = up; // an inlay, like the detail on it
            }
            return true;
        }

        // The spot of a detail that was found, facing the way its top does.
        Spot TopOf(const manifold::Manifold &detail, const Vec3 &up, int surfaceId)
        {
            constexpr double MaxTilt = 0.45; // about 25 degrees
            Spot spot{{0, 0, 0}, {}};
            for (const auto &patch : OuterPatches(detail, surfaceId))
            {
                for (std::size_t corner = 0; corner + 2 < patch.points.size(); corner += 3)
                {
                    const auto &a = patch.points[corner];
                    const auto area = Cross(Sub(patch.points[corner + 1], a), Sub(patch.points[corner + 2], a));
                    if (Dot(area, up) > std::cos(MaxTilt) * Length(area))
                    {
                        spot.up = Add(spot.up, area);
                    }
                }
                spot.points.insert(spot.points.end(), patch.points.begin(), patch.points.end());
            }
            spot.up = Length(spot.up) > 0.0 ? Normalized(spot.up) : up;
            return spot;
        }

        // A detail stands in a small part around it, or it is an island in the outer surface of its own part.
        std::vector<Spot> FindSpots(const std::vector<Part> &parts, int surfaceId, const DetailOptions &options)
        {
            constexpr double MaxSize = 60.0; // mm
            std::vector<Spot> spots;
            const auto add = [&](const std::vector<const Patch *> &patches, double minFlat)
            {
                Spot spot{{0, 0, 0}, {}};
                double area = 0.0;
                Bounds box;
                for (const auto *patch : patches)
                {
                    area += patch->area;
                    spot.up = Add(spot.up, patch->facing);
                    for (const auto &point : patch->points)
                    {
                        box.Add(point);
                        spot.points.push_back(point);
                    }
                }
                if (area >= options.minArea && Length(spot.up) >= minFlat * area && Length(box.Size()) < MaxSize)
                {
                    spot.up = Normalized(spot.up);
                    spots.push_back(std::move(spot));
                }
            };
            for (const auto &part : parts)
            {
                const auto patches = OuterPatches(part.solid, surfaceId);
                std::vector<const Patch *> all;
                const Patch *largest = nullptr;
                for (const auto &patch : patches)
                {
                    all.push_back(&patch);
                    largest = largest == nullptr || patch.area > largest->area ? &patch : largest;
                }
                add(all, 0.5);
                for (const auto &patch : patches)
                {
                    if (&patch != largest && patch.Width() <= options.maxWidth)
                    {
                        add({&patch}, 0.7);
                    }
                }
            }
            return spots;
        }
    } // namespace

    void SeparateDetails(std::vector<Part> &parts, const manifold::Manifold &whole, int surfaceId,
                         const DetailOptions &options, DetailReport &report, const LogFunction &log)
    {
        if (!options.enabled || parts.size() < 2)
        {
            return;
        }
        for (const auto &spot : FindSpots(parts, surfaceId, options))
        {
            auto found = Search(spot, parts, options);
            // From the last part to the first: every detail goes in behind its part and moves the later ones.
            std::stable_sort(found.begin(), found.end(), [](const Found &a, const Found &b) { return a.part > b.part; });
            for (const auto &first : found)
            {
                auto cut = CutOff(first, parts[first.part].solid);
                if (!cut)
                {
                    continue;
                }
                // Once more, square to its top: that gives it an even thickness.
                auto up = first.up;
                double foot = first.foot;
                for (const auto &again : Search(TopOf(cut->first, first.up, surfaceId), parts, options))
                {
                    auto better = again.part == first.part ? CutOff(again, parts[again.part].solid) : std::nullopt;
                    if (better && (better->first ^ cut->first).Volume() > 0.5 * cut->first.Volume())
                    {
                        cut = std::move(better);
                        up = again.up;
                        foot = again.foot;
                        break;
                    }
                }
                auto &part = parts[first.part];
                Part detail;
                detail.label = part.label;
                detail.solid = std::move(cut->first);
                detail.volume = detail.solid.Volume();
                detail.surfaceArea = OuterArea(OuterPatches(detail.solid, surfaceId));
                detail.wayOut = detail.detailUp = up;
                part.solid = cut->second;
                const bool filled = FillBelow(parts, first.part, cut->second, whole, up, foot, detail.solid);
                part.volume = part.solid.Volume();
                part.surfaceArea -= detail.surfaceArea;
                if (log)
                {
                    log("  a detail of " + std::to_string(static_cast<int>(detail.volume + 0.5)) +
                        " mm^3 is a part of its own now" + (filled ? ", on a closed face" : ""));
                }
                parts.insert(parts.begin() + static_cast<std::ptrdiff_t>(first.part) + 1, std::move(detail));
                ++report.separated;
            }
        }
    }
} // namespace mfa::split
