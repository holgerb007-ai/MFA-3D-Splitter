#include "Joints.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <sstream>
#include <unordered_map>
#include <utility>

namespace mfa::split
{
    namespace
    {
        constexpr double Pi = 3.14159265358979323846;
        constexpr std::size_t None = (std::numeric_limits<std::size_t>::max)();

        std::string Format(double value, int digits)
        {
            std::ostringstream stream;
            stream.setf(std::ios::fixed);
            stream.precision(digits);
            stream << value;
            return stream.str();
        }

        Vec3 Normalized(const Vec3 &v)
        {
            const double length = Length(v);
            return length > 0.0 ? Scale(v, 1.0 / length) : Vec3{0, 0, 0};
        }

        Vec3 Along(const Vec3 &point, const Vec3 &direction, double distance)
        {
            return Add(point, Scale(direction, distance));
        }

        // ------------------------------------------------------------------------------------------------------------
        // The parts' surfaces
        // ------------------------------------------------------------------------------------------------------------

        // One part's triangles, split into walls (made by a cutter) and the original outer surface.
        struct Surface
        {
            std::vector<Vec3> positions;
            std::vector<Triangle> triangles;
            std::vector<Vec3> normals; // unit, outward; zero for degenerate triangles
            std::vector<double> areas;
            std::vector<std::uint8_t> wall;
            double wallArea = 0.0;
        };

        Surface ReadSurface(const manifold::Manifold &solid, int surfaceId)
        {
            const auto mesh = solid.GetMeshGL64();
            Surface surface;
            surface.positions.resize(mesh.NumVert());
            for (std::size_t vertex = 0; vertex < surface.positions.size(); ++vertex)
            {
                const auto *xyz = &mesh.vertProperties[vertex * mesh.numProp];
                surface.positions[vertex] = {xyz[0], xyz[1], xyz[2]};
            }
            const std::size_t count = mesh.NumTri();
            surface.wall.assign(count, 0);
            for (std::size_t run = 0; run + 1 < mesh.runIndex.size(); ++run)
            {
                if (static_cast<int>(mesh.runOriginalID[run]) != surfaceId)
                {
                    std::fill(surface.wall.begin() + static_cast<std::ptrdiff_t>(mesh.runIndex[run] / 3),
                              surface.wall.begin() + static_cast<std::ptrdiff_t>(mesh.runIndex[run + 1] / 3),
                              std::uint8_t{1});
                }
            }
            surface.triangles.resize(count);
            surface.normals.resize(count);
            surface.areas.resize(count);
            for (std::size_t index = 0; index < count; ++index)
            {
                for (std::size_t corner = 0; corner < 3; ++corner)
                {
                    surface.triangles[index][corner] =
                        static_cast<std::uint32_t>(mesh.triVerts[index * 3 + corner]);
                }
                const auto area = AreaVector(surface.positions, surface.triangles[index]);
                surface.areas[index] = 0.5 * Length(area);
                surface.normals[index] = Normalized(area);
                surface.wallArea += surface.wall[index] ? surface.areas[index] : 0.0;
            }
            return surface;
        }

        // The closest point of a triangle, and the feature it lies on: 0-2 a corner, 3-5 the edge from corner
        // (feature - 3) to the next, 6 the inside. (Ericson, Real-Time Collision Detection, 5.1.5.)
        std::pair<Vec3, int> ClosestOnTriangle(const Vec3 &p, const Vec3 &a, const Vec3 &b, const Vec3 &c)
        {
            const auto ab = Sub(b, a), ac = Sub(c, a), ap = Sub(p, a);
            const double d1 = Dot(ab, ap), d2 = Dot(ac, ap);
            if (d1 <= 0.0 && d2 <= 0.0)
            {
                return {a, 0};
            }
            const auto bp = Sub(p, b);
            const double d3 = Dot(ab, bp), d4 = Dot(ac, bp);
            if (d3 >= 0.0 && d4 <= d3)
            {
                return {b, 1};
            }
            const double vc = d1 * d4 - d3 * d2;
            if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
            {
                return {Along(a, ab, d1 / (d1 - d3)), 3};
            }
            const auto cp = Sub(p, c);
            const double d5 = Dot(ab, cp), d6 = Dot(ac, cp);
            if (d6 >= 0.0 && d5 <= d6)
            {
                return {c, 2};
            }
            const double vb = d5 * d2 - d1 * d6;
            if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
            {
                return {Along(a, ac, d2 / (d2 - d6)), 5};
            }
            const double va = d3 * d6 - d5 * d4;
            if (va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0)
            {
                return {Along(b, Sub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6))), 4};
            }
            const double scale = 1.0 / (va + vb + vc);
            return {Add(a, Add(Scale(ab, vb * scale), Scale(ac, vc * scale))), 6};
        }

        // Finds the wall triangle closest to a point, up to a fixed distance away.
        class WallIndex
        {
        public:
            struct Hit
            {
                std::size_t surface = 0;
                std::size_t triangle = 0;
                int feature = 6;
                Vec3 point{0, 0, 0};
                double distance = 0.0;
            };

            WallIndex(std::vector<const Surface *> surfaces, double reach)
                : mSurfaces(std::move(surfaces)), mReach(reach)
            {
                for (const auto *surface : mSurfaces)
                {
                    ForEachWall(*surface, [&](std::size_t, const Bounds &box)
                                {
                                    mBounds.Add(box.min);
                                    mBounds.Add(box.max);
                                });
                }
                if (mBounds.IsEmpty())
                {
                    return;
                }
                const auto size = mBounds.Size();
                mCell = (std::max)(reach, (std::max)({size[0], size[1], size[2]}) / 256.0);
                for (int axis = 0; axis < 3; ++axis)
                {
                    // One empty cell all around, so a point within reach is always in the grid.
                    mDims[axis] = static_cast<int>(size[axis] / mCell) + 3;
                }
                const auto count = static_cast<std::size_t>(mDims[0]) * mDims[1] * mDims[2];
                mStart.assign(count + 1, 0);
                mNear.assign(count, 0);
                for (const bool fill : {false, true})
                {
                    if (fill)
                    {
                        std::partial_sum(mStart.begin(), mStart.end(), mStart.begin());
                        mItems.resize(mStart.back());
                    }
                    for (std::size_t s = 0; s < mSurfaces.size(); ++s)
                    {
                        ForEachWall(*mSurfaces[s],
                                    [&](std::size_t triangle, const Bounds &box)
                                    {
                                        ForEachCell(CellOf(box.min), CellOf(box.max),
                                                    [&](std::size_t cell)
                                                    {
                                                        // Counts first; then fills every cell from its end.
                                                        if (fill)
                                                        {
                                                            mItems[--mStart[cell]] = {
                                                                static_cast<std::uint32_t>(s),
                                                                static_cast<std::uint32_t>(triangle)};
                                                        }
                                                        else
                                                        {
                                                            ++mStart[cell];
                                                        }
                                                    });
                                    });
                    }
                }
                for (int z = 0; z < mDims[2]; ++z)
                {
                    for (int y = 0; y < mDims[1]; ++y)
                    {
                        for (int x = 0; x < mDims[0]; ++x)
                        {
                            const auto cell = Flat(x, y, z);
                            if (mStart[cell + 1] > mStart[cell])
                            {
                                ForEachCell({x - 1, y - 1, z - 1}, {x + 1, y + 1, z + 1},
                                            [&](std::size_t around) { mNear[around] = 1; });
                            }
                        }
                    }
                }
            }

            [[nodiscard]] const Bounds &Box() const { return mBounds; }

            // `accept(surface, triangle)` filters the candidates.
            template <typename Accept>
            std::optional<Hit> Nearest(const Vec3 &point, Accept accept) const
            {
                if (mBounds.IsEmpty())
                {
                    return std::nullopt;
                }
                const auto cell = CellOf(point);
                for (int axis = 0; axis < 3; ++axis)
                {
                    if (cell[axis] < 0 || cell[axis] >= mDims[axis])
                    {
                        return std::nullopt;
                    }
                }
                if (!mNear[Flat(cell[0], cell[1], cell[2])])
                {
                    return std::nullopt;
                }
                std::optional<Hit> best;
                double limit = mReach * mReach;
                ForEachCell({cell[0] - 1, cell[1] - 1, cell[2] - 1}, {cell[0] + 1, cell[1] + 1, cell[2] + 1},
                            [&](std::size_t around)
                            {
                                for (auto item = mStart[around]; item < mStart[around + 1]; ++item)
                                {
                                    const auto [s, t] = mItems[item];
                                    if (!accept(std::size_t{s}, std::size_t{t}))
                                    {
                                        continue;
                                    }
                                    const auto &surface = *mSurfaces[s];
                                    const auto &corners = surface.triangles[t];
                                    const auto [closest, feature] = ClosestOnTriangle(
                                        point, surface.positions[corners[0]], surface.positions[corners[1]],
                                        surface.positions[corners[2]]);
                                    const auto offset = Sub(point, closest);
                                    const double squared = Dot(offset, offset);
                                    if (squared < limit)
                                    {
                                        limit = squared;
                                        best = Hit{s, t, feature, closest, std::sqrt(squared)};
                                    }
                                }
                            });
                return best;
            }

        private:
            template <typename Visit>
            static void ForEachWall(const Surface &surface, Visit visit)
            {
                for (std::size_t triangle = 0; triangle < surface.triangles.size(); ++triangle)
                {
                    if (surface.wall[triangle] && surface.areas[triangle] > 0.0)
                    {
                        Bounds box;
                        for (const auto corner : surface.triangles[triangle])
                        {
                            box.Add(surface.positions[corner]);
                        }
                        visit(triangle, box);
                    }
                }
            }

            [[nodiscard]] std::array<int, 3> CellOf(const Vec3 &point) const
            {
                std::array<int, 3> cell{};
                for (int axis = 0; axis < 3; ++axis)
                {
                    cell[axis] = static_cast<int>(
                        std::floor((std::clamp)((point[axis] - mBounds.min[axis]) / mCell, -2.0, 1e6))) + 1;
                }
                return cell;
            }

            [[nodiscard]] std::size_t Flat(int x, int y, int z) const
            {
                return static_cast<std::size_t>(x) +
                       static_cast<std::size_t>(mDims[0]) *
                           (static_cast<std::size_t>(y) +
                            static_cast<std::size_t>(mDims[1]) * static_cast<std::size_t>(z));
            }

            template <typename Visit>
            void ForEachCell(const std::array<int, 3> &low, const std::array<int, 3> &high, Visit visit) const
            {
                for (int z = (std::max)(0, low[2]); z <= (std::min)(mDims[2] - 1, high[2]); ++z)
                {
                    for (int y = (std::max)(0, low[1]); y <= (std::min)(mDims[1] - 1, high[1]); ++y)
                    {
                        for (int x = (std::max)(0, low[0]); x <= (std::min)(mDims[0] - 1, high[0]); ++x)
                        {
                            visit(Flat(x, y, z));
                        }
                    }
                }
            }

            std::vector<const Surface *> mSurfaces;
            double mReach;
            double mCell = 1.0;
            Bounds mBounds;
            std::array<int, 3> mDims{0, 0, 0};
            std::vector<std::size_t> mStart;
            std::vector<std::pair<std::uint32_t, std::uint32_t>> mItems;
            std::vector<std::uint8_t> mNear; // a triangle is in this cell or next to it
        };

        // ------------------------------------------------------------------------------------------------------------
        // Clearance
        // ------------------------------------------------------------------------------------------------------------

        // Depth below a part's walls: positive inside the part, negative beyond the wall. The side comes from the
        // angle-weighted normal of the closest corner, edge or face, which is right at sharp edges too (Baerentzen
        // and Aanaes, 2005).
        class WallDepth
        {
        public:
            WallDepth(const Surface &surface, double reach, double pitch)
                : mSurface(surface), mIndex({&surface}, reach), mPitch(pitch),
                  mCornerNormals(surface.positions.size(), Vec3{0, 0, 0}), mCornerOnRim(surface.positions.size(), 0)
            {
                for (std::size_t triangle = 0; triangle < surface.triangles.size(); ++triangle)
                {
                    if (!surface.wall[triangle] || !(surface.areas[triangle] > 0.0))
                    {
                        continue;
                    }
                    const auto &corners = surface.triangles[triangle];
                    for (std::size_t corner = 0; corner < 3; ++corner)
                    {
                        const auto here = corners[corner], next = corners[(corner + 1) % 3];
                        const auto a = Normalized(Sub(surface.positions[next], surface.positions[here]));
                        const auto b =
                            Normalized(Sub(surface.positions[corners[(corner + 2) % 3]], surface.positions[here]));
                        const double angle = std::acos((std::clamp)(Dot(a, b), -1.0, 1.0));
                        mCornerNormals[here] = Add(mCornerNormals[here], Scale(surface.normals[triangle], angle));
                        auto &edge = mEdges[Key(here, next)];
                        edge.normal = Add(edge.normal, surface.normals[triangle]);
                        ++edge.triangles;
                    }
                }
                for (const auto &[key, edge] : mEdges)
                {
                    if (edge.triangles == 1)
                    {
                        mCornerOnRim[key >> 32] = mCornerOnRim[key & 0xffffffffu] = 1;
                    }
                }
            }

            [[nodiscard]] const WallIndex &Index() const { return mIndex; }

            // nullopt when no wall is within reach.
            [[nodiscard]] std::optional<double> At(const Vec3 &point) const
            {
                const auto hit = mIndex.Nearest(point, [](std::size_t, std::size_t) { return true; });
                if (!hit)
                {
                    return std::nullopt;
                }
                const auto &corners = mSurface.triangles[hit->triangle];
                Vec3 normal = mSurface.normals[hit->triangle];
                bool rim = false;
                if (hit->feature < 3)
                {
                    normal = Normalized(mCornerNormals[corners[hit->feature]]);
                    rim = mCornerOnRim[corners[hit->feature]] != 0;
                }
                else if (hit->feature < 6)
                {
                    const auto &edge = mEdges.at(Key(corners[hit->feature - 3], corners[(hit->feature - 2) % 3]));
                    normal = Normalized(edge.normal);
                    rim = edge.triangles == 1;
                }
                const double height = -Dot(Sub(point, hit->point), normal);
                if (!rim)
                {
                    return height >= 0.0 ? hit->distance : -hit->distance;
                }
                // Past the wall's rim, on the model's surface: carry the wall on straight for a voxel, so the cut
                // runs cleanly out of the model, then let it end.
                const double beyond = std::sqrt((std::max)(0.0, hit->distance * hit->distance - height * height));
                return height + 2.0 * (std::max)(0.0, beyond - mPitch);
            }

        private:
            struct Edge
            {
                Vec3 normal{0, 0, 0};
                int triangles = 0;
            };

            static std::uint64_t Key(std::uint32_t a, std::uint32_t b)
            {
                return (std::uint64_t{(std::min)(a, b)} << 32) | (std::max)(a, b);
            }

            const Surface &mSurface;
            WallIndex mIndex;
            double mPitch;
            std::vector<Vec3> mCornerNormals;
            std::vector<std::uint8_t> mCornerOnRim;
            std::unordered_map<std::uint64_t, Edge> mEdges;
        };

        // Takes `depth` mm off the part's walls and leaves its outer surface where it is.
        manifold::Manifold ShaveWalls(const manifold::Manifold &solid, const Surface &surface, double depth,
                                      double pitch)
        {
            // The gap is usually thinner than a voxel, too thin to mesh by itself. So cut with a slab that starts
            // `depth` inside the part and reaches two voxels out the other side, where this part has no material.
            const double reach = depth + 2.0 * pitch;
            const WallDepth walls(surface, reach, pitch);
            const auto &box = walls.Index().Box();
            // Just below zero out of reach, and uneven margins: both keep the slab's faces off the exact middle
            // between two grid points, where Manifold's LevelSet can fail (see the cutters in PartExtraction.cpp).
            const double low = reach + 1.137 * pitch, high = reach + 1.291 * pitch;
            const auto slab = manifold::Manifold::LevelSet(
                [&](manifold::vec3 p)
                {
                    const auto inside = walls.At({p.x, p.y, p.z});
                    return inside ? depth - *inside : -0.05 * pitch;
                },
                manifold::Box({box.min[0] - low, box.min[1] - low, box.min[2] - low},
                              {box.max[0] + high, box.max[1] + high, box.max[2] + high}),
                pitch);

            // The slab can reach through a thin neighbor and the air behind it into another corner of this part.
            // Only what is cut off right at a wall may go.
            std::vector<manifold::Manifold> atWall;
            bool stray = false;
            for (auto &chunk : (solid ^ slab).Decompose())
            {
                const auto mesh = chunk.GetMeshGL64();
                bool touches = false;
                for (std::size_t vertex = 0; vertex < mesh.NumVert() && !touches; ++vertex)
                {
                    const auto *xyz = &mesh.vertProperties[vertex * mesh.numProp];
                    const auto hit = walls.Index().Nearest({xyz[0], xyz[1], xyz[2]},
                                                           [](std::size_t, std::size_t) { return true; });
                    touches = hit && hit->distance < 1e-4;
                }
                if (touches)
                {
                    atWall.push_back(std::move(chunk));
                }
                else
                {
                    stray = stray || chunk.Volume() > 1e-3;
                }
            }
            return stray ? solid - manifold::Manifold::BatchBoolean(atWall, manifold::OpType::Add) : solid - slab;
        }

        // ------------------------------------------------------------------------------------------------------------
        // Which part is where
        // ------------------------------------------------------------------------------------------------------------

        // The part at every voxel center, for the many quick lookups the assembly check and the peg search need.
        class OwnerGrid
        {
        public:
            static constexpr std::uint16_t Empty = 0xffff;
            static constexpr std::uint16_t Reserved = 0xfffe; // taken by a peg already placed

            OwnerGrid(const VoxelGrid &grid, const std::vector<Surface> &surfaces)
                : mGrid(grid), mOwner(grid.count, Empty)
            {
                // Rays along Z through the voxel centers, moved off them a little so they miss the mesh's edges.
                const double shift[2] = {grid.pitch * 1.31e-4, grid.pitch * 2.17e-4};
                for (std::size_t part = 0; part < surfaces.size(); ++part)
                {
                    const auto &surface = surfaces[part];
                    std::vector<std::pair<std::size_t, double>> crossings;
                    for (const auto &triangle : surface.triangles)
                    {
                        const auto &a = surface.positions[triangle[0]], &b = surface.positions[triangle[1]],
                                   &c = surface.positions[triangle[2]];
                        int low[2], high[2];
                        for (int axis = 0; axis < 2; ++axis)
                        {
                            const double start = grid.origin[axis] + shift[axis];
                            low[axis] = (std::max)(0, static_cast<int>(std::ceil(
                                ((std::min)({a[axis], b[axis], c[axis]}) - start) / grid.pitch - 0.5)));
                            high[axis] = (std::min)(grid.dims[axis] - 1, static_cast<int>(std::floor(
                                ((std::max)({a[axis], b[axis], c[axis]}) - start) / grid.pitch - 0.5)));
                        }
                        const double area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
                        if (area == 0.0)
                        {
                            continue;
                        }
                        for (int y = low[1]; y <= high[1]; ++y)
                        {
                            for (int x = low[0]; x <= high[0]; ++x)
                            {
                                const double px = grid.origin[0] + shift[0] + (x + 0.5) * grid.pitch;
                                const double py = grid.origin[1] + shift[1] + (y + 0.5) * grid.pitch;
                                const double u = ((px - a[0]) * (c[1] - a[1]) - (py - a[1]) * (c[0] - a[0])) / area;
                                const double v = ((b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0])) / area;
                                if (u >= 0.0 && v >= 0.0 && u + v <= 1.0)
                                {
                                    crossings.emplace_back(x * grid.strides[0] + y * grid.strides[1],
                                                           a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2]));
                                }
                            }
                        }
                    }
                    std::sort(crossings.begin(), crossings.end());
                    for (std::size_t first = 0; first < crossings.size();)
                    {
                        std::size_t last = first;
                        while (last < crossings.size() && crossings[last].first == crossings[first].first)
                        {
                            ++last;
                        }
                        for (std::size_t i = first; i + 1 < last && (last - first) % 2 == 0; i += 2)
                        {
                            const int from = (std::max)(0, static_cast<int>(std::ceil(
                                (crossings[i].second - grid.origin[2]) / grid.pitch - 0.5)));
                            const int to = (std::min)(grid.dims[2] - 1, static_cast<int>(std::floor(
                                (crossings[i + 1].second - grid.origin[2]) / grid.pitch - 0.5)));
                            for (int z = from; z <= to; ++z)
                            {
                                mOwner[crossings[first].first + z * grid.strides[2]] = static_cast<std::uint16_t>(part);
                            }
                        }
                        first = last;
                    }
                }
            }

            [[nodiscard]] std::uint16_t At(const Vec3 &point) const
            {
                const auto index = Index(point);
                return index == None ? Empty : mOwner[index];
            }

            void Reserve(const Vec3 &point)
            {
                const auto index = Index(point);
                if (index != None)
                {
                    mOwner[index] = Reserved;
                }
            }

            [[nodiscard]] double Pitch() const { return mGrid.pitch; }
            [[nodiscard]] double Diagonal() const
            {
                return mGrid.pitch * Length({double(mGrid.dims[0]), double(mGrid.dims[1]), double(mGrid.dims[2])});
            }

        private:
            [[nodiscard]] std::size_t Index(const Vec3 &point) const
            {
                std::size_t index = 0;
                for (int axis = 0; axis < 3; ++axis)
                {
                    const double cell = std::floor((point[axis] - mGrid.origin[axis]) / mGrid.pitch);
                    if (!(cell >= 0.0 && cell < mGrid.dims[axis]))
                    {
                        return None;
                    }
                    index += static_cast<std::size_t>(cell) * mGrid.strides[axis];
                }
                return index;
            }

            const VoxelGrid &mGrid;
            std::vector<std::uint16_t> mOwner;
        };

        // ------------------------------------------------------------------------------------------------------------
        // Assembly order
        // ------------------------------------------------------------------------------------------------------------

        struct Sample
        {
            Vec3 point;
            Vec3 normal;
            double area;
        };

        // About `count` points spread evenly over the wall (or outer) triangles.
        std::vector<Sample> SampleSurface(const Surface &surface, bool wall, std::size_t count)
        {
            const double total = std::accumulate(surface.areas.begin(), surface.areas.end(), 0.0);
            const double area = wall ? surface.wallArea : total - surface.wallArea;
            std::vector<Sample> samples;
            const double step = area / static_cast<double>(count);
            double next = 0.5 * step, sum = 0.0;
            for (std::size_t triangle = 0; triangle < surface.triangles.size() && step > 0.0; ++triangle)
            {
                if ((surface.wall[triangle] != 0) != wall)
                {
                    continue;
                }
                sum += surface.areas[triangle];
                if (sum <= next)
                {
                    continue;
                }
                // A big triangle gets several samples, spread over it with a low-discrepancy sequence.
                const auto &corners = surface.triangles[triangle];
                for (std::size_t i = 1; next < sum; ++i, next += step)
                {
                    double u = std::fmod(0.33 + 0.754877666 * static_cast<double>(i), 1.0);
                    double v = std::fmod(0.33 + 0.569840291 * static_cast<double>(i), 1.0);
                    if (u + v > 1.0)
                    {
                        u = 1.0 - u;
                        v = 1.0 - v;
                    }
                    const auto &a = surface.positions[corners[0]];
                    samples.push_back({Add(a, Add(Scale(Sub(surface.positions[corners[1]], a), u),
                                                  Scale(Sub(surface.positions[corners[2]], a), v))),
                                       surface.normals[triangle], step});
                }
            }
            return samples;
        }

        // The six axes, then an even spread over the sphere.
        std::vector<Vec3> CandidateDirections()
        {
            std::vector<Vec3> directions{{0, 0, 1}, {0, 0, -1}, {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}};
            constexpr int Count = 250;
            for (int i = 0; i < Count; ++i)
            {
                const double z = 1.0 - (2.0 * i + 1.0) / Count;
                const double radius = std::sqrt(1.0 - z * z), angle = Pi * (3.0 - std::sqrt(5.0)) * i;
                directions.push_back({radius * std::cos(angle), radius * std::sin(angle), z});
            }
            return directions;
        }

        struct WayOut
        {
            Vec3 direction{0, 0, 1};
            double blockedShare = 1.0;
            std::size_t blocker = None;
        };

        // Looks for a direction in which `part` slides out of the parts still in place without catching on them.
        // Catching less than `tolerance` deep is ignored: the gap (or the voxel size) swallows it.
        WayOut FindWayOut(std::size_t part, const OwnerGrid &owners, const std::vector<std::uint8_t> &inPlace,
                          const std::vector<Sample> &walls, const std::vector<Sample> &outer, double tolerance,
                          const Vec3 &known)
        {
            // Rank by how well the walls face away from the direction of travel, and try the best ones for real.
            auto directions = CandidateDirections();
            const std::size_t axes = 6;
            Vec3 mean{0, 0, 0};
            double wallArea = 0.0;
            for (const auto &sample : walls)
            {
                mean = Sub(mean, Scale(sample.normal, sample.area));
                wallArea += sample.area;
            }
            if (Length(mean) > 1e-3 * wallArea)
            {
                directions.push_back(Normalized(mean));
            }
            std::vector<std::pair<double, std::size_t>> ranked;
            for (std::size_t index = 0; index < directions.size(); ++index)
            {
                double score = 0.0;
                for (const auto &sample : walls)
                {
                    const double facing = Dot(sample.normal, directions[index]);
                    score -= sample.area * (facing > 0.1 ? 5.0 * facing : facing);
                }
                // Straight along an axis prints better, so a slightly worse axis is still preferred.
                ranked.emplace_back(-(score + (index < axes ? 0.05 * std::abs(score) : 0.0)), index);
            }
            std::sort(ranked.begin(), ranked.end());
            ranked.resize((std::min)(ranked.size(), std::size_t{32}));
            if (Length(known) > 0.0)
            {
                ranked.insert(ranked.begin(), {0.0, directions.size()});
                directions.push_back(known);
            }

            const double step = owners.Pitch();
            const int steps = static_cast<int>(owners.Diagonal() / step);
            const auto othersAt = [&](const Vec3 &point) -> std::size_t
            {
                const auto owner = owners.At(point);
                return owner < OwnerGrid::Reserved && owner != part && inPlace[owner] ? owner : None;
            };
            WayOut best;
            for (const auto &[score, index] : ranked)
            {
                const auto &direction = directions[index];
                double blocked = 0.0;
                std::map<std::size_t, double> blockers;
                for (const auto *samples : {&walls, &outer})
                {
                    for (const auto &sample : *samples)
                    {
                        if (Dot(sample.normal, direction) <= 0.02)
                        {
                            continue;
                        }
                        for (int i = 1; i <= steps; ++i)
                        {
                            const auto point = Along(sample.point, direction, i * step);
                            const auto other = othersAt(point);
                            if (other == None)
                            {
                                continue;
                            }
                            bool deep = true;
                            for (int corner = 0; corner < 14 && deep; ++corner)
                            {
                                Vec3 offset{0, 0, 0};
                                if (corner < 6)
                                {
                                    offset[corner / 2] = corner % 2 ? 1.0 : -1.0;
                                }
                                else
                                {
                                    for (int axis = 0; axis < 3; ++axis)
                                    {
                                        offset[axis] = ((corner - 6) >> axis) & 1 ? 0.57735 : -0.57735;
                                    }
                                }
                                deep = othersAt(Along(point, offset, tolerance)) != None;
                            }
                            if (deep)
                            {
                                blocked += sample.area;
                                blockers[other] += sample.area;
                                break;
                            }
                        }
                    }
                }
                const double share = blocked / wallArea;
                if (share < best.blockedShare || best.blocker == None)
                {
                    best = {direction, (std::min)(share, 1.0), None};
                    for (const auto &[other, area] : blockers)
                    {
                        if (best.blocker == None || area > blockers[best.blocker])
                        {
                            best.blocker = other;
                        }
                    }
                }
                if (share < 0.01)
                {
                    best.blocker = None;
                    break;
                }
            }
            return best;
        }

        // All parts and the order they come out in.
        struct Assembly
        {
            std::vector<Surface> surfaces;
            std::unique_ptr<OwnerGrid> owners;
            std::vector<std::vector<Sample>> walls, outer; // samples, per part
            double tolerance = 0.0;
            std::vector<AssemblyStep> steps;
            std::vector<std::size_t> blockers; // per step: what it mostly catches on, or None
            std::vector<double> catches;       // per part: the share of its wall that catches while all others are there
            std::size_t gaps = 0;              // steps that leave the others in more pieces than before
        };

        // For each part, the parts it touches.
        std::vector<std::vector<std::uint8_t>> Neighbors(const OwnerGrid &owners, const VoxelGrid &grid,
                                                         std::size_t count)
        {
            std::vector<std::vector<std::size_t>> faces(count, std::vector<std::size_t>(count, 0));
            for (int z = 0; z < grid.dims[2]; ++z)
            {
                for (int y = 0; y < grid.dims[1]; ++y)
                {
                    for (int x = 0; x < grid.dims[0]; ++x)
                    {
                        const auto a = owners.At(grid.Center(x, y, z));
                        if (a >= count)
                        {
                            continue;
                        }
                        for (const auto &[i, j, k] : {std::array{1, 0, 0}, {0, 1, 0}, {0, 0, 1}})
                        {
                            const auto b = owners.At(grid.Center(x + i, y + j, z + k));
                            if (b < count && b != a)
                            {
                                ++faces[a][b];
                                ++faces[b][a];
                            }
                        }
                    }
                }
            }
            std::vector<std::vector<std::uint8_t>> touching(count, std::vector<std::uint8_t>(count, 0));
            for (std::size_t a = 0; a < count; ++a)
            {
                for (std::size_t b = 0; b < count; ++b)
                {
                    touching[a][b] = static_cast<double>(faces[a][b]) * grid.pitch * grid.pitch > 1.0; // mm^2
                }
            }
            return touching;
        }

        // Takes the parts out one at a time. Removing one never gets in the way of another, so any part that comes
        // out may go first: if there is an order at all, this finds one. Among those that come out, the smallest whose
        // absence leaves the others in one piece goes first, so nothing hangs in the air while the model is put
        // together.
        Assembly Analyze(const std::vector<Part> &parts, const VoxelGrid &grid, int surfaceId, double clearance)
        {
            Assembly assembly;
            for (const auto &part : parts)
            {
                assembly.surfaces.push_back(ReadSurface(part.solid, surfaceId));
            }
            assembly.owners = std::make_unique<OwnerGrid>(grid, assembly.surfaces);
            assembly.tolerance = clearance + 0.75 * grid.pitch;
            std::vector<std::size_t> waiting;
            std::vector<std::uint8_t> inPlace(parts.size(), 0);
            for (std::size_t index = 0; index < parts.size(); ++index)
            {
                assembly.walls.push_back(SampleSurface(assembly.surfaces[index], true, 1500));
                assembly.outer.push_back(SampleSurface(assembly.surfaces[index], false, 500));
                if (!assembly.walls[index].empty()) // a separate shell in one color touches nothing
                {
                    waiting.push_back(index);
                    inPlace[index] = 1;
                }
            }
            std::sort(waiting.begin(), waiting.end(),
                      [&](std::size_t a, std::size_t b) { return parts[a].volume < parts[b].volume; });
            const auto touching = Neighbors(*assembly.owners, grid, parts.size());
            // How many groups the parts in place form without `without`.
            const auto groups = [&](std::size_t without)
            {
                std::size_t count = 0;
                std::vector<std::uint8_t> seen(parts.size(), 0);
                for (const auto start : waiting)
                {
                    if (start == without || seen[start])
                    {
                        continue;
                    }
                    ++count;
                    std::vector<std::size_t> open{start};
                    seen[start] = 1;
                    while (!open.empty())
                    {
                        const auto at = open.back();
                        open.pop_back();
                        for (const auto next : waiting)
                        {
                            if (next != without && !seen[next] && touching[at][next])
                            {
                                seen[next] = 1;
                                open.push_back(next);
                            }
                        }
                    }
                }
                return count;
            };

            // A way out stays one when others leave, so each is looked for only once.
            std::vector<std::optional<WayOut>> ways(parts.size());
            assembly.catches.assign(parts.size(), 0.0);
            while (waiting.size() > 1)
            {
                const auto before = groups(None);
                std::size_t chosen = None, stuck = None;
                for (std::size_t i = 0; i < waiting.size(); ++i)
                {
                    const auto part = waiting[i];
                    if (!ways[part] || ways[part]->blocker != None)
                    {
                        ways[part] = FindWayOut(part, *assembly.owners, inPlace, assembly.walls[part],
                                                assembly.outer[part], assembly.tolerance,
                                                parts[part].wayOut);
                        if (assembly.steps.empty())
                        {
                            assembly.catches[part] = ways[part]->blockedShare;
                        }
                    }
                    if (ways[part]->blocker != None)
                    {
                        if (stuck == None || ways[part]->blockedShare < ways[waiting[stuck]]->blockedShare)
                        {
                            stuck = i;
                        }
                        continue;
                    }
                    if (chosen == None)
                    {
                        chosen = i;
                    }
                    if (groups(part) <= before)
                    {
                        chosen = i;
                        break;
                    }
                }
                chosen = chosen == None ? stuck : chosen;
                const auto part = waiting[chosen];
                const auto &way = *ways[part];
                assembly.gaps += groups(part) > before ? 1 : 0;
                assembly.steps.push_back({part, way.direction, way.blocker != None, way.blockedShare});
                assembly.blockers.push_back(way.blocker);
                waiting.erase(waiting.begin() + static_cast<std::ptrdiff_t>(chosen));
                inPlace[part] = 0;
            }
            return assembly;
        }

        // ------------------------------------------------------------------------------------------------------------
        // Cutting parts that are stuck
        // ------------------------------------------------------------------------------------------------------------

        struct PegFrame
        {
            Vec3 u, v, axis; // axis points from the base to the tip

            explicit PegFrame(const Vec3 &direction) : axis(direction)
            {
                // Keep the square parallel to the model's axes where the direction allows it.
                Vec3 reference{1, 0, 0};
                if (std::abs(direction[0]) > 0.8)
                {
                    reference = {0, 1, 0};
                }
                v = Normalized(Cross(axis, reference));
                u = Cross(v, axis);
            }

            [[nodiscard]] Vec3 At(const Vec3 &base, double x, double y, double t) const
            {
                return Add(Add(base, Scale(axis, t)), Add(Scale(u, x), Scale(v, y)));
            }
        };

        struct Plane
        {
            Vec3 normal{0, 0, 1};
            double offset = 0.0;

            [[nodiscard]] bool IsAbove(const Vec3 &point) const { return Dot(normal, point) > offset; }
        };

        // A piece of a part: where it is relative to the planes of its plan, and the way it leaves.
        struct Region
        {
            std::vector<std::pair<Plane, bool>> sides; // the plane, and whether the piece is above it
            Vec3 wayOut{0, 0, 1};

            [[nodiscard]] bool Contains(const Vec3 &point) const
            {
                return std::all_of(sides.begin(), sides.end(),
                                   [&](const auto &side) { return side.first.IsAbove(point) == side.second; });
            }
        };

        // How to get a stuck part out: as it is or cut along one or two planes, and with what catches on the way taken
        // off. The cost is 1 for 0.1% of the part's outer surface gone or 1% of its volume taken off inside.
        struct Plan
        {
            std::size_t part = None;
            std::vector<Region> pieces; // in the order they leave
            double cost = 0.0;
        };

        class RescuePlanner
        {
        public:
            RescuePlanner(std::size_t part, const Assembly &assembly, const VoxelGrid &grid,
                          const std::vector<std::uint8_t> &inPlace, const JointOptions &options, double tolerance)
                : mPart(part), mAssembly(assembly), mGrid(grid), mOptions(options), mObstacle(grid.count, 0),
                  mDirections(CandidateDirections())
            {
                const auto &owners = *assembly.owners;
                const auto inTheWay = [&](const Vec3 &point)
                {
                    const auto owner = owners.At(point);
                    return owner < OwnerGrid::Reserved && owner != part && inPlace[owner];
                };
                for (int z = 0; z < grid.dims[2]; ++z)
                {
                    for (int y = 0; y < grid.dims[1]; ++y)
                    {
                        for (int x = 0; x < grid.dims[0]; ++x)
                        {
                            const auto center = grid.Center(x, y, z);
                            const auto index = x * grid.strides[0] + y * grid.strides[1] + z * grid.strides[2];
                            Vec3 offset{0, 0, 0};
                            if (owners.At(center) == part)
                            {
                                int outside = 0;
                                bool atWall = false;
                                for (int side = 0; side < 6; ++side)
                                {
                                    offset = {0, 0, 0};
                                    offset[side / 2] = side % 2 ? grid.pitch : -grid.pitch;
                                    outside += owners.At(Add(center, offset)) == OwnerGrid::Empty;
                                    atWall = atWall || inTheWay(Add(center, offset));
                                }
                                mVoxels.push_back({index, center, outside, atWall});
                                continue;
                            }
                            // As in FindWayOut, what the gap or the voxels swallow is not in the way.
                            bool deep = inTheWay(center);
                            for (int side = 0; side < 6 && deep; ++side)
                            {
                                offset = {0, 0, 0};
                                offset[side / 2] = side % 2 ? tolerance : -tolerance;
                                deep = inTheWay(Add(center, offset));
                            }
                            mObstacle[index] = deep;
                        }
                    }
                }
                // Some of the voxels stand for all, most of them at the walls, where parts catch first: what each costs
                // when the part leaves in each direction.
                std::vector<std::pair<std::size_t, double>> chosen; // voxel, how many it stands for
                for (const bool atWall : {true, false})
                {
                    const auto count = static_cast<std::size_t>(std::count_if(
                        mVoxels.begin(), mVoxels.end(), [&](const Voxel &voxel) { return voxel.atWall == atWall; }));
                    const auto stride = count / (atWall ? 1500 : 700) + 1;
                    std::size_t seen = stride / 2;
                    for (std::size_t i = 0; i < mVoxels.size(); ++i)
                    {
                        if (mVoxels[i].atWall == atWall && ++seen % stride == 0)
                        {
                            chosen.emplace_back(i, static_cast<double>(stride));
                            mSamples.push_back(mVoxels[i].center);
                        }
                    }
                }
                const auto &surface = assembly.surfaces[part];
                for (std::size_t triangle = 0; triangle < surface.triangles.size(); ++triangle)
                {
                    if (!surface.wall[triangle])
                    {
                        mOutside.emplace_back(surface.positions[surface.triangles[triangle][0]], surface.areas[triangle]);
                        mOutsideArea += surface.areas[triangle];
                    }
                }
                const double outsideArea = (std::max)(mOutsideArea, 1.0);
                mCosts.resize(mDirections.size());
                for (std::size_t d = 0; d < mDirections.size(); ++d)
                {
                    for (const auto &[index, count] : chosen)
                    {
                        const auto &voxel = mVoxels[index];
                        const double cost = 100.0 / static_cast<double>(mVoxels.size()) +
                                            1000.0 * voxel.outside * grid.pitch * grid.pitch / outsideArea;
                        mCosts[d].push_back(
                            IsCaught(voxel.center, mDirections[d]) ? static_cast<float>(cost * count) : 0.0f);
                    }
                }
            }

            // Without a cut: the part whole, with what catches taken off.
            [[nodiscard]] Plan Whole() const
            {
                const auto [cost, way] = Leave(std::vector<std::uint8_t>(mSamples.size(), 1), {});
                return {mPart, {{{}, way}}, cost};
            }

            // The best plans first.
            [[nodiscard]] std::vector<Plan> Plans() const
            {
                const std::vector<std::uint8_t> all(mSamples.size(), 1);
                std::vector<Plan> plans{Whole()};

                struct Split
                {
                    Plane plane;
                    std::vector<std::uint8_t> above, below;
                    double line = 0.0; // the cost of the cut itself
                    double cost = 0.0; // with both pieces leaving, the upper one first
                    Vec3 first{}, second{};
                };
                std::vector<Split> splits;
                for (const auto &plane : Planes())
                {
                    Split split{plane, all, all};
                    for (std::size_t i = 0; i < mSamples.size(); ++i)
                    {
                        split.above[i] = plane.IsAbove(mSamples[i]);
                        split.below[i] = !split.above[i];
                    }
                    split.line = CutCost(plane, {});
                    const auto [above, first] = Leave(split.above, {plane.normal});
                    const auto [below, second] = Leave(split.below, {});
                    split.cost = split.line + above + below;
                    split.first = first;
                    split.second = second;
                    plans.push_back({mPart, {{{{plane, true}}, first}, {{{plane, false}}, second}}, split.cost});
                    splits.push_back(std::move(split));
                }

                // A second plane through either half of the most promising ones.
                std::vector<std::size_t> order(splits.size());
                std::iota(order.begin(), order.end(), std::size_t{0});
                std::sort(order.begin(), order.end(),
                          [&](std::size_t a, std::size_t b) { return splits[a].cost < splits[b].cost; });
                order.resize((std::min)(order.size(), std::size_t{24}));
                for (const auto index : order)
                {
                    const auto &one = splits[index];
                    for (const bool upper : {true, false})
                    {
                        const auto &half = upper ? one.above : one.below;
                        const std::vector<Vec3> away = upper ? std::vector<Vec3>{one.plane.normal} : std::vector<Vec3>{};
                        const double rest = Leave(upper ? one.below : one.above,
                                                  upper ? std::vector<Vec3>{} : std::vector<Vec3>{one.plane.normal}).first;
                        for (const auto &two : splits)
                        {
                            if (one.line + two.line * 0.25 + rest >= one.cost)
                            {
                                continue;
                            }
                            auto first = half, second = half;
                            for (std::size_t i = 0; i < half.size(); ++i)
                            {
                                first[i] &= two.above[i];
                                second[i] &= two.below[i];
                            }
                            auto firstAway = away;
                            firstAway.push_back(two.plane.normal);
                            const auto [costFirst, wayFirst] = Leave(first, firstAway);
                            if (one.line + two.line * 0.25 + rest + costFirst >= one.cost)
                            {
                                continue;
                            }
                            const auto [costSecond, waySecond] = Leave(second, away);
                            const double cost = one.line + CutCost(two.plane, {{one.plane, upper}}) + rest + costFirst +
                                                costSecond;
                            if (cost >= one.cost)
                            {
                                continue;
                            }
                            Plan plan{mPart, {}, cost};
                            const Region a{{{one.plane, upper}, {two.plane, true}}, wayFirst};
                            const Region b{{{one.plane, upper}, {two.plane, false}}, waySecond};
                            const Region other{{{one.plane, !upper}}, upper ? one.second : one.first};
                            plan.pieces = upper ? std::vector{a, b, other} : std::vector{other, a, b};
                            plans.push_back(std::move(plan));
                        }
                    }
                }
                std::sort(plans.begin(), plans.end(), [](const Plan &a, const Plan &b) { return a.cost < b.cost; });
                return plans;
            }

            // The solids a plan makes of `solid`, each with its way out, and the volume taken off inside. Empty when the
            // plan leaves crumbs or takes off too much.
            [[nodiscard]] std::vector<std::pair<manifold::Manifold, Vec3>> Carry(const Plan &plan,
                                                                                const manifold::Manifold &solid,
                                                                                double &trimmed) const
            {
                constexpr double MostVolume = 0.1, MostOutside = 0.03; // shares of the part
                const double volume = solid.Volume(), smallest = (std::max)(5.0, 0.01 * volume);
                std::vector<std::pair<manifold::Manifold, Vec3>> pieces;
                std::size_t visible = 0;
                trimmed = 0.0;
                for (const auto &region : plan.pieces)
                {
                    auto piece = solid;
                    for (const auto &[plane, above] : region.sides)
                    {
                        const auto n = above ? plane.normal : Scale(plane.normal, -1.0);
                        piece = piece.TrimByPlane({n[0], n[1], n[2]}, above ? plane.offset : -plane.offset);
                    }
                    const double before = piece.Volume();
                    for (const auto &loose : piece.Decompose())
                    {
                        if (loose.Volume() > 0.01 && loose.Volume() < smallest)
                        {
                            return {}; // the plane cuts off a crumb
                        }
                    }
                    if (const auto hollow = Hollow(region, visible))
                    {
                        piece = piece - *hollow;
                    }
                    double kept = 0.0;
                    for (auto &part : piece.Decompose())
                    {
                        // What the hollows cut off is too thin to print.
                        if (part.Volume() >= smallest)
                        {
                            kept += part.Volume();
                            pieces.emplace_back(std::move(part), region.wayOut);
                        }
                    }
                    trimmed += before - kept;
                }
                const double shown = static_cast<double>(visible) * mGrid.pitch * mGrid.pitch;
                if (pieces.size() > 5 || trimmed > MostVolume * volume || shown > MostOutside * mOutsideArea)
                {
                    return {};
                }
                return pieces;
            }

        private:
            struct Voxel
            {
                std::size_t index;
                Vec3 center;
                int outside; // faces on the outer surface
                bool atWall; // next to a part in place
            };

            [[nodiscard]] bool IsCaught(const Vec3 &center, const Vec3 &direction) const
            {
                // In voxels, from the corner of the grid.
                Vec3 at = Scale(Sub(center, mGrid.origin), 1.0 / mGrid.pitch);
                while (true)
                {
                    at = Add(at, direction);
                    std::size_t index = 0;
                    for (int axis = 0; axis < 3; ++axis)
                    {
                        if (at[axis] < 0.0 || at[axis] >= mGrid.dims[axis])
                        {
                            return false;
                        }
                        index += static_cast<std::size_t>(at[axis]) * mGrid.strides[axis];
                    }
                    if (mObstacle[index])
                    {
                        return true;
                    }
                }
            }

            // The cheapest way out for some of the samples, among directions that do not point against any of `away`.
            [[nodiscard]] std::pair<double, Vec3> Leave(const std::vector<std::uint8_t> &samples,
                                                        const std::vector<Vec3> &away) const
            {
                std::pair<double, Vec3> best{std::numeric_limits<double>::infinity(), {0, 0, 1}};
                double bestStraight = -1.0;
                for (std::size_t d = 0; d < mDirections.size(); ++d)
                {
                    double straight = 1.0;
                    for (const auto &normal : away)
                    {
                        straight = (std::min)(straight, Dot(normal, mDirections[d]));
                    }
                    if (straight < 0.0)
                    {
                        continue;
                    }
                    float sum = 0.0f;
                    const auto *costs = mCosts[d].data();
                    for (std::size_t i = 0; i < samples.size() && sum < best.first + 1e-3;)
                    {
                        for (const auto end = (std::min)(samples.size(), i + 128); i < end; ++i)
                        {
                            sum += costs[i] * static_cast<float>(samples[i]);
                        }
                    }
                    // Pegs stand best on a cut that the piece leaves straight.
                    if (sum < best.first - 1e-3 || (sum < best.first + 1e-3 && straight > bestStraight))
                    {
                        best = {sum, mDirections[d]};
                        bestStraight = straight;
                    }
                }
                return best;
            }

            [[nodiscard]] std::vector<Plane> Planes() const
            {
                std::vector<Plane> planes;
                for (const auto &n : {Vec3{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {1, 1, 0}, {1, -1, 0}, {1, 0, 1}, {1, 0, -1},
                                      {0, 1, 1}, {0, 1, -1}, {1, 1, 1}, {1, 1, -1}, {1, -1, 1}, {-1, 1, 1}})
                {
                    const auto normal = Normalized(n);
                    std::vector<double> heights;
                    for (const auto &sample : mSamples)
                    {
                        heights.push_back(Dot(sample, normal));
                    }
                    std::sort(heights.begin(), heights.end());
                    for (std::size_t i = 1; i < 20 && !heights.empty(); ++i)
                    {
                        const double offset = heights[heights.size() * i / 20];
                        planes.push_back({normal, offset});
                        planes.push_back({Scale(normal, -1.0), -offset}); // the other half leaves first
                    }
                }
                return planes;
            }

            // What a cut costs by itself: the line it draws on the outside, one more part, no room for a peg.
            [[nodiscard]] double CutCost(const Plane &plane, const std::vector<std::pair<Plane, bool>> &within) const
            {
                const Region region{within, {}};
                const double band = 1.5 * mGrid.pitch;
                double line = 0.0;
                for (const auto &[point, area] : mOutside)
                {
                    line += std::abs(Dot(point, plane.normal) - plane.offset) < band && region.Contains(point)
                                ? area / (2.0 * band)
                                : 0.0;
                }
                const double gap = (std::max)(0.15, mOptions.clearance);
                const bool straight = std::abs(plane.normal[0]) + std::abs(plane.normal[1]) + std::abs(plane.normal[2]) < 1.01;
                return 3.0 + 1000.0 * gap * line / (std::max)(mOutsideArea, 1.0) + (straight ? 0.0 : 0.5) + (mOptions.pegs && !HasRoomForPeg(plane, region) ? 4.0 : 0.0);
            }

            [[nodiscard]] bool HasRoomForPeg(const Plane &plane, const Region &region) const
            {
                const PegFrame frame(plane.normal);
                const double around = 0.5 * mOptions.pegSize + mOptions.clearance + mOptions.pocketWall;
                const double deep = mOptions.pegLength + mOptions.clearance + mOptions.pocketWall;
                for (const auto &sample : mSamples)
                {
                    const double above = Dot(sample, plane.normal) - plane.offset;
                    if (std::abs(above) > 3.0 * mGrid.pitch || !region.Contains(sample))
                    {
                        continue;
                    }
                    bool fits = true;
                    for (const double t : {-1.0, 0.0, deep})
                    {
                        for (const auto &[x, y] : {std::pair{0.0, 0.0}, {-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0},
                                                   {-1.0, 1.0}, {1.0, 0.0}, {-1.0, 0.0}, {0.0, 1.0}, {0.0, -1.0}})
                        {
                            fits = fits && mAssembly.owners->At(frame.At(sample, x * around, y * around, t - above)) == mPart;
                        }
                    }
                    if (fits)
                    {
                        return true;
                    }
                }
                return false;
            }

            // What of a piece catches on its way out, as a solid. Counts the faces that show in `visible`.
            [[nodiscard]] std::optional<manifold::Manifold> Hollow(const Region &region, std::size_t &visible) const
            {
                std::vector<float> caught(mGrid.count, 0.0f);
                Bounds bounds;
                for (const auto &voxel : mVoxels)
                {
                    if (region.Contains(voxel.center) && IsCaught(voxel.center, region.wayOut))
                    {
                        caught[voxel.index] = 1.0f;
                        bounds.Add(voxel.center);
                        visible += static_cast<std::size_t>(voxel.outside);
                    }
                }
                if (bounds.IsEmpty())
                {
                    return std::nullopt;
                }
                // Blurred by one voxel along each axis, or the hollow would have the voxels' steps.
                std::array<int, 3> low{}, high{};
                for (int axis = 0; axis < 3; ++axis)
                {
                    const auto cell = [&](double at)
                    { return static_cast<int>(std::floor((at - mGrid.origin[axis]) / mGrid.pitch)); };
                    low[axis] = (std::max)(0, cell(bounds.min[axis]) - 1);
                    high[axis] = (std::min)(mGrid.dims[axis] - 1, cell(bounds.max[axis]) + 1);
                }
                for (int axis = 0; axis < 3; ++axis)
                {
                    const auto step = mGrid.strides[axis];
                    const auto before = caught;
                    for (int z = low[2]; z <= high[2]; ++z)
                    {
                        for (int y = low[1]; y <= high[1]; ++y)
                        {
                            for (int x = low[0]; x <= high[0]; ++x)
                            {
                                const std::array<int, 3> cell{x, y, z};
                                const auto at = x * mGrid.strides[0] + y * mGrid.strides[1] + z * mGrid.strides[2];
                                caught[at] = (before[at] + (cell[axis] > 0 ? before[at - step] : 0.0f) +
                                              (cell[axis] + 1 < mGrid.dims[axis] ? before[at + step] : 0.0f)) /
                                             3.0f;
                            }
                        }
                    }
                }
                const double margin = 3.0 * mGrid.pitch;
                return manifold::Manifold::LevelSet(
                    [&](manifold::vec3 p)
                    {
                        int first[3];
                        double f[3];
                        for (int axis = 0; axis < 3; ++axis)
                        {
                            const double cell = (p[axis] - mGrid.origin[axis]) / mGrid.pitch - 0.5;
                            first[axis] = static_cast<int>(std::floor(cell));
                            f[axis] = cell - first[axis];
                        }
                        double value = 0.0;
                        for (int corner = 0; corner < 8; ++corner)
                        {
                            double weight = 1.0;
                            std::size_t index = 0;
                            bool inside = true;
                            for (int axis = 0; axis < 3; ++axis)
                            {
                                const int step = corner >> axis & 1, cell = first[axis] + step;
                                weight *= step ? f[axis] : 1.0 - f[axis];
                                inside = inside && cell >= 0 && cell < mGrid.dims[axis];
                                index += inside ? static_cast<std::size_t>(cell) * mGrid.strides[axis] : 0;
                            }
                            value += inside ? weight * caught[index] : 0.0;
                        }
                        // A flat side of what catches is at 1/2; a bit more comes off, which helps the piece out. Just
                        // below zero outside, for the reason given in PartExtraction.cpp.
                        return (std::max)(value - 0.2, -0.05);
                    },
                    {{bounds.min[0] - margin, bounds.min[1] - margin, bounds.min[2] - margin},
                     {bounds.max[0] + margin, bounds.max[1] + margin, bounds.max[2] + margin}},
                    mGrid.pitch);
            }

            std::size_t mPart;
            const Assembly &mAssembly;
            const VoxelGrid &mGrid;
            const JointOptions &mOptions;
            std::vector<std::uint8_t> mObstacle; // per voxel of the grid
            std::vector<Vec3> mDirections;
            std::vector<Voxel> mVoxels;              // of the part
            std::vector<Vec3> mSamples;              // some of them
            std::vector<std::vector<float>> mCosts;  // per direction and sample; 0 when it leaves freely
            std::vector<std::pair<Vec3, double>> mOutside; // the outer surface: a corner and the area of each triangle
            double mOutsideArea = 0.0;
        };

        // ------------------------------------------------------------------------------------------------------------
        // Pegs
        // ------------------------------------------------------------------------------------------------------------

        // A box around the peg's axis, its last `chamfer` mm tapered.
        manifold::Manifold PegBox(const PegFrame &frame, const Vec3 &base, double half, double from, double to,
                                  double chamfer)
        {
            std::vector<manifold::vec3> points;
            const auto square = [&](double h, double t)
            {
                for (const auto &[x, y] : {std::pair{-h, -h}, {h, -h}, {h, h}, {-h, h}})
                {
                    const auto p = frame.At(base, x, y, t);
                    points.emplace_back(p[0], p[1], p[2]);
                }
            };
            square(half, from);
            square(half, to - chamfer);
            if (chamfer > 0.0)
            {
                square(half - chamfer, to);
            }
            return manifold::Manifold::Hull(points);
        }

        // How far the peg's box has to start behind the base to be anchored in its part, or nullopt when the peg or
        // the material around its pocket does not fit: every line along the axis must run through the peg's part,
        // cross the wall once, and stay in the pocket's part until past the tip.
        std::optional<double> CheckPeg(const OwnerGrid &owners, const PegFrame &frame, const Peg &peg,
                                       const JointOptions &options)
        {
            constexpr double Anchor = 1.0; // mm of solid part behind the lowest point of the wall
            const double step = 0.5 * owners.Pitch();
            const double half = 0.5 * peg.size, outerHalf = half + options.clearance + options.pocketWall;
            const double end = peg.length + options.clearance + options.pocketWall;
            const double dip = 0.6 * peg.length; // how far the wall may rise or fall across the peg
            const int count = (std::max)(2, static_cast<int>(std::ceil(outerHalf / owners.Pitch())));
            const auto owner = [&](double x, double y, double t) { return owners.At(frame.At(peg.base, x, y, t)); };

            double lowest = 0.0;
            for (const bool anchor : {false, true})
            {
                for (int i = -count; i <= count; ++i)
                {
                    for (int j = -count; j <= count; ++j)
                    {
                        const double x = outerHalf * i / count, y = outerHalf * j / count;
                        if (!anchor)
                        {
                            double t = 0.0;
                            while (t > -dip && owner(x, y, t) == peg.pocket)
                            {
                                t -= step;
                            }
                            while (t < dip && owner(x, y, t) == peg.part)
                            {
                                t += step;
                            }
                            lowest = (std::min)(lowest, t - step);
                            for (; t < end; t += step)
                            {
                                if (owner(x, y, t) != peg.pocket)
                                {
                                    return std::nullopt;
                                }
                            }
                            if (owner(x, y, end) != peg.pocket)
                            {
                                return std::nullopt;
                            }
                            continue;
                        }
                        const bool core = (std::max)(std::abs(x), std::abs(y)) <= half + step;
                        double t = lowest - (core ? Anchor : 0.0);
                        while (t < dip && owner(x, y, t) == peg.part)
                        {
                            t += step;
                        }
                        // Whatever follows the peg's part must be the pocket's, all the way.
                        for (; t < 0.5 * peg.length + dip; t += step)
                        {
                            if (owner(x, y, t) != peg.pocket)
                            {
                                return std::nullopt;
                            }
                        }
                    }
                }
            }
            return -lowest + Anchor;
        }

        // Places up to `options.pegsPerWall` pegs between `part` and `other`, all along `wayOut`. Returns the pegs
        // with, for each, how far it is anchored.
        std::vector<std::pair<Peg, double>> PlacePegs(std::size_t part, std::size_t other, const Vec3 &wayOut,
                                                      const std::vector<Sample> &contact, OwnerGrid &owners,
                                                      const std::vector<Part> &parts,
                                                      const std::vector<manifold::Manifold> &uncut,
                                                      const JointOptions &options)
        {
            std::vector<Vec3> bases;
            Vec3 center{0, 0, 0};
            double weight = 0.0;
            for (const auto &sample : contact)
            {
                center = Add(center, Scale(sample.point, sample.area));
                weight += sample.area;
                if (std::abs(Dot(sample.normal, wayOut)) >= 0.5)
                {
                    bases.push_back(sample.point);
                }
            }
            center = Scale(center, 1.0 / weight);

            std::vector<std::pair<Peg, double>> placed;
            // The pocket goes into the bigger part when it can.
            const bool intoOther = parts[other].volume >= parts[part].volume;
            for (const double scale : {1.0, 0.75, 0.5})
            {
                const double size = options.pegSize * scale, length = options.pegLength * scale;
                if (scale < 1.0 && (size < 2.0 || length < 2.0))
                {
                    break; // too small to print and hold
                }
                for (const bool swap : {false, true})
                {
                    Peg peg;
                    peg.part = intoOther != swap ? part : other;
                    peg.pocket = intoOther != swap ? other : part;
                    peg.direction = peg.part == part ? Scale(wayOut, -1.0) : wayOut;
                    peg.size = size;
                    peg.length = length;
                    const PegFrame frame(peg.direction);

                    std::vector<std::pair<Vec3, double>> fitting;
                    for (const auto &base : bases)
                    {
                        peg.base = base;
                        if (const auto root = CheckPeg(owners, frame, peg, options))
                        {
                            fitting.emplace_back(base, *root);
                        }
                    }

                    // One peg sits near the middle of the wall; two or more go as far apart as they can.
                    const double apart = std::sqrt(2.0) * (size + 2.0 * (options.clearance + options.pocketWall));
                    const auto distance = [](const Vec3 &a, const Vec3 &b) { return Length(Sub(a, b)); };
                    if (options.pegsPerWall > 1 && !fitting.empty())
                    {
                        const auto farthest = [&](const Vec3 &from)
                        {
                            return std::max_element(fitting.begin(), fitting.end(), [&](const auto &a, const auto &b)
                                                    { return distance(a.first, from) < distance(b.first, from); })
                                ->first;
                        };
                        const auto first = farthest(center);
                        center = distance(farthest(first), first) >= apart ? first : center;
                    }
                    for (int attempts = 0; attempts < 12 && placed.size() < options.pegsPerWall && !fitting.empty();
                         ++attempts)
                    {
                        const auto pick = std::max_element(
                            fitting.begin(), fitting.end(),
                            [&](const auto &a, const auto &b)
                            {
                                const auto score = [&](const Vec3 &point)
                                {
                                    double nearest = std::numeric_limits<double>::infinity();
                                    for (const auto &[done, root] : placed)
                                    {
                                        nearest = (std::min)(nearest, distance(done.base, point));
                                    }
                                    return placed.empty() ? -distance(point, center) : nearest;
                                };
                                return score(a.first) < score(b.first);
                            });
                        const auto [base, root] = *pick;
                        fitting.erase(pick);
                        if (std::any_of(placed.begin(), placed.end(), [&](const auto &done)
                                        { return distance(done.first.base, base) < apart; }))
                        {
                            break; // the others are closer still
                        }
                        peg.base = base;

                        // The voxels say it fits; make sure on the exact solids, with half the pocket wall to spare.
                        const double spare = options.clearance + 0.5 * options.pocketWall;
                        const auto pocket = PegBox(frame, base, 0.5 * size + spare, 0.0, length + spare, 0.0);
                        const double inside =
                            (pocket ^ uncut[peg.part]).Volume() + (pocket ^ uncut[peg.pocket]).Volume();
                        const auto anchor = PegBox(frame, base, 0.5 * size, -root, 0.0, 0.0);
                        const double anchored =
                            (anchor ^ uncut[peg.part]).Volume() + (anchor ^ uncut[peg.pocket]).Volume();
                        if (inside < 0.995 * pocket.Volume() || anchored < 0.995 * anchor.Volume())
                        {
                            continue;
                        }

                        const double reserved = 0.5 * size + options.clearance + options.pocketWall;
                        const double voxel = 0.5 * owners.Pitch();
                        for (double x = -reserved; x <= reserved; x += voxel)
                        {
                            for (double y = -reserved; y <= reserved; y += voxel)
                            {
                                for (double t = -root; t <= length + options.clearance + options.pocketWall; t += voxel)
                                {
                                    owners.Reserve(frame.At(base, x, y, t));
                                }
                            }
                        }
                        placed.emplace_back(peg, root);
                    }
                    if (!placed.empty())
                    {
                        return placed;
                    }
                }
            }
            return placed;
        }
    } // namespace

    manifold::Manifold PegSolid(const Vec3 &base, const Vec3 &direction, double size, double length, double root)
    {
        return PegBox(PegFrame(direction), base, 0.5 * size, -root, length, (std::min)(0.5, 0.125 * size));
    }

    manifold::Manifold PocketSolid(const Vec3 &base, const Vec3 &direction, double size, double length,
                                   double clearance, double root)
    {
        return PegBox(PegFrame(direction), base, 0.5 * size + clearance, -root, length + clearance, 0.0);
    }

    void CutStuckParts(std::vector<Part> &parts, const VoxelGrid &grid, int surfaceId, const JointOptions &options,
                       JointReport &report, const LogFunction &log)
    {
        if (!options.cutStuck || parts.size() < 2)
        {
            return;
        }
        constexpr int MaxRounds = 6;
        struct State
        {
            std::vector<Part> parts;
            std::vector<StuckCut> cuts;
            std::vector<std::pair<Part, double>> whole; // per cut: the part before it, and what was trimmed with it
            double trimmedVolume = 0.0;
        };
        const auto stuckParts = [](const Assembly &assembly)
        { return std::count_if(assembly.steps.begin(), assembly.steps.end(), [](const auto &s) { return s.blocked; }); };

        State now{parts, {}, {}, 0.0}, best = now;
        auto assembly = Analyze(now.parts, grid, surfaceId, options.clearance);
        const auto trouble = [&] { return std::pair<std::size_t, std::size_t>(stuckParts(assembly), assembly.gaps); };
        auto least = trouble();
        if (least == std::pair<std::size_t, std::size_t>(0, 0))
        {
            return;
        }
        const auto review = [&]
        {
            assembly = Analyze(now.parts, grid, surfaceId, options.clearance);
            if (trouble() < least)
            {
                least = trouble();
                best = now;
            }
        };

        // A detail that only just catches would have to go in early, with its neighbors built around it. Trim those
        // first, so that they can go in last. What does not show is enough here.
        {
            const std::vector<std::uint8_t> all = [&]
            {
                std::vector<std::uint8_t> touching(now.parts.size());
                for (std::size_t index = 0; index < touching.size(); ++index)
                {
                    touching[index] = !assembly.walls[index].empty();
                }
                return touching;
            }();
            bool changed = false;
            for (std::size_t part = 0; part < now.parts.size(); ++part)
            {
                if (assembly.catches[part] < 0.01 || assembly.catches[part] > 0.1)
                {
                    continue;
                }
                const RescuePlanner planner(part, assembly, grid, all, options, options.clearance + 0.5 * grid.pitch);
                const auto plan = planner.Whole();
                double trimmed = 0.0;
                if (plan.cost > 6.0)
                {
                    continue;
                }
                auto made = planner.Carry(plan, now.parts[part].solid, trimmed);
                if (made.size() == 1)
                {
                    now.parts[part].solid = made[0].first;
                    now.parts[part].volume = now.parts[part].solid.Volume();
                    now.parts[part].wayOut = made[0].second;
                    now.trimmedVolume += trimmed;
                    changed = true;
                }
            }
            if (changed)
            {
                review();
            }
        }
        for (int round = 0; round < MaxRounds && stuckParts(assembly) > 0; ++round)
        {
            if (log)
            {
                log("  freeing parts that cannot be pushed in");
            }
            // The first step that is stuck, with everything that is still in place then.
            std::vector<std::uint8_t> inPlace(now.parts.size(), 0);
            for (std::size_t index = 0; index < now.parts.size(); ++index)
            {
                inPlace[index] = !assembly.walls[index].empty();
            }
            std::size_t step = 0;
            for (; !assembly.steps[step].blocked; ++step)
            {
                inPlace[assembly.steps[step].part] = 0;
            }

            // Work on the part itself or on what it catches on, whichever shows less.
            // The voxels are a rough measure: when a round was not enough, the next one leaves less to them.
            const double tolerance = options.clearance + (std::max)(0.2, 0.75 - 0.15 * round) * grid.pitch;
            const RescuePlanner stuck(assembly.steps[step].part, assembly, grid, inPlace, options, tolerance);
            const RescuePlanner blocker(assembly.blockers[step], assembly, grid, inPlace, options, tolerance);
            auto plans = stuck.Plans();
            for (auto &plan : blocker.Plans())
            {
                plans.push_back(std::move(plan));
            }
            std::stable_sort(plans.begin(), plans.end(), [](const Plan &a, const Plan &b) { return a.cost < b.cost; });
            std::vector<std::pair<manifold::Manifold, Vec3>> solids;
            std::size_t part = None;
            double trimmed = 0.0;
            // The first plan whose pieces stay whole when the clearance is taken off them, else the first that works.
            const auto staysWhole = [&](const manifold::Manifold &solid)
            {
                if (options.clearance <= 0.0)
                {
                    return true;
                }
                const auto shaved =
                    ShaveWalls(solid, ReadSurface(solid, surfaceId), 0.5 * options.clearance, grid.pitch).Decompose();
                return std::count_if(shaved.begin(), shaved.end(),
                                     [](const auto &piece) { return piece.Volume() > 1.0; }) == 1;
            };
            int carried = 0;
            for (std::size_t index = 0; index < plans.size() && index < 40 && carried < 6; ++index)
            {
                double off = 0.0;
                const auto &plan = plans[index];
                auto made = (plan.part == assembly.steps[step].part ? stuck : blocker)
                                .Carry(plan, now.parts[plan.part].solid, off);
                if (made.empty() || (round > 0 && made.size() == 1 && off < 1e-6)) // that would be the same again
                {
                    continue;
                }
                ++carried;
                const bool whole = std::all_of(made.begin(), made.end(),
                                               [&](const auto &piece) { return staysWhole(piece.first); });
                if (whole || solids.empty())
                {
                    solids = std::move(made);
                    part = plan.part;
                    trimmed = off;
                }
                if (whole)
                {
                    break;
                }
            }
            if (solids.empty())
            {
                break;
            }

            std::vector<Part> pieces;
            StuckCut cut;
            for (auto &[solid, wayOut] : solids)
            {
                const auto surface = ReadSurface(solid, surfaceId);
                const double area = std::accumulate(surface.areas.begin(), surface.areas.end(), 0.0);
                cut.pieces.push_back(part + pieces.size());
                pieces.push_back({now.parts[part].label, solid, solid.Volume(), area - surface.wallArea, wayOut});
            }
            // What follows the part moves back; one that is cut again is replaced by its pieces.
            for (auto &earlier : now.cuts)
            {
                std::vector<std::size_t> moved;
                for (const auto index : earlier.pieces)
                {
                    for (std::size_t k = 0; k < (index == part ? pieces.size() : 1); ++k)
                    {
                        moved.push_back(index + k + (index > part ? pieces.size() - 1 : 0));
                    }
                }
                earlier.pieces = std::move(moved);
            }
            if (pieces.size() > 1)
            {
                now.cuts.push_back(cut);
                now.whole.emplace_back(now.parts[part], trimmed);
            }
            now.trimmedVolume += trimmed;
            now.parts.erase(now.parts.begin() + static_cast<std::ptrdiff_t>(part));
            now.parts.insert(now.parts.begin() + static_cast<std::ptrdiff_t>(part),
                             std::make_move_iterator(pieces.begin()), std::make_move_iterator(pieces.end()));

            review();
        }

        // An early cut may turn out to be needless once the later ones are made: put such parts back together.
        for (std::size_t index = best.cuts.size(); index-- > 0;)
        {
            const auto &pieces = best.cuts[index].pieces;
            const auto first = pieces.front(), more = pieces.size() - 1;
            const bool cutAgain = std::count_if(best.cuts.begin(), best.cuts.end(),
                                                [&](const StuckCut &cut)
                                                {
                                                    return std::find_first_of(cut.pieces.begin(), cut.pieces.end(),
                                                                              pieces.begin(), pieces.end()) !=
                                                           cut.pieces.end();
                                                }) > 1;
            if (cutAgain)
            {
                continue;
            }
            now = best;
            now.parts[first] = best.whole[index].first;
            now.parts.erase(now.parts.begin() + static_cast<std::ptrdiff_t>(first + 1),
                            now.parts.begin() + static_cast<std::ptrdiff_t>(first + 1 + more));
            now.trimmedVolume -= best.whole[index].second;
            now.cuts.erase(now.cuts.begin() + static_cast<std::ptrdiff_t>(index));
            now.whole.erase(now.whole.begin() + static_cast<std::ptrdiff_t>(index));
            for (auto &cut : now.cuts)
            {
                for (auto &piece : cut.pieces)
                {
                    piece -= piece > first ? more : 0;
                }
            }
            assembly = Analyze(now.parts, grid, surfaceId, options.clearance);
            if (trouble() <= least)
            {
                least = trouble();
                best = std::move(now);
            }
        }
        parts = std::move(best.parts);
        report.cuts = std::move(best.cuts);
        report.trimmedVolume = best.trimmedVolume;
    }

    void AddJoints(std::vector<Part> &parts, const VoxelGrid &grid, int surfaceId,
                   const std::vector<std::string> &names, const JointOptions &options, JointReport &report,
                   const LogFunction &log)
    {
        report.ran = options.IsEnabled();
        if (!report.ran || parts.empty())
        {
            return;
        }
        const auto say = [&](const std::string &message)
        {
            if (log)
            {
                log("  " + message);
            }
        };
        if (options.pegs && options.clearance <= 0.0)
        {
            report.warnings.push_back("The pegs have no clearance, so they will hardly go into their pockets. "
                                      "0.15 to 0.2 mm suits most printers.");
        }

        say("looking for a way to put the parts together");
        auto assembly = Analyze(parts, grid, surfaceId, options.clearance);
        const auto &surfaces = assembly.surfaces;
        auto &owners = *assembly.owners;
        const auto &walls = assembly.walls;
        std::vector<std::uint8_t> inPlace(parts.size(), 0);
        report.steps = assembly.steps;
        for (std::size_t index = 0; index < report.steps.size(); ++index)
        {
            const auto &step = report.steps[index];
            if (step.blocked)
            {
                report.warnings.push_back(
                    names[step.part] + " cannot be pushed in: in the best direction, " +
                    Format(100.0 * step.blockedShare, 0) + "% of its wall catches, mostly on " +
                    names[assembly.blockers[index]] + ". " +
                    (options.cutStuck ? "No cut was found that helps. Recolor the model there."
                                      : "Recolor the model there, or cut one of the two in half."));
            }
        }

        // The solids as they were cut, to check the pegs against.
        std::vector<manifold::Manifold> uncut;
        for (const auto &part : parts)
        {
            uncut.push_back(part.solid);
        }

        if (options.clearance > 0.0)
        {
            say("opening a gap of " + Format(options.clearance, 2) + " mm between the parts");
            for (std::size_t index = 0; index < parts.size(); ++index)
            {
                if (surfaces[index].wallArea <= 0.0)
                {
                    continue;
                }
                const auto shaved = ShaveWalls(uncut[index], surfaces[index], 0.5 * options.clearance, grid.pitch);
                // Thin edges can come off as crumbs. Leave them out; more than one real piece is worth a warning.
                std::vector<manifold::Manifold> pieces;
                for (auto &piece : shaved.Decompose())
                {
                    if (piece.Volume() > 1.0)
                    {
                        pieces.push_back(std::move(piece));
                    }
                }
                if (pieces.empty())
                {
                    report.warnings.push_back(names[index] + " is too thin for the clearance and was left as it is.");
                    continue;
                }
                if (pieces.size() > 1)
                {
                    report.warnings.push_back("The clearance cuts " + names[index] + " into " +
                                              std::to_string(pieces.size()) + " loose pieces.");
                }
                parts[index].solid = manifold::Manifold::BatchBoolean(pieces, manifold::OpType::Add);
                report.removedVolume += uncut[index].Volume() - parts[index].solid.Volume();
            }
        }

        if (options.pegs)
        {
            say("placing pegs");
            // Which part is on the other side of each wall triangle: the one whose own wall lies there, facing back.
            std::vector<const Surface *> pointers;
            for (const auto &surface : surfaces)
            {
                pointers.push_back(&surface);
            }
            const WallIndex allWalls(pointers, 0.25 * grid.pitch);
            std::map<std::pair<std::size_t, std::size_t>, std::vector<Sample>> contacts;
            for (const auto &step : report.steps)
            {
                for (const auto &sample : walls[step.part])
                {
                    const auto hit = allWalls.Nearest(
                        sample.point, [&](std::size_t surface, std::size_t triangle)
                        {
                            return surface != step.part &&
                                   Dot(pointers[surface]->normals[triangle], sample.normal) < 0.0;
                        });
                    if (hit)
                    {
                        contacts[{step.part, hit->surface}].push_back(sample);
                    }
                }
            }

            std::fill(inPlace.begin(), inPlace.end(), std::uint8_t{1});
            for (const auto &step : report.steps)
            {
                inPlace[step.part] = 0;
                for (std::size_t other = 0; other < parts.size(); ++other)
                {
                    const auto contact = contacts.find({step.part, other});
                    if (!inPlace[other] || contact == contacts.end())
                    {
                        continue;
                    }
                    if (parts[step.part].IsDetail() || parts[other].IsDetail())
                    {
                        continue; // too fine for a peg: details are glued
                    }
                    const auto between = names[step.part] + " and " + names[other];
                    if (step.blocked)
                    {
                        report.warnings.push_back("No peg between " + between + ": the part cannot be pushed in.");
                        continue;
                    }
                    const auto pegs = PlacePegs(step.part, other, step.direction, contact->second, owners, parts,
                                                uncut, options);
                    if (pegs.empty())
                    {
                        // A narrow strip next to a wall that did get a peg needs none of its own.
                        double area = 0.0;
                        for (const auto &sample : contact->second)
                        {
                            area += sample.area;
                        }
                        const bool held = std::any_of(report.pegs.begin(), report.pegs.end(), [&](const Peg &peg)
                                                      { return peg.part == step.part || peg.pocket == step.part; });
                        const double needed = options.pegSize + 2.0 * (options.clearance + options.pocketWall);
                        if (held && area < needed * needed)
                        {
                            continue;
                        }
                        report.warnings.push_back(
                            "No peg fits between " + between + ": the wall is too small, too steep or too close to "
                            "the outside for a " + Format(options.pegSize, 1) + " x " + Format(options.pegLength, 1) +
                            " mm peg with " + Format(options.pocketWall, 1) + " mm around its pocket.");
                        continue;
                    }
                    if (pegs.front().first.size < options.pegSize)
                    {
                        report.warnings.push_back(
                            "The pegs between " + between + " were made smaller to fit: " +
                            Format(pegs.front().first.size, 1) + " x " + Format(pegs.front().first.length, 1) + " mm.");
                    }
                    for (const auto &[peg, root] : pegs)
                    {
                        parts[peg.part].solid += PegSolid(peg.base, peg.direction, peg.size, peg.length, root);
                        parts[peg.pocket].solid -= PocketSolid(peg.base, peg.direction, peg.size, peg.length,
                                                               options.clearance, root);
                        report.pegs.push_back(peg);
                    }
                }
            }
        }

        for (std::size_t index = 0; index < parts.size(); ++index)
        {
            parts[index].solid.NumTri(); // evaluate now rather than while writing
            parts[index].volume = parts[index].solid.Volume();
        }
    }

} // namespace mfa::split
