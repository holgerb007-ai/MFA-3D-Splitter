#include "BuildGuide.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <stdexcept>

// Its own copy, so the command-line tool needs nothing else of the engine and the gui's copy is not in the way.
#define STB_IMAGE_WRITE_STATIC
#define STB_IMAGE_WRITE_IMPLEMENTATION
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif
#include "../../../engine/libs/libconfig/stb_image/stb_image_write.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace mfa::split
{
    namespace
    {
        constexpr std::size_t None = (std::numeric_limits<std::size_t>::max)();
        constexpr double Pi = 3.14159265358979323846;

        Vec3 Normalized(const Vec3 &v)
        {
            const double length = Length(v);
            return length > 0.0 ? Scale(v, 1.0 / length) : Vec3{0, 0, 1};
        }

        // ------------------------------------------------------------------------------------------------------------
        // Pictures: parallel projection, one light, a dark line around every part
        // ------------------------------------------------------------------------------------------------------------

        struct Body
        {
            std::vector<Vec3> positions;
            std::vector<Triangle> triangles;
            std::vector<Vec3> normals;
            std::vector<std::pair<Vec3, Vec3>> samples; // points spread over the surface with their normals
            Bounds bounds;
        };

        Body ReadBody(const manifold::Manifold &solid)
        {
            const auto mesh = solid.GetMeshGL64();
            Body body;
            body.positions.resize(mesh.NumVert());
            for (std::size_t vertex = 0; vertex < body.positions.size(); ++vertex)
            {
                const auto *xyz = &mesh.vertProperties[vertex * mesh.numProp];
                body.positions[vertex] = {xyz[0], xyz[1], xyz[2]};
                body.bounds.Add(body.positions[vertex]);
            }
            body.triangles.resize(mesh.NumTri());
            body.normals.resize(body.triangles.size());
            double total = 0.0;
            for (std::size_t index = 0; index < body.triangles.size(); ++index)
            {
                for (std::size_t corner = 0; corner < 3; ++corner)
                {
                    body.triangles[index][corner] = static_cast<std::uint32_t>(mesh.triVerts[index * 3 + corner]);
                }
                const auto area = AreaVector(body.positions, body.triangles[index]);
                total += 0.5 * Length(area);
                body.normals[index] = Normalized(area);
            }
            constexpr double Samples = 8000.0;
            double sum = 0.0, next = 0.0;
            for (std::size_t index = 0; index < body.triangles.size(); ++index)
            {
                const auto &[a, b, c] = body.triangles[index];
                sum += TriangleArea(body.positions, body.triangles[index]);
                for (int k = 1; next < sum; next += total / Samples, ++k)
                {
                    double u = std::fmod(0.33 + 0.754877666 * k, 1.0), v = std::fmod(0.33 + 0.569840291 * k, 1.0);
                    if (u + v > 1.0)
                    {
                        u = 1.0 - u;
                        v = 1.0 - v;
                    }
                    const auto &from = body.positions[a];
                    body.samples.emplace_back(Add(from, Add(Scale(Sub(body.positions[b], from), u),
                                                            Scale(Sub(body.positions[c], from), v))),
                                              body.normals[index]);
                }
            }
            return body;
        }

        struct View
        {
            Vec3 right{1, 0, 0}, up{0, 0, 1}, toEye{0, -1, 0};
        };

        // Turned around the model (0 = from the front) and raised, in degrees.
        View LookFrom(double turn, double raise)
        {
            const double a = turn * Pi / 180.0, b = raise * Pi / 180.0;
            View view;
            view.toEye = {std::sin(a) * std::cos(b), -std::cos(a) * std::cos(b), std::sin(b)};
            view.right = {std::cos(a), std::sin(a), 0.0};
            view.up = Cross(view.toEye, view.right);
            return view;
        }

        struct Shown
        {
            std::size_t part = 0;
            Vec3 offset{0, 0, 0};
            Vec3 color{0, 0, 0}; // 0..1
        };

        class Picture
        {
        public:
            Picture(int width, int height)
                : mWidth(width), mHeight(height), mDepth(static_cast<std::size_t>(width) * height),
                  mOwner(mDepth.size()), mColor(mDepth.size())
            {
                Clear();
            }

            void Clear()
            {
                std::fill(mDepth.begin(), mDepth.end(), -std::numeric_limits<double>::infinity());
                std::fill(mOwner.begin(), mOwner.end(), None);
                std::fill(mColor.begin(), mColor.end(), Vec3{0.93, 0.945, 0.96});
            }

            // Fits the corners of everything shown into the picture, which covers at least `smallest` mm.
            void Frame(const View &view, const std::vector<Body> &bodies, const std::vector<Shown> &shown,
                       double smallest = 1e-6)
            {
                mView = view;
                double low[2] = {1e300, 1e300}, high[2] = {-1e300, -1e300};
                for (const auto &item : shown)
                {
                    const auto &bounds = bodies[item.part].bounds;
                    for (int corner = 0; corner < 8 && !bounds.IsEmpty(); ++corner)
                    {
                        Vec3 p{};
                        for (int axis = 0; axis < 3; ++axis)
                        {
                            p[axis] = (corner >> axis & 1 ? bounds.max : bounds.min)[axis] + item.offset[axis];
                        }
                        const double at[2] = {Dot(p, view.right), Dot(p, view.up)};
                        for (int axis = 0; axis < 2; ++axis)
                        {
                            low[axis] = (std::min)(low[axis], at[axis]);
                            high[axis] = (std::max)(high[axis], at[axis]);
                        }
                    }
                }
                mScale = 0.92 * (std::min)(mWidth / (std::max)(high[0] - low[0], smallest),
                                           mHeight / (std::max)(high[1] - low[1], smallest));
                mCenter[0] = 0.5 * (low[0] + high[0]);
                mCenter[1] = 0.5 * (low[1] + high[1]);
            }

            [[nodiscard]] std::array<double, 3> Project(const Vec3 &p) const
            {
                return {0.5 * mWidth + (Dot(p, mView.right) - mCenter[0]) * mScale,
                        0.5 * mHeight - (Dot(p, mView.up) - mCenter[1]) * mScale, Dot(p, mView.toEye)};
            }

            void Draw(const Body &body, const Shown &item)
            {
                const auto light = Normalized(Add(Add(Scale(mView.toEye, 0.8), Scale(mView.up, 0.5)),
                                                  Scale(mView.right, -0.35)));
                std::vector<std::array<double, 3>> points(body.positions.size());
                for (std::size_t vertex = 0; vertex < points.size(); ++vertex)
                {
                    points[vertex] = Project(Add(body.positions[vertex], item.offset));
                }
                for (std::size_t index = 0; index < body.triangles.size(); ++index)
                {
                    if (Dot(body.normals[index], mView.toEye) <= 0.0)
                    {
                        continue;
                    }
                    const auto &a = points[body.triangles[index][0]], &b = points[body.triangles[index][1]],
                               &c = points[body.triangles[index][2]];
                    const double area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
                    if (area == 0.0)
                    {
                        continue;
                    }
                    const int x0 = (std::max)(0, static_cast<int>(std::ceil((std::min)({a[0], b[0], c[0]}) - 0.5)));
                    const int x1 = (std::min)(mWidth - 1,
                                              static_cast<int>(std::floor((std::max)({a[0], b[0], c[0]}) - 0.5)));
                    const int y0 = (std::max)(0, static_cast<int>(std::ceil((std::min)({a[1], b[1], c[1]}) - 0.5)));
                    const int y1 = (std::min)(mHeight - 1,
                                              static_cast<int>(std::floor((std::max)({a[1], b[1], c[1]}) - 0.5)));
                    const double shade = 0.45 + 0.6 * (std::max)(0.0, Dot(body.normals[index], light));
                    for (int y = y0; y <= y1; ++y)
                    {
                        for (int x = x0; x <= x1; ++x)
                        {
                            const double px = x + 0.5, py = y + 0.5;
                            const double v = ((px - a[0]) * (c[1] - a[1]) - (py - a[1]) * (c[0] - a[0])) / area;
                            const double w = ((b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0])) / area;
                            if (v < -1e-9 || w < -1e-9 || v + w > 1.0 + 1e-9)
                            {
                                continue;
                            }
                            const double depth = a[2] + v * (b[2] - a[2]) + w * (c[2] - a[2]);
                            const auto pixel = static_cast<std::size_t>(y) * mWidth + x;
                            if (depth > mDepth[pixel])
                            {
                                mDepth[pixel] = depth;
                                mOwner[pixel] = item.part;
                                // Black gets a little light too, or its shape could not be seen.
                                mColor[pixel] = Scale(Add(Scale(item.color, 0.88), Vec3{0.1, 0.1, 0.1}), shade);
                            }
                        }
                    }
                }
            }

            // Only marks which part is in front, from its samples: rough, but fast enough to compare many views.
            void Mark(const Body &body, std::size_t part, const Vec3 &offset = {0, 0, 0})
            {
                for (const auto &[point, normal] : body.samples)
                {
                    if (Dot(normal, mView.toEye) <= 0.0)
                    {
                        continue;
                    }
                    const auto at = Project(Add(point, offset));
                    const int x = static_cast<int>(at[0]), y = static_cast<int>(at[1]);
                    if (x < 0 || y < 0 || x >= mWidth || y >= mHeight)
                    {
                        continue;
                    }
                    const auto pixel = static_cast<std::size_t>(y) * mWidth + x;
                    if (at[2] > mDepth[pixel])
                    {
                        mDepth[pixel] = at[2];
                        mOwner[pixel] = part;
                    }
                }
            }

            [[nodiscard]] std::size_t Count(std::size_t part) const
            {
                return static_cast<std::size_t>(std::count(mOwner.begin(), mOwner.end(), part));
            }

            // Dark where one part ends, or where the same part steps back by more than `step` mm.
            void Outline(double step)
            {
                auto colors = mColor;
                for (int y = 1; y + 1 < mHeight; ++y)
                {
                    for (int x = 1; x + 1 < mWidth; ++x)
                    {
                        const auto pixel = static_cast<std::size_t>(y) * mWidth + x;
                        bool edge = false;
                        for (const auto other : {pixel - 1, pixel + 1, pixel - mWidth, pixel + mWidth})
                        {
                            edge = edge || mOwner[other] != mOwner[pixel] ||
                                   (mOwner[pixel] != None && mDepth[pixel] - mDepth[other] > step);
                        }
                        if (edge)
                        {
                            colors[pixel] = Scale(mColor[pixel], 0.25);
                        }
                    }
                }
                mColor = std::move(colors);
            }

            // From one point of the model to another, on top of everything.
            void Arrow(const Vec3 &from, const Vec3 &to, double width)
            {
                const auto a = Project(from), b = Project(to);
                const double dx = b[0] - a[0], dy = b[1] - a[1], length = std::hypot(dx, dy);
                if (length < 2.0 * width)
                {
                    return; // it points at or away from the eye
                }
                const double head = (std::min)(5.0 * width, 0.5 * length);
                for (const bool halo : {true, false})
                {
                    const double border = halo ? 0.5 * width : 0.0;
                    for (int y = 0; y < mHeight; ++y)
                    {
                        for (int x = 0; x < mWidth; ++x)
                        {
                            const double px = x + 0.5 - a[0], py = y + 0.5 - a[1];
                            const double along = (px * dx + py * dy) / length;
                            const double aside = std::abs(px * dy - py * dx) / length;
                            const bool shaft = along > -border && along < length - head + border &&
                                               aside < 0.5 * width + border;
                            const bool tip = along > length - head - border && along < length + 2.0 * border &&
                                             aside < (length + 2.0 * border - along) * 0.55;
                            if (shaft || tip)
                            {
                                mColor[static_cast<std::size_t>(y) * mWidth + x] =
                                    halo ? Vec3{1, 1, 1} : Vec3{0.90, 0.30, 0.05};
                            }
                        }
                    }
                }
            }

            // The picture at half its size (so edges come out smooth) as a PNG.
            [[nodiscard]] std::string Png() const
            {
                const int width = mWidth / 2, height = mHeight / 2;
                std::vector<std::uint8_t> bytes(static_cast<std::size_t>(width) * height * 3);
                for (int y = 0; y < height; ++y)
                {
                    for (int x = 0; x < width; ++x)
                    {
                        const auto first = static_cast<std::size_t>(2 * y) * mWidth + 2 * x;
                        for (int channel = 0; channel < 3; ++channel)
                        {
                            const double sum = mColor[first][channel] + mColor[first + 1][channel] +
                                               mColor[first + mWidth][channel] + mColor[first + mWidth + 1][channel];
                            bytes[(static_cast<std::size_t>(y) * width + x) * 3 + channel] =
                                static_cast<std::uint8_t>(std::clamp(sum / 4.0, 0.0, 1.0) * 255.0 + 0.5);
                        }
                    }
                }
                std::string png;
                stbi_write_png_to_func(
                    [](void *context, void *data, int size)
                    { static_cast<std::string *>(context)->append(static_cast<const char *>(data), size); },
                    &png, width, height, 3, bytes.data(), width * 3);
                return png;
            }

        private:
            int mWidth, mHeight;
            std::vector<double> mDepth;
            std::vector<std::size_t> mOwner;
            std::vector<Vec3> mColor;
            View mView;
            double mScale = 1.0;
            double mCenter[2] = {0, 0};
        };

        std::string Base64(const std::string &bytes)
        {
            constexpr char Digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
            std::string text;
            text.reserve(bytes.size() * 4 / 3 + 4);
            for (std::size_t i = 0; i < bytes.size(); i += 3)
            {
                std::uint32_t group = 0;
                for (std::size_t k = 0; k < 3; ++k)
                {
                    group = group << 8 | (i + k < bytes.size() ? static_cast<std::uint8_t>(bytes[i + k]) : 0u);
                }
                for (std::size_t k = 0; k < 4; ++k)
                {
                    text += i + k > bytes.size() ? '=' : Digits[group >> (18 - 6 * k) & 63u];
                }
            }
            return text;
        }

        std::string Escaped(const std::string &text)
        {
            std::string escaped;
            for (const char c : text)
            {
                escaped += c == '<' ? "&lt;" : c == '>' ? "&gt;" : c == '&' ? "&amp;" : std::string(1, c);
            }
            return escaped;
        }

        // Where a part that leaves along `out` comes from, seen from the front of the model (its -y side).
        std::string ComesFrom(const Vec3 &out)
        {
            std::vector<std::pair<double, const char *>> sides{
                {out[2], "above"}, {-out[2], "below"}, {out[0], "the right"}, {-out[0], "the left"},
                {-out[1], "the front"}, {out[1], "the back"}};
            std::sort(sides.begin(), sides.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
            std::string text = std::string("from ") + sides[0].second;
            return sides[1].first > 0.35 ? text + " and " + sides[1].second : text;
        }
    } // namespace

    std::filesystem::path BuildGuidePath(const std::filesystem::path &output)
    {
        auto name = output.stem();
        name += "_guide.html";
        return output.parent_path() / name;
    }

    void WriteBuildGuide(const std::filesystem::path &path, const std::vector<Part> &parts,
                         const std::vector<Rgb> &palette, const JointReport &joints, const Layout &layout,
                         const std::string &name)
    {
        constexpr int Width = 1440, Height = 1080; // twice what the page shows
        const auto names = PartNames(parts, palette);
        std::vector<Body> bodies;
        Bounds all;
        for (const auto &part : parts)
        {
            bodies.push_back(ReadBody(part.solid));
            if (!bodies.back().bounds.IsEmpty())
            {
                all.Add(bodies.back().bounds.min);
                all.Add(bodies.back().bounds.max);
            }
        }
        const double diagonal = all.IsEmpty() ? 1.0 : Length(all.Size());
        const auto colorOf = [&](std::size_t part)
        {
            const auto color = palette[parts[part].label];
            return Vec3{color.r / 255.0, color.g / 255.0, color.b / 255.0};
        };
        // Parts that are already in place step back behind the new one.
        const auto faded = [&](std::size_t part) { return Add(Scale(colorOf(part), 0.45), Vec3{0.45, 0.46, 0.47}); };

        std::vector<std::uint8_t> taken(parts.size(), 0);
        for (const auto &step : joints.steps)
        {
            taken[step.part] = 1;
        }

        std::string html;
        const auto picture = [&](Picture &drawing, const char *alt)
        { html += "<img alt=\"" + std::string(alt) + "\" src=\"data:image/png;base64," + Base64(drawing.Png()) + "\">\n"; };
        const auto label = [&](std::size_t part)
        {
            return "<span class=\"swatch\" style=\"background:" + ToHex(palette[parts[part].label]) + "\"></span><b>" +
                   names[part] + "</b>" +
                   (layout.mode == LayoutMode::Plates && part < layout.placements.size()
                        ? " <small>(plate " + std::to_string(layout.placements[part].plate + 1) + ")</small>"
                        : std::string());
        };

        html += "<!DOCTYPE html>\n<html lang=\"en\"><head><meta charset=\"utf-8\"><title>" + Escaped(name) +
                ": build guide</title>\n<meta name=\"viewport\" content=\"width=device-width\">\n<style>\n"
                "body{font-family:sans-serif;color:#1c2430;background:#fff;max-width:760px;margin:24px auto;"
                "padding:0 16px;line-height:1.45}\n"
                "img{width:100%;max-width:720px;border-radius:8px;display:block;margin-top:8px}\n"
                ".step{margin:28px 0;break-inside:avoid}h2{font-size:19px;margin:0}p{margin:6px 0}\n"
                ".swatch{display:inline-block;width:14px;height:14px;border:1px solid #555;border-radius:3px;"
                "margin-right:6px;vertical-align:-2px;print-color-adjust:exact;-webkit-print-color-adjust:exact}\n"
                "small{color:#5a6472}.warn{color:#a33a00}li{margin:3px 0}\n</style></head><body>\n<h1>" +
                Escaped(name) + "</h1>\n<p>" + std::to_string(parts.size()) + " parts, " +
                std::to_string(joints.pegs.size()) +
                " pegs. The new part has its full color, the arrow shows which way it goes in. Try every part dry "
                "before you glue.</p>\n";

        // All parts in place, from the front.
        Picture drawing(Width, Height);
        const auto front = LookFrom(25, 20);
        {
            std::vector<Shown> shown;
            for (std::size_t part = 0; part < parts.size(); ++part)
            {
                shown.push_back({part, {0, 0, 0}, colorOf(part)});
            }
            drawing.Frame(front, bodies, shown);
            for (const auto &item : shown)
            {
                drawing.Draw(bodies[item.part], item);
            }
            drawing.Outline(0.02 * diagonal);
            html += "<div class=\"step\"><h2>The finished model</h2>\n";
            picture(drawing, "The finished model");
            html += "</div>\n";
        }

        // The base: what never comes out. Shells that touch nothing have no step either.
        std::vector<Shown> placed;
        std::vector<std::size_t> loose;
        std::size_t base = None;
        for (std::size_t part = 0; part < parts.size(); ++part)
        {
            if (!taken[part] && (base == None || parts[part].volume > parts[base].volume))
            {
                base = part;
            }
        }
        for (std::size_t part = 0; part < parts.size(); ++part)
        {
            if (!taken[part] && part != base)
            {
                loose.push_back(part);
            }
        }
        const auto total = std::to_string(joints.steps.size() + 1);
        if (base != None)
        {
            placed.push_back({base, {0, 0, 0}, colorOf(base)});
            drawing.Clear();
            drawing.Frame(front, bodies, placed);
            drawing.Draw(bodies[base], placed.back());
            drawing.Outline(0.02 * diagonal);
            html += "<div class=\"step\"><h2>1 of " + total + "</h2>\n<p>Start with " + label(base) + ".</p>\n";
            picture(drawing, "The first part");
            html += "</div>\n";
        }

        double lastTurn = 25.0;
        std::size_t number = 1;
        for (auto step = joints.steps.rbegin(); step != joints.steps.rend(); ++step)
        {
            ++number;
            const auto part = step->part;
            const auto &out = step->direction;
            // Far enough out to clear what is in place, but still in the picture.
            double reach = -1e300, start = 1e300;
            for (const auto &item : placed)
            {
                for (const auto &p : bodies[item.part].positions)
                {
                    reach = (std::max)(reach, Dot(p, out));
                }
            }
            for (const auto &p : bodies[part].positions)
            {
                start = (std::min)(start, Dot(p, out));
            }
            const bool tiny = Length(bodies[part].bounds.Size()) < 0.3 * diagonal;
            const double distance =
                std::clamp(reach - start + 0.05 * diagonal, 0.15 * diagonal, (tiny ? 0.3 : 0.7) * diagonal);

            for (auto &item : placed)
            {
                item.color = faded(item.part);
            }
            auto shown = placed;
            shown.push_back({part, Scale(out, distance), colorOf(part)});

            // A small part gets a closer look.
            const std::vector<Shown> near{{part, {0, 0, 0}, {}}, {part, Scale(out, distance), {}}};
            const auto frame = [&](Picture &target, const View &view)
            { target.Frame(view, bodies, tiny ? near : shown, tiny ? 0.4 * diagonal : 1e-6); };

            // Look from where the way in runs across the picture and the place the part goes to can be seen.
            double bestScore = -1.0, bestTurn = 25.0;
            View view = front;
            Picture small(72, 54);
            for (const double raise : {20.0, 50.0, -25.0})
            {
                for (int i = 0; i < 12; ++i)
                {
                    const double turn = 25.0 + 30.0 * i;
                    const auto candidate = LookFrom(turn, raise);
                    const double across = std::sqrt((std::max)(0.0, 1.0 - std::pow(Dot(candidate.toEye, out), 2.0)));
                    if (across < 0.35)
                    {
                        continue;
                    }
                    small.Clear();
                    frame(small, candidate);
                    small.Mark(bodies[part], part);
                    const double whole = static_cast<double>((std::max)(small.Count(part), std::size_t{1}));
                    for (const auto &item : placed)
                    {
                        small.Mark(bodies[item.part], item.part);
                    }
                    double seen = static_cast<double>(small.Count(part)) / whole;
                    small.Mark(bodies[part], None - 1, Scale(out, distance));
                    seen *= (std::min)(1.0, 0.3 + 1.4 * static_cast<double>(small.Count(None - 1)) / whole);
                    const auto turned = [](double from, double to)
                    { return std::abs(std::remainder(from - to, 360.0)) / 180.0; };
                    const double score = (std::min)(across, 0.85) * (0.2 + seen) *
                                         (1.0 - 0.15 * turned(turn, 25.0) - 0.15 * turned(turn, lastTurn)) *
                                         (raise < 0.0 ? 0.8 : 1.0);
                    if (score > bestScore)
                    {
                        bestScore = score;
                        bestTurn = turn;
                        view = candidate;
                    }
                }
            }
            lastTurn = bestTurn;

            drawing.Clear();
            frame(drawing, view);
            for (const auto &item : shown)
            {
                drawing.Draw(bodies[item.part], item);
            }
            drawing.Outline(0.02 * diagonal);
            const auto center = Scale(Add(bodies[part].bounds.min, bodies[part].bounds.max), 0.5);
            drawing.Arrow(Add(center, Scale(out, distance)), center, 0.006 * Width);

            std::size_t pegs = 0;
            for (const auto &peg : joints.pegs)
            {
                const auto other = peg.part == part ? peg.pocket : peg.pocket == part ? peg.part : None;
                pegs += std::any_of(placed.begin(), placed.end(),
                                    [&](const Shown &item) { return item.part == other; })
                            ? 1 : 0;
            }
            html += "<div class=\"step\"><h2>" + std::to_string(number) + " of " + total + "</h2>\n<p>" + label(part) +
                    " goes in " + ComesFrom(out) +
                    (pegs ? ", on " + std::to_string(pegs) + (pegs == 1 ? " peg" : " pegs") : std::string(", no pegs: glue it")) +
                    ".</p>\n" +
                    (step->blocked ? "<p class=\"warn\">This part does not go in as it is: it catches on the others. Bend "
                                     "it in, file it, or cut it in two.</p>\n"
                                   : "");
            picture(drawing, "The next part and where it goes");
            html += "</div>\n";
            placed.push_back({part, {0, 0, 0}, colorOf(part)});
        }
        if (!loose.empty())
        {
            html += "<div class=\"step\"><h2>Parts that touch no other</h2>\n<ul>\n";
            for (const auto part : loose)
            {
                html += "<li>" + label(part) + "</li>\n";
            }
            html += "</ul></div>\n";
        }
        html += "</body></html>\n";

        if (!path.parent_path().empty())
        {
            std::filesystem::create_directories(path.parent_path());
        }
        std::ofstream file(path, std::ios::binary | std::ios::trunc);
        file.write(html.data(), static_cast<std::streamsize>(html.size()));
        file.close();
        if (file.fail())
        {
            throw std::runtime_error("The build guide could not be written to " + path.string());
        }
    }

} // namespace mfa::split
