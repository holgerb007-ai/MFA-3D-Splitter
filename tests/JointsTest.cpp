// Splits small two-color models, adds clearance and pegs, and measures the results on the exact solids.
#include "split/Joints.hpp"
#include "split/Layout.hpp"
#include "split/BuildGuide.hpp"
#include "split/FitTest.hpp"
#include "split/Printers.hpp"
#include "split/Split.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace
{
    using namespace mfa::split;

    int failures = 0;

    void Check(bool ok, const std::string &what, double value)
    {
        std::cout << (ok ? "  ok    " : "  FAIL  ") << what << " (" << value << ")\n";
        failures += ok ? 0 : 1;
    }

    // A box centered on the origin with n[axis] cells along each axis, optionally blown up to a ball.
    LabeledMesh MakeModel(const Vec3 &size, const std::array<int, 3> &n, double ballRadius,
                          const std::function<bool(const Vec3 &)> &isRed)
    {
        LabeledMesh mesh;
        mesh.palette = {{255, 255, 255}, {200, 0, 0}};
        std::map<std::array<int, 3>, std::uint32_t> known;
        const auto vertex = [&](const std::array<int, 3> &key)
        {
            const auto [found, added] = known.try_emplace(key, static_cast<std::uint32_t>(mesh.positions.size()));
            if (added)
            {
                Vec3 p{};
                for (int axis = 0; axis < 3; ++axis)
                {
                    p[axis] = size[axis] * (double(key[axis]) / n[axis] - 0.5);
                }
                mesh.positions.push_back(ballRadius > 0.0 ? Scale(p, ballRadius / Length(p)) : p);
            }
            return found->second;
        };
        for (int axis = 0; axis < 3; ++axis)
        {
            const int u = (axis + 1) % 3, v = (axis + 2) % 3;
            for (int side = 0; side < 2; ++side)
            {
                for (int i = 0; i < n[u]; ++i)
                {
                    for (int j = 0; j < n[v]; ++j)
                    {
                        const auto corner = [&](int di, int dj)
                        {
                            std::array<int, 3> key{};
                            key[axis] = side * n[axis];
                            key[u] = i + di;
                            key[v] = j + dj;
                            return vertex(key);
                        };
                        auto a = corner(0, 0), b = corner(1, 0), c = corner(1, 1), d = corner(0, 1);
                        if (side == 0)
                        {
                            std::swap(b, d);
                        }
                        for (const Triangle &triangle : {Triangle{a, b, c}, Triangle{a, c, d}})
                        {
                            const auto center = Scale(Add(Add(mesh.positions[triangle[0]], mesh.positions[triangle[1]]),
                                                          mesh.positions[triangle[2]]), 1.0 / 3.0);
                            mesh.triangles.push_back(triangle);
                            mesh.labels.push_back(isRed(center) ? 1 : 0);
                        }
                    }
                }
            }
        }
        return mesh;
    }

    struct Outcome
    {
        std::vector<Part> before, after;
        JointReport report;
        int surfaceId = -1;
    };

    Outcome Run(const LabeledMesh &mesh, const JointOptions &options)
    {
        VolumeReport volume;
        const auto grid = BuildVolume(mesh, 96, volume);
        PartReport partReport;
        Outcome outcome;
        outcome.before = ExtractParts(mesh, grid, PartOptions{}, partReport, {});
        outcome.after = outcome.before;
        outcome.surfaceId = partReport.surfaceId;
        CutStuckParts(outcome.after, grid, outcome.surfaceId, options, outcome.report, {});
        AddJoints(outcome.after, grid, partReport.surfaceId, PartNames(outcome.after, mesh.palette), options,
                  outcome.report, {});
        for (const auto &warning : outcome.report.warnings)
        {
            std::cout << "  warning: " << warning << '\n';
        }
        return outcome;
    }

    double Overlap(const manifold::Manifold &a, const manifold::Manifold &b) { return (a ^ b).Volume(); }

    // The parts are sound, keep the gap, and slide apart along the planned direction without touching.
    void CheckFit(const Outcome &outcome, double clearance)
    {
        Check(outcome.after.size() == 2, "two parts", double(outcome.after.size()));
        for (std::size_t i = 0; i < outcome.after.size(); ++i)
        {
            const auto &solid = outcome.after[i].solid;
            Check(solid.Status() == manifold::Manifold::Error::NoError, "part is a valid solid", double(i));
            Check(solid.Decompose().size() == 1, "part is in one piece", double(solid.Decompose().size()));
            const auto was = outcome.before[i].solid.BoundingBox();
            const auto now = solid.BoundingBox();
            Check(was.Contains(now) || !outcome.report.pegs.empty(), "part did not grow", double(i));
        }
        const auto &step = outcome.report.steps.at(0);
        const auto &moving = outcome.after[step.part].solid;
        const auto &fixed = outcome.after[1 - step.part].solid;
        const double gap = moving.MinGap(fixed, 1.0);
        Check(std::abs(gap - clearance) < 0.15 * clearance, "gap between the parts, mm", gap);
        Check(!step.blocked, "there is a way out", step.blockedShare);
        for (const double distance : {0.0, 0.5, 1.5, 3.0, 4.5, 8.0})
        {
            const auto d = Scale(step.direction, distance);
            const double overlap = Overlap(moving.Translate({d[0], d[1], d[2]}), fixed);
            Check(overlap < 1e-6, "no contact after sliding " + std::to_string(distance) + " mm, mm^3", overlap);
        }
    }

    const Vec3 BarSize{60, 20, 20};
    const std::array<int, 3> BarCells{60, 20, 20};
    const auto RightHalf = [](const Vec3 &p) { return p[0] > 0.0; };

    void TestOff()
    {
        const auto outcome = Run(MakeModel(BarSize, BarCells, 0, RightHalf), {});
        Check(!outcome.report.ran, "nothing ran", 0);
        for (std::size_t i = 0; i < outcome.after.size(); ++i)
        {
            Check(outcome.after[i].volume == outcome.before[i].volume &&
                      outcome.after[i].solid.NumTri() == outcome.before[i].solid.NumTri(),
                  "part unchanged", double(i));
        }
    }

    void TestGap()
    {
        for (const double clearance : {0.15, 0.2})
        {
            JointOptions options;
            options.clearance = clearance;
            const auto outcome = Run(MakeModel(BarSize, BarCells, 0, RightHalf), options);
            CheckFit(outcome, clearance);
            Check(std::abs(outcome.report.removedVolume - 400.0 * clearance) < 20.0 * clearance,
                  "removed wall area x gap, mm^3", outcome.report.removedVolume);
            const auto a = outcome.after[0].solid.BoundingBox(), b = outcome.after[1].solid.BoundingBox();
            Check((std::min)(a.min.x, b.min.x) == -30.0 && (std::max)(a.max.x, b.max.x) == 30.0,
                  "outer surface did not move", (std::max)(a.max.x, b.max.x));
        }
    }

    void TestPegs()
    {
        JointOptions options;
        options.clearance = 0.2;
        options.pegs = true;
        const auto outcome = Run(MakeModel(BarSize, BarCells, 0, RightHalf), options);
        Check(outcome.report.pegs.size() == 2, "two pegs", double(outcome.report.pegs.size()));
        Check(outcome.report.warnings.empty(), "no warnings", double(outcome.report.warnings.size()));
        CheckFit(outcome, 0.2);
        const double sideways = Overlap(outcome.after[0].solid.Translate({0, 1.0, 0}), outcome.after[1].solid);
        Check(sideways > 5.0, "the pegs stop the parts from sliding sideways, mm^3", sideways);
    }

    void TestCurved()
    {
        JointOptions options;
        options.clearance = 0.2;
        options.pegs = true;
        const auto outcome =
            Run(MakeModel({2, 2, 2}, {40, 40, 40}, 25, [](const Vec3 &p) { return p[2] > 8.0; }), options);
        Check(!outcome.report.pegs.empty(), "pegs", double(outcome.report.pegs.size()));
        CheckFit(outcome, 0.2);
    }

    void TestLocked()
    {
        // A band around a ball: the ball is one piece through the middle, so the band cannot come off.
        JointOptions options;
        options.clearance = 0.2;
        options.pegs = true;
        const auto outcome =
            Run(MakeModel({2, 2, 2}, {40, 40, 40}, 25, [](const Vec3 &p) { return std::abs(p[2]) < 4.0; }), options);
        Check(outcome.report.steps.size() == 1 && outcome.report.steps[0].blocked, "found to be locked", 1);
        Check(outcome.report.pegs.empty(), "no pegs", double(outcome.report.pegs.size()));
        Check(outcome.report.warnings.size() == 2, "warned", double(outcome.report.warnings.size()));
    }

    // Takes the parts out in the order of the report, a little at a time, and returns the largest volume in which one
    // ever runs into those still in place.
    double WorstOverlap(const std::vector<Part> &parts, const JointReport &report, double distance, bool print)
    {
        std::vector<std::uint8_t> inPlace(parts.size(), 1);
        double worst = 0.0;
        for (const auto &step : report.steps)
        {
            inPlace[step.part] = 0;
            std::vector<manifold::Manifold> others;
            for (std::size_t other = 0; other < parts.size(); ++other)
            {
                if (inPlace[other])
                {
                    others.push_back(parts[other].solid);
                }
            }
            const auto rest = manifold::Manifold::BatchBoolean(others, manifold::OpType::Add);
            double most = 0.0;
            for (const double share : {0.0, 0.01, 0.02, 0.04, 0.07, 0.12, 0.2, 0.3, 0.45, 0.7, 1.0})
            {
                const auto d = Scale(step.direction, share * distance);
                most = (std::max)(most, Overlap(parts[step.part].solid.Translate({d[0], d[1], d[2]}), rest));
            }
            if (print)
            {
                std::cout << "    part " << step.part << (step.blocked ? " (stuck)" : "") << ": " << most << " mm^3\n";
            }
            worst = (std::max)(worst, most);
        }
        return worst;
    }

    void TestStuck()
    {
        // The band of TestLocked again: cut, it comes off.
        JointOptions options;
        options.clearance = 0.2;
        options.pegs = true;
        options.cutStuck = true;
        const auto outcome =
            Run(MakeModel({2, 2, 2}, {40, 40, 40}, 25, [](const Vec3 &p) { return std::abs(p[2]) < 4.0; }), options);
        Check(outcome.report.cuts.size() == 1, "one part cut", double(outcome.report.cuts.size()));
        Check(outcome.after.size() > outcome.before.size(), "more parts than before", double(outcome.after.size()));
        for (const auto &step : outcome.report.steps)
        {
            Check(!step.blocked, "comes out", double(step.part));
        }
        const double volume = [](const auto &parts)
        {
            double sum = 0.0;
            for (const auto &part : parts)
            {
                sum += part.volume;
            }
            return sum;
        }(outcome.before);
        Check(outcome.report.trimmedVolume < 0.01 * volume, "little taken off inside, mm^3", outcome.report.trimmedVolume);
        // FindWayOut lets less than a voxel (here 0.5 mm) catch.
        const double overlap = WorstOverlap(outcome.after, outcome.report, 60, false);
        Check(overlap < 0.001 * volume, "nothing but that in the way, mm^3", overlap);

        // What is not stuck stays whole.
        const auto bar = Run(MakeModel(BarSize, BarCells, 0, RightHalf), options);
        Check(bar.after.size() == 2 && bar.report.cuts.empty(), "the bar is not cut", double(bar.after.size()));
    }

    // A bar that stands out of a disc, like the letter on a cap: the disc lies in a recess of the block, the bar stands
    // on the floor of that recess, and low down it is joined to the recess's side.
    void TestDetails()
    {
        const auto block = manifold::Manifold::Cube({40, 40, 20}).Translate({-20, -20, 0});
        const auto bar = manifold::Manifold::Cube({12, 2, 3}).Translate({-6, -1, 18});
        const auto bridge = manifold::Manifold::Cube({15, 2, 1.5}).Translate({0, -1, 18});
        const auto whole = (block + bar).AsOriginal();
        const auto disc = manifold::Manifold::Cylinder(8, 10, 10, 96).Translate({0, 0, 18}) - bar - bridge;
        std::vector<Part> parts(2);
        parts[0].solid = whole - disc;
        parts[1].solid = whole ^ disc;
        parts[1].label = 1;
        for (auto &part : parts)
        {
            part.volume = part.solid.Volume();
        }
        const double volume = parts[0].volume + parts[1].volume;
        const auto untouched = parts;
        const int surfaceId = whole.OriginalID();
        DetailReport report;
        SeparateDetails(parts, whole, surfaceId, {}, report, {});
        Check(parts.size() == 2 && report.separated == 0, "off: nothing happens", double(parts.size()));

        DetailOptions options;
        options.enabled = true;
        SeparateDetails(parts, whole, surfaceId, options, report, {});
        Check(parts.size() == 3 && report.separated == 1, "one detail", double(parts.size()));
        Check(parts[1].IsDetail() && parts[1].label == 0 && parts[1].detailUp[2] > 0.999, "the bar, facing up",
              parts[1].detailUp[2]);
        Check(std::abs(parts[1].volume - 12.0 * 2.0 * 1.5) < 3.0, "down to where it is joined, mm^3", parts[1].volume);
        // The disc, less the 0.5 mm the detail is let into it and the joint beside the detail.
        Check(std::abs(parts[2].volume - (100.0 * 3.1416 * 2.0 - 12.0 - 10.8)) < 2.0, "the disc is closed, mm^3",
              parts[2].volume);
        double sum = 0.0;
        for (const auto &part : parts)
        {
            Check(part.solid.Decompose().size() == 1, "in one piece", double(part.solid.Decompose().size()));
            sum += part.solid.Volume();
        }
        Check(std::abs(sum - volume) < 0.01, "nothing lost, mm^3", sum - volume);

        const auto layout = PlanLayout(parts, {{255, 255, 255}, {200, 0, 0}}, BedArea{}, {}, surfaceId);
        Check(layout.placements[1].rotation[8] > 0.999, "printed on its back", layout.placements[1].rotation[8]);

        // A wide bar is no detail.
        parts = untouched;
        options.maxWidth = 1.0;
        SeparateDetails(parts, whole, surfaceId, options, report, {});
        Check(parts.size() == 2, "only fine ones", double(parts.size()));
    }

    void TestFitTest()
    {
        FitTestOptions options;
        options.output = std::filesystem::temp_directory_path() / "mfa_fit_test.3mf";
        options.layoutOptions.printer = "P1P";
        const auto result = WriteFitTest(options);
        Check(result.parts.size() == 3 && result.layout.plates.size() == 1, "a bar and two handles on one plate",
              double(result.parts.size()));
        const double bar = result.parts[0].solid.Decompose().size();
        Check(bar == 1, "the bar and its digits are one piece", bar);
        Check(std::filesystem::file_size(options.output) > 0, "file written", 0);
        // The pegs fit their pockets with exactly the gap that is written there.
        const Vec3 up{0, 0, 1}, base{0, 0, 0};
        for (const double clearance : options.clearances)
        {
            const auto pocket = PocketSolid(base, up, 4, 4, clearance, 1);
            const auto peg = PegSolid(base, up, 4, 4, 0);
            Check((peg - pocket).Volume() < 1e-9, "peg goes in", clearance);
            Check(pocket.Volume() > 16.0 * 5.0, "with room around it, mm^3", pocket.Volume());
        }
        std::filesystem::remove(options.output);
    }

    void TestGuide()
    {
        JointOptions options;
        options.clearance = 0.2;
        options.pegs = true;
        const auto outcome = Run(MakeModel(BarSize, BarCells, 0, RightHalf), options);
        const std::vector<Rgb> palette{{255, 255, 255}, {200, 0, 0}};
        const auto layout = PlanLayout(outcome.after, palette, BedArea{}, {}, outcome.surfaceId);
        const auto path = std::filesystem::temp_directory_path() / "mfa_guide.html";
        WriteBuildGuide(path, outcome.after, palette, outcome.report, layout, "a <bar>");
        std::ifstream file(path);
        const std::string html{std::istreambuf_iterator<char>(file), {}};
        std::size_t pictures = 0;
        for (auto at = html.find("<img"); at != std::string::npos; at = html.find("<img", at + 1))
        {
            ++pictures;
        }
        Check(pictures == 3, "the model, the first part and one step", double(pictures));
        Check(html.find("a &lt;bar>") != std::string::npos || html.find("a &lt;bar&gt;") != std::string::npos,
              "the name is escaped", 0);
        Check(BuildGuidePath("x/model_split.3mf").filename() == "model_split_guide.html", "file name", 0);
        file.close();
        std::filesystem::remove(path);
    }

    void TestSmall()
    {
        JointOptions options;
        options.clearance = 0.2;
        options.pegs = true;
        const auto thin = Run(MakeModel({30, 4, 4}, {60, 8, 8}, 0, RightHalf), options);
        Check(thin.report.pegs.empty() && thin.report.warnings.size() == 1, "4 mm bar: a warning, no peg",
              double(thin.report.warnings.size()));
        const auto smaller = Run(MakeModel({30, 6, 6}, {60, 12, 12}, 0, RightHalf), options);
        Check(smaller.report.pegs.size() == 1 && smaller.report.pegs[0].size < 4.0 &&
                  smaller.report.warnings.size() == 1,
              "6 mm bar: one smaller peg and a warning", double(smaller.report.pegs.size()));
    }

    // Where a model direction points on the plate.
    Vec3 Turned(const Placement &placement, const Vec3 &direction)
    {
        return Sub(Apply(placement, direction), Apply(placement, {0, 0, 0}));
    }

    void TestSideUp()
    {
        const std::vector<Rgb> palette{{255, 255, 255}, {200, 0, 0}};
        const auto plan = [&](const Outcome &outcome, bool sideUp)
        {
            LayoutOptions options;
            options.visibleSideUp = sideUp;
            return PlanLayout(outcome.after, palette, BedArea{}, options, outcome.surfaceId);
        };
        JointOptions pegs;
        pegs.clearance = 0.2;
        pegs.pegs = true;

        // A ball with a cap below the middle: the cap comes out upside down unless it is turned.
        const auto ball =
            Run(MakeModel({2, 2, 2}, {40, 40, 40}, 25, [](const Vec3 &p) { return p[2] < -8.0; }), pegs);
        const auto asModeled = plan(ball, false);
        const auto turned = plan(ball, true);
        Check(turned.visibleSideUpParts == 2, "ball: both parts turned", double(turned.visibleSideUpParts));
        for (std::size_t i = 0; i < ball.after.size(); ++i)
        {
            const Vec3 outside{0, 0, ball.after[i].label == 1 ? -1.0 : 1.0};
            Check(Turned(asModeled.placements[i], {0, 0, 1})[2] > 0.999, "off: as modeled", double(i));
            Check(Turned(turned.placements[i], outside)[2] > 1.0 - 1e-9, "the outside faces up", double(i));
            const auto box = ball.after[i].solid.BoundingBox();
            const double lowest = (std::min)(Apply(turned.placements[i], {0, 0, box.min.z})[2],
                                             Apply(turned.placements[i], {0, 0, box.max.z})[2]);
            Check(std::abs(lowest) < 1e-6, "rests on the bed, mm", lowest);
        }

        // Half bars stand on their flat cut.
        const auto bar = Run(MakeModel(BarSize, BarCells, 0, RightHalf), {});
        const auto standing = plan(bar, true);
        for (std::size_t i = 0; i < bar.after.size(); ++i)
        {
            const Vec3 outside{bar.after[i].label == 1 ? 1.0 : -1.0, 0, 0};
            Check(Turned(standing.placements[i], outside)[2] > 1.0 - 1e-9, "the cut lies flat on the bed", double(i));
        }

        // A band and the ball through it are seen from all around: they stay as modeled.
        const auto band =
            Run(MakeModel({2, 2, 2}, {40, 40, 40}, 25, [](const Vec3 &p) { return std::abs(p[2]) < 4.0; }), {});
        Check(plan(band, true).visibleSideUpParts == 0, "band: nothing turned", 0);
    }

    void TestBed()
    {
        // The plates have to be as far apart as the project's printer has them in the slicer.
        const auto read = [](const std::string &area)
        { return ReadBedArea("{\"extruder_printable_area\": [], \"printable_area\": [" + area + "], \"x\": \"1\"}"); };
        const auto large = read(R"("0x0", "330x0", "330x320", "0x320")");
        Check(large.fromProject && large.width == 330 && large.depth == 320, "330 x 320 bed, width in mm", large.width);
        const auto second = PlateOrigin(3, 4, large);
        Check(std::abs(second[0] - 396) < 1e-9 && std::abs(second[1] + 384) < 1e-9, "1.2 beds apart, mm", second[0]);
        const auto moved = read(R"("-90.5x-90", "89.5x-90", "89.5x90", "-90.5x90")");
        Check(moved.width == 180 && moved.minX == -90.5 && moved.minY == -90, "bed around its center, mm", moved.minX);
        Check(!read("").fromProject && !ReadBedArea(std::nullopt).fromProject, "no bed: the default", 0);
    }

    void TestPrinter()
    {
        const std::vector<Rgb> palette{{255, 255, 255}, {200, 0, 0}};
        const std::optional<std::string> source(R"({"filament_colour": ["#FFFFFF", "#C80000", "#000000"],
            "filament_type": ["PETG", "PETG", "PA-CF"], "printable_area": ["0x0", "330x0", "330x320", "0x320"],
            "printer_model": "Bambu Lab H3C"})");
        const auto has = [](const std::string &json, const std::string &text) { return json.find(text) != std::string::npos; };
        for (const auto &printer : Printers())
        {
            std::vector<std::string> warnings;
            const auto json = SettingsForPrinter(printer, source, palette, warnings);
            const auto bed = ReadBedArea(json);
            Check(bed.fromProject && bed.width == printer.width && bed.depth == printer.depth, printer.name, bed.width);
        }
        const auto *p1p = FindPrinter("bambu lab p1p");
        Check(p1p && FindPrinter("x1c") && FindPrinter("A1-Mini") && !FindPrinter("") && !FindPrinter("P9"), "names", 0);

        std::vector<std::string> warnings;
        const auto json = SettingsForPrinter(*p1p, source, palette, warnings);
        Check(has(json, R"(["Generic PETG @BBL P1P", "Generic PETG @BBL P1P", "Generic PLA @BBL P1P"])") &&
                  has(json, R"(["#FFFFFF", "#C80000", "#000000"])"), "the filaments keep material and color", 0);
        Check(warnings.size() == 1, "one warning about PA-CF", double(warnings.size()));
        Check(SettingsForPrinter(*FindPrinter("H3C"), source, palette, warnings) == *source, "same printer: unchanged", 0);
        Check(has(SettingsForPrinter(*p1p, std::nullopt, palette, warnings), R"(["#FFFFFF", "#C80000"])"),
              "no project: the palette", 0);
    }
} // namespace

int main(int argc, char **argv)
{
    const std::map<std::string_view, void (*)()> cases{{"off", TestOff},       {"gap", TestGap},
                                                      {"pegs", TestPegs},     {"curved", TestCurved},
                                                      {"locked", TestLocked}, {"stuck", TestStuck}, {"details", TestDetails},
                                                      {"fittest", TestFitTest},
                                                      {"guide", TestGuide}, {"small", TestSmall},
                                                      {"sideup", TestSideUp}, {"bed", TestBed}, {"printer", TestPrinter}};
    if (argc == 3 && std::string_view(argv[1]) == "assemble")
    {
        // Not one of the tests: splits a file with everything on and takes the result apart again.
        SplitOptions options;
        options.input = argv[2];
        options.output = std::filesystem::temp_directory_path() / "mfa_assemble.3mf";
        options.jointOptions = {.clearance = 0.2, .pegs = true, .cutStuck = true};
        options.detailOptions.enabled = true;
        const auto result = RunSplit(options);
        std::cout << "worst overlap " << WorstOverlap(result.partSolids, result.joints, 90, true) << " mm^3\n";
        return 0;
    }
    for (const auto &[name, run] : cases)
    {
        if (argc < 2 || name == argv[1])
        {
            std::cout << name << '\n';
            run();
        }
    }
    return failures == 0 ? 0 : 1;
}
