# MFA 3D Splitter

**Turn a color-painted 3D model into solid single-color pieces you can print separately and put back together.**

![A painted model is split into solid color pieces, which are then pulled apart](docs/images/split-demo.gif)

You paint a model in Bambu Studio or OrcaSlicer, or download one already painted. MFA 3D Splitter cuts it into
watertight parts, one solid part per color region, and lays them out in a single 3MF project with a build plate per
color. Each plate prints in a single filament, with no color changes.

## Why split by color?

Printing a painted model in one go on a single-nozzle multi-material printer (an AMS, an MMU, a filament changer) means
a filament change, and a purge, every time a layer switches color:

- **Waste:** a model with many small color details can purge more filament than the model itself uses.
- **Time:** hundreds of color changes can add hours to a print.
- **Hardware:** you need a multi-material unit at all.

Printing the colors as separate pieces avoids all three. Every piece prints in one filament with no swaps, on any
printer, and you glue or press the pieces together afterwards.

Doing that split by hand is tedious: paint only exists on the surface, so you have to decide where each color goes
*inside* the model, then cut it into closed solids that still fit together. This tool does that for you:

1. **Reads the colors** from Bambu Studio / OrcaSlicer paint (the painted triangles in the project file) or from
   standard 3MF colors and materials, and merges colors that are visually the same.
2. **Cleans up the paint:** refines the borders between colors and folds specks, slivers and thin regions too small to
   print into their neighbors.
3. **Fills the inside:** builds a voxel volume so each point inside the model gets the color of the nearest painted
   surface, with smoothed walls between colors.
4. **Cuts exact solids** with [Manifold](https://github.com/elalish/manifold) mesh booleans, so every piece is
   watertight and the pieces add up to the original volume.
5. **Lays the pieces out on plates:** the pieces of each color are packed onto their own plates (more than one if
   they don't fit the bed), optionally each resting on its largest flat face so it prints without supports.
6. **Writes one 3MF project** in the Bambu / Orca layout, with the plates named after their colors and each part
   tagged with its filament color and extruder. It opens in Bambu Studio, OrcaSlicer and Flashforge's Orca-based
   slicer. You can also ask for the pieces in their assembled positions instead.

| Painted model | Split into pieces | One piece on its own | One plate per color |
|---|---|---|---|
| ![Painted model](docs/images/painted.png) | ![Exploded split](docs/images/exploded.png) | ![Isolated piece](docs/images/isolated.png) | ![Plates](docs/images/plates.png) |

## Two tools

- **`Mfa3dSplitter`**, a command-line tool: one command turns a painted 3MF into a split 3MF. It runs on any platform
  with a C++20 compiler and needs no GPU.
- **`MfaGui`**, a mesh inspector (Windows and Linux, Vulkan): open a model, see its colors, run the split with live progress, and
  look at the result on its plates, or assembled one piece at a time with an exploded view, isolate and hide. See
  [executables/gui/README.md](executables/gui/README.md).

## Install

There are no prebuilt binaries yet; build from source. You need:

- [CMake](https://cmake.org/) 3.20 or newer, and [Ninja](https://ninja-build.org/) (or another CMake generator)
- A C17 / C++20 compiler. Tested with MinGW-w64 GCC 13 on Windows 11 and GCC 13 on Linux. MSVC and macOS should work
  but are not tested yet.
- Git: the first CMake configure fetches the dependencies (git submodules) for you.
- For the gui only: the [Vulkan SDK](https://vulkan.lunarg.com/) (the gui compiles its shaders with `glslc` at
  runtime). A copy to install elsewhere needs no SDK: put `assets` next to the program and leave out the shader
  sources, keeping the `.spv` files.

### Command-line tool only

The fastest build, with the fewest dependencies (lib3mf, expat, Manifold):

```sh
git clone https://github.com/MohammadFakhreddin/MFA-3D-Splitter.git
cd MFA-3D-Splitter
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DMFA_BUILD_GUI=OFF
cmake --build build
```

### Everything (command-line tool and gui)

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
build/executables/gui/MfaGui.exe            # run from the repository root, so it finds assets/
```

Use a Release build for real models: the split is far slower in Debug.

With MinGW, add `-DCMAKE_EXE_LINKER_FLAGS=-static` to get a `Mfa3dSplitter.exe` that runs on other PCs without extra DLLs.

## Usage

```sh
build/executables/cli/Mfa3dSplitter --split my_painted_model.3mf
```

That writes `build/split/my_painted_model_split.3mf`. Open it in your slicer, check each plate's filament and print.
The 2-million-triangle model in the pictures above splits into 11 pieces on 4 plates in under a minute (Release build,
resolution 256).
Common options:

| Option | What it does |
|---|---|
| `--output <dir>` | Where to write the split 3MF |
| `--resolution 16-512` | Voxels along the model's longest side (default 256). Higher keeps finer color details and takes longer |
| `--layout plates\|assembled` | The pieces of each color on their own plates (default), or in their assembled positions |
| `--lay-flat` | Rest each piece on its largest flat face, for printing without supports |
| `--visible-side-up` | Turn each piece so the model's outside faces up and the walls, pegs and pockets face the bed. Turn on supports in the slicer |
| `--printer <name>` | Make the output for this Bambu Lab printer, for example `P1P` or `"H2D Pro"`, when the project was made for another one. See below |
| `--scale <factor>` | Size of the output relative to the model (default 1). Pegs and clearance stay in mm, so a bigger model has room for more pegs |
| `--max-colors 1-16` | Merge the least-used colors into their nearest until at most this many remain |
| `--max-plates 1-36` | The most plates to use (36 is the slicers' limit). If more are needed, the output is assembled instead |
| `--min-thickness <mm>` | Color regions thinner than this join a neighbor (default 1, 0 = off) |
| `--wall-smoothing <voxels>` | How much to smooth the walls between colors (default 1.5, 0 = off) |
| `--no-refine` | Skip the border refinement step (faster) |
| `--clearance <mm>` | Gap between the assembled parts (default 0 = off) |
| `--pegs` | Add square pegs and matching pockets between the parts |
| `--glue-details` | Make fine free-standing details, such as the letter on a cap, parts of their own that are printed flat and glued on |
| `--cut-stuck` | Free parts that cannot be pushed in: cut them, and trim inside what catches |
| `--guide` | Also write a build guide with a picture of every step |
| `--check-assembly` | Only warn about parts that cannot be pushed together |

Run `Mfa3dSplitter` with no valid arguments to print the full list. `Mfa3dSplitter --meshes model.3mf` lists the
meshes in a 3MF, with their triangle counts and the model's size, without splitting it.

### Printer

The plates in the output are laid out for the printer of the source project, and the output opens with that printer. For
a model that was painted for another printer, name yours with `--printer` (0.4 mm nozzle). Bambu Studio then opens the
output with that printer, its 0.20 mm print preset and generic PLA, PETG, TPU, ABS or ASA filaments in the project's
colors. Other print settings of the source project, such as supports, are not carried over.

### Clearance and pegs

Without the options below, the pieces fit together with no gap and have plain walls. To get pieces that plug together:

```sh
build/executables/cli/Mfa3dSplitter --split my_painted_model.3mf --clearance 0.2 --pegs
```

- **`--clearance`** is the full gap between two facing walls; each piece gives half of it. Pegs get the same gap in
  their pockets, on every side and at the tip. 0.15 to 0.2 mm is a good start. The model's outer surface does not move.
- **`--pegs`** puts up to two pegs on each wall between two pieces (`--pegs-per-wall`), 4 x 4 mm and 4 mm long
  (`--peg-size`, `--peg-length`). Where that does not fit, 3/4 and 1/2 of the size are tried, down to 2 mm. At least
  `--pocket-wall` (1.2 mm) of material stays around every pocket.
- The summary lists an order to put the pieces together in, with the direction each one is pushed in. All pegs of a
  piece point along that direction.

Pieces keep the model's orientation on the plates, so one from the underside lies on its visible surface. With
`--visible-side-up` each piece is turned the other way, and the supports end up on the hidden side. A piece that is
visible from all around, like a body with openings on several sides, has no hidden side to turn down: it stays as
modeled, or follows `--lay-flat` when that is given too.

You get a warning when no peg fits on a wall, when a peg had to be made smaller, when the clearance breaks a thin piece
apart, and when a piece cannot be pushed in at all, for example a band that runs around the model. The check moves one
piece at a time in a straight line, and it ignores anything that catches by less than the clearance plus 3/4 of a voxel.

With `--glue-details` a fine detail (strokes up to 3.5 mm wide) that stands free in the recess for the color around it
becomes a part of its own, named `RRGGBB_detailN`. It is cut off with a plane and always lies on that plane on its plate,
so it needs no supports. The thin stub left below it goes to the part around it, which gets a closed face to glue the
detail to.

With `--cut-stuck` such a piece is freed instead. The tool compares cuts along one or two planes, through the piece or
through the one it catches on, and takes off inside what still catches. It picks what shows least on the outside, and
puts pegs on the cuts where there is room. Nothing changes when no way is found.

### Build guide

`--guide` writes a page next to the output, `my_painted_model_split_guide.html`, with a picture of every step: the next
piece in its full color, an arrow for the way it goes in, the plate it is on and how many pegs hold it. The pictures
are in the file, and any browser shows and prints it.

### Fit test

How tight the pegs sit depends on the printer and the filament. This writes a small plate to print once per filament,
in about 20 minutes: a bar with a pocket for each clearance from 0.10 to 0.30 mm, and two handles with a peg.

```sh
build/executables/cli/Mfa3dSplitter --fit-test --printer P1P --output fit_test.3mf
```

Push a peg into each pocket, and use the number next to the one that holds it best as `--clearance`. It takes
`--peg-size`, `--peg-length` and `--pocket-wall` too.

## Use it as a library

The split is a static library, `MfaSplit`, so you can add this repository to your own CMake project, for example as a
git submodule:

```sh
git submodule add https://github.com/MohammadFakhreddin/MFA-3D-Splitter.git external/MFA-3D-Splitter
```

```cmake
add_subdirectory(external/MFA-3D-Splitter)
target_link_libraries(my_app PRIVATE MfaSplit)
```

```cpp
#include "split/Split.hpp"

mfa::split::SplitOptions options;
options.input = "painted.3mf";
options.output = "painted_split.3mf";
options.log = [](const std::string &message) { std::puts(message.c_str()); };
mfa::split::SplitResult result = mfa::split::RunSplit(options);
```

Added this way, only the library and its three dependencies are built: the command-line tool and the gui (with Vulkan
and SDL2) are off, and their submodules are not fetched. CMake options:

| Option | Default | |
|---|---|---|
| `MFA_BUILD_CLI` | `ON` on its own, `OFF` as a subproject | Build `Mfa3dSplitter` |
| `MFA_BUILD_GUI` | `ON` on its own, `OFF` as a subproject | Build `MfaGui` and its Vulkan / SDL2 / engine dependencies |
| `MFA_BUILD_TESTS` | `OFF` | Build the tests; run them with `ctest --test-dir build` |
| `MFA_UPDATE_SUBMODULES` | `ON` | Fetch missing submodules during configure. Turn off to manage them yourself |

## Limits

- By default the pieces are plain solids that you glue or press-fit together. Pegs and clearance are optional.
- Color detail is limited by the voxel resolution. Features thinner than about one voxel (or `--min-thickness`) merge
  into a neighboring color.

## Project layout

| Folder | |
|---|---|
| `executables/cli/split/` | The split pipeline (`MfaSplit`): reading, repair, refinement, volume, cutting, clearance and pegs, plate layout, 3MF writing |
| `executables/cli/` | The command-line tool, and the Bambu paint reader (`bambu_paint.c`) |
| `executables/gui/` | The mesh inspector |
| `engine/`, `shared/`, `webview/`, `bedrock/` | The renderer and HTML/CSS interface the gui is built on, from MFA Engine |
| `submodules/` | lib3mf, expat, Manifold, SDL2, Vulkan headers and loader (fetched by CMake) |

## License

[MIT](LICENSE). Third-party code keeps its own license: lib3mf (BSD-2-Clause), expat (MIT), Manifold (Apache-2.0),
SDL2 (zlib), Vulkan-Headers and Vulkan-Loader (Apache-2.0), litehtml (BSD-3-Clause), glm (MIT), Dear ImGui and ImPlot
(MIT), stb (public domain / MIT), nlohmann/json (MIT), tinygltf and tinyobjloader (MIT), and the Public Sans and
JetBrains Mono fonts (SIL OFL 1.1).
