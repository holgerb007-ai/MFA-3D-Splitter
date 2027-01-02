#include "split/FileAccess.hpp"
#include "BedrockPath.hpp"
#include "GuiApp.hpp"
#include "LogicalDevice.hpp"

#include <SDL2/SDL.h>
#include <stb_image.h>

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <string>
#include <vector>

using namespace mfa;

// The program is usually started from a menu, where nobody sees the log.
static void ShowError(char const *reason)
{
    std::string const text = std::string(reason) +
                             "\n\nThis program needs a graphics driver with Vulkan support."
#if defined(__linux__)
                             "\nOn Debian and Ubuntu it is in the package mesa-vulkan-drivers."
                             "\nThe command \"vulkaninfo --summary\" (package vulkan-tools) lists what is available."
#else
                             "\nPlease install the current driver of your graphics card."
#endif
        ;
    fprintf(stderr, "%s\n", text.c_str());
    SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, "MFA 3D Splitter could not continue", text.c_str(), nullptr);
}

// Windows takes the window's icon from the program file.
static void SetWindowIcon()
{
#if !defined(_WIN32)
    int width = 0;
    int height = 0;
    auto *pixels = stbi_load(Path::Get("icon/128.png").c_str(), &width, &height, nullptr, 4);
    if (pixels == nullptr)
    {
        return;
    }
    auto *icon = SDL_CreateRGBSurfaceWithFormatFrom(pixels, width, height, 32, width * 4, SDL_PIXELFORMAT_RGBA32);
    if (icon != nullptr)
    {
        SDL_SetWindowIcon(LogicalDevice::GetWindow(), icon);
        SDL_FreeSurface(icon);
    }
    stbi_image_free(pixels);
#endif
}

int main(int argc, char *argv[])
{
    // Unbuffered log output, so messages are not lost if the app is closed or crashes.
    setvbuf(stdout, nullptr, _IONBF, 0);

    LogicalDevice::InitParams params{.windowWidth = 1600,
                                     .windowHeight = 900,
                                     .resizable = true,
                                     .fullScreen = false,
                                     .applicationName = "MFA 3D Splitter " MFA_SPLITTER_VERSION " - Mesh Inspector"};

    std::unique_ptr<LogicalDevice> device{};
    try
    {
        device = LogicalDevice::Init(params);
        auto path = Path::Init();
        SetWindowIcon();

        // MfaGui [mesh file] [--script commands.txt] [--settings file]
        std::string initialFile{};
        std::string settingsFile{};
        std::string scriptFile{};
        auto const arguments = mfa::split::Utf8Arguments(argc, argv);
        for (size_t i = 1; i < arguments.size(); ++i)
        {
            auto const &arg = arguments[i];
            if (arg == "--script" && i + 1 < arguments.size())
            {
                scriptFile = arguments[++i];
            }
            else if (arg == "--settings" && i + 1 < arguments.size())
            {
                settingsFile = arguments[++i];
            }
            else if (initialFile.empty())
            {
                initialFile = arg;
            }
        }
        GuiApp app{initialFile, scriptFile, settingsFile};
        app.Run();
    }
    catch (std::exception const &exception)
    {
        ShowError(exception.what());
        // The graphics state is unknown now, so skip the regular cleanup.
        std::_Exit(EXIT_FAILURE);
    }

    return 0;
}
