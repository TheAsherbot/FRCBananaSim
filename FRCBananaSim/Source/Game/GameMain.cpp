#include "Game/GameApp.h"

#ifdef _WIN32
// Force NVIDIA Optimus / AMD PowerXpress laptops to bind the OpenGL context to
// the discrete high-performance GPU so OpenXR (Meta Quest Link) matches the HMD GPU
// instead of failing xrCreateSession with XR_ERROR_GRAPHICS_DEVICE_INVALID on an iGPU.
extern "C" {
    __declspec(dllexport) unsigned long NvOptimusEnablement = 0x00000001;
    __declspec(dllexport) int AmdPowerXpressRequestHighPerformance = 1;
}
#endif

int main(int argc, char* argv[]) { return FRCBananaSim::Game::RunGame(argc, argv); }
