// Our own libraries, flight_core and sim_core, built by Unreal from the same files CMake builds.
// Unreal compiles with its own clang and C++ library on Linux, so it can't link what our CMake
// built. Private/Generated has one wrapper .cpp per library instead, which #includes the library's
// own .cpp files; CMake writes them from the libraries' source lists (cmake/UnrealWrappers.cmake).
//
// Our .cpp files include no Unreal headers, so none of Unreal's macros (check, verify, PI ...)
// reach them. Unreal code includes our headers only between THIRD_PARTY_INCLUDES_START and
// THIRD_PARTY_INCLUDES_END, which turns Unreal's extra warnings off for them. That doesn't take
// back the macros Unreal has defined by then, so our headers can't use those names.
//
// The editor puts each module in a library of its own, and a module's functions can only be
// called from another module if they're marked with its _API macro, which our code doesn't have.
// So Unreal code that calls our functions goes in this module: FDroneSimulation
// (Public/DroneSimulation.h), exported with DRONESIMCORE_API, through which the game module runs
// the simulation, and the automation test in Private/Tests. Other modules can use our headers'
// types and inline functions, but not call the rest.

using System.IO;
using UnrealBuildTool;

public class DroneSimCore : ModuleRules
{
    public DroneSimCore(ReadOnlyTargetRules Target) : base(Target)
    {
        // A precompiled header is forced into every file of a module, and a unity build joins its
        // files together: either would put Unreal's headers in front of our code.
        PCHUsage = PCHUsageMode.NoPCHs;
        bUseUnity = false;

        // The C++ CMake builds our code as. Unreal leaves RTTI off, as our code expects. Exceptions
        // are off in game builds, but editor builds turn them on for every module; our code
        // doesn't use them either way, and CMake compiles the wrappers without them to keep it so.
        CppStandard = CppStandardVersion.Cpp20;

        // IEEE floating point, as in our CMake builds. Unreal's are already, on Linux and in the
        // editor, but its games on Windows default to /fp:fast, which lets the compiler reorder
        // our physics' and controller's arithmetic: the automation test, run in the editor,
        // wouldn't see what that changes.
        FPSemantics = FPSemanticsMode.Precise;

        // sim/unreal/Source/DroneSimCore, four folders down from the repository's root.
        string Repository =
            Path.GetFullPath(Path.Combine(ModuleDirectory, "..", "..", "..", ".."));
        // Our headers, included as <fc/...> and <sim/...>: flight_core's, sim_core's, and the
        // bridge's (sim/unreal/bridge), which turns our frames into Unreal's.
        PublicIncludePaths.AddRange(new string[] {
            Path.Combine(Repository, "flight_core", "include"),
            Path.Combine(Repository, "sim", "core", "include"),
            Path.Combine(Repository, "sim", "unreal", "bridge", "include"),
        });
        // For the automation test: the closed-loop cases it shares with the Catch2 tests.
        PrivateIncludePaths.Add(Path.Combine(Repository, "sim", "tests"));

        // Public: FDroneSimulation's header uses Core's types.
        PublicDependencyModuleNames.Add("Core");
    }
}
