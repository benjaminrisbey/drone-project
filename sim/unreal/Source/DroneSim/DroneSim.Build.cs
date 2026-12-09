// The game module: the Unreal side of the simulator. It runs our simulation through DroneSimCore's
// FDroneSimulation (DroneSimCore.Build.cs says why it can't call our libraries itself), and draws
// the quad, reads the radio and takes the keys.

using UnrealBuildTool;

public class DroneSim : ModuleRules
{
    public DroneSim(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

        // DroneSimCore is public: the subsystem's header hands out FDroneSimulation and our types.
        PublicDependencyModuleNames.AddRange(new string[] {
            "Core", "CoreUObject", "Engine", "InputCore", "EnhancedInput", "DeveloperSettings",
            "DroneSimCore"
        });

        // The radio, read as a plain joystick with SDL3 (Private/RadioSource.cpp). On Linux,
        // Unreal already runs SDL3 for its windows and input, built into ApplicationCore. We use
        // that SDL, as Unreal's own InputCore does: its headers, and its functions from
        // ApplicationCore's library, so there's one SDL in the editor. Windows will need our own
        // copy of SDL3: until then, no radio there.
        if (Target.IsInPlatformGroup(UnrealPlatformGroup.Linux))
        {
            PrivateIncludePathModuleNames.Add("SDL3");
            PrivateDependencyModuleNames.Add("ApplicationCore");
            PrivateDefinitions.Add("DRONESIM_WITH_SDL3=1");
        }
        else
        {
            PrivateDefinitions.Add("DRONESIM_WITH_SDL3=0");
        }

        // The automation tests that press Play (Private/Tests) use the editor's commands for it.
        if (Target.bBuildEditor)
        {
            PrivateDependencyModuleNames.Add("UnrealEd");
        }
    }
}
