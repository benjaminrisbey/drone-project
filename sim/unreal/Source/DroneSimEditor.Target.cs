// The editor with our project's code in it: what we build to work on the simulator.

using UnrealBuildTool;

public class DroneSimEditorTarget : TargetRules
{
    public DroneSimEditorTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Editor;
        DefaultBuildSettings = BuildSettingsVersion.V8;
        IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_9;
        ExtraModuleNames.Add("DroneSim");
    }
}
