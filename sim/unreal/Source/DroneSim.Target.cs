// The simulator built to run on its own, without the editor.

using UnrealBuildTool;

public class DroneSimTarget : TargetRules
{
    public DroneSimTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Game;
        DefaultBuildSettings = BuildSettingsVersion.V8;
        IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_9;
        ExtraModuleNames.Add("DroneSim");
    }
}
