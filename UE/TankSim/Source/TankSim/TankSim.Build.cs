// Copyright Epic Games, Inc. All Rights Reserved.
// Use of this file is governed by the Unreal Engine End User License Agreement in LICENSE.txt (https://www.unrealengine.com/eula), unless a custom license from Epic governs your use.

using System.IO;
using UnrealBuildTool;

public class TankSim : ModuleRules
{
	public TankSim(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
	
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "InputCore", "EnhancedInput", "MovieScene", "LevelSequence", "AudioMixer", "Json", "ProceduralMeshComponent" });

		PrivateDependencyModuleNames.AddRange(new string[] { "RHI", "RenderCore", "TankSimShaders" });

		// The tank sound library (engine independent, ThirdParty/tanksnd/INTEGRATION.md 2):
		//   cmake -S ThirdParty/tanksnd -B ThirdParty/tanksnd/build && cmake --build ThirdParty/tanksnd/build --config Release
		string TankSnd = Path.GetFullPath(Path.Combine(ModuleDirectory, "../../../../ThirdParty/tanksnd"));
		string TankSndLib = Path.Combine(TankSnd, "build/Release/tanksnd.lib");
		PublicSystemIncludePaths.Add(Path.Combine(TankSnd, "include"));
		PublicAdditionalLibraries.Add(TankSndLib);
		ExternalDependencies.Add(TankSndLib);

		// Uncomment if you are using Slate UI
		// PrivateDependencyModuleNames.AddRange(new string[] { "Slate", "SlateCore" });
		
		// Uncomment if you are using online features
		// PrivateDependencyModuleNames.Add("OnlineSubsystem");

		// To include OnlineSubsystemSteam, add it to the plugins section in your uproject file with the Enabled attribute set to true
	}
}
