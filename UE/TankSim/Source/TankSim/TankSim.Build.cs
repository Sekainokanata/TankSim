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

		PrivateDependencyModuleNames.AddRange(new string[] { "RHI", "RenderCore", "Slate", "SlateCore", "TankSimShaders" });

		// The tank sound library (engine independent, ThirdParty/tanksnd/INTEGRATION.md 2):
		//   cmake -S ThirdParty/tanksnd -B ThirdParty/tanksnd/build && cmake --build ThirdParty/tanksnd/build --config Release
		string TankSnd = Path.GetFullPath(Path.Combine(ModuleDirectory, "../../../../ThirdParty/tanksnd"));
		string TankSndLib = Path.Combine(TankSnd, "build/Release/tanksnd.lib");
		PublicSystemIncludePaths.Add(Path.Combine(TankSnd, "include"));
		PublicAdditionalLibraries.Add(TankSndLib);
		ExternalDependencies.Add(TankSndLib);

		// Files that are no assets and that the packaged game reads (docs/standalone.md).
		foreach (string Name in new string[] { "Rig/tiger131_rig.json", "Crew/crew.txt", "Shots/shots.txt", "Terrain/tunisia_soil.r8" })
		{
			RuntimeDependencies.Add("$(ProjectDir)/Content/TankSim/" + Name, StagedFileType.UFS);
		}
		if (Target.Type == TargetType.Game)
		{
			// The sound library reads its data by itself, so they lie as plain files beside the program: TankVehicleSoundComponent.cpp, BeginPlay.
			string Data = Path.Combine(TankSnd, "data");
			foreach (string Name in Directory.EnumerateFiles(Data, "*", SearchOption.AllDirectories))
			{
				RuntimeDependencies.Add("$(TargetOutputDir)/tanksnd/" + Path.GetRelativePath(Data, Name).Replace('\\', '/'), Name, StagedFileType.NonUFS);
			}
		}

		// Uncomment if you are using online features
		// PrivateDependencyModuleNames.Add("OnlineSubsystem");

		// To include OnlineSubsystemSteam, add it to the plugins section in your uproject file with the Enabled attribute set to true
	}
}
