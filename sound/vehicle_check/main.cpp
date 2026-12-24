// Stand-alone run of the whole-vehicle sound (the same VehicleSound sources and tanksnd library UE
// builds), without UE. Built with CMakeLists.txt here; compared by compare.py.
//
//   vehicle_check <scene.txt> <data dir> <interior dir or -> <out.f32> [option value]...
//
// scene.txt: see VehicleScene.h. out: float32 stereo ear pressure (Pa) of the clip.
// options: --groups mask  --hull 0  --reflection 0  --crew name  --threads 4 (as UE runs it; the
//          output is two blocks later)  --dry file (signals of the interior points named in file.txt,
//          f32, one block per point and block; not with --threads)

#include "TankVehicleSound.h"
#include "VehicleScene.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <thread>
#include <vector>

/** Helper threads and the caller, spinning. */
struct FStages
{
	using FJob = TankVehicleSound::FTankVehicleSound::FJob;
	static constexpr int Helpers = TankVehicleSound::FTankVehicleSound::NumStages - 1;
	std::atomic<int> Go[Helpers] = {}, Done[Helpers] = {};
	std::atomic<bool> bQuit{false};
	FJob Job = nullptr;
	void* Context = nullptr;
	std::thread T[Helpers];
	void Start()
	{
		for (int I = 0; I < Helpers; ++I)
		{
			T[I] = std::thread([this, I]()
			{
				for (int N = 1;; ++N)
				{
					while (Go[I].load(std::memory_order_acquire) < N) { if (bQuit) { return; } std::this_thread::yield(); }
					Job(Context, I + 1);
					Done[I].store(N, std::memory_order_release);
				}
			});
		}
	}
	~FStages() { bQuit = true; for (auto& X : T) { if (X.joinable()) { X.join(); } } }
	static void Run(void* Self, FJob Job, void* Context)
	{
		FStages& F = *static_cast<FStages*>(Self);
		F.Job = Job; F.Context = Context;
		const int N = F.Go[0].load() + 1;
		for (auto& G : F.Go) { G.store(N, std::memory_order_release); }
		Job(Context, 0);
		for (auto& D : F.Done) { while (D.load(std::memory_order_acquire) < N) { std::this_thread::yield(); } }
	}
};

int main(int argc, char** argv)
{
	using namespace TankVehicleSound;
	if (argc < 5)
	{
		std::fprintf(stderr, "usage: vehicle_check scene.txt data_dir interior_dir|- out.f32 [options]\n");
		return 2;
	}
	FVehicleScene Scene;
	{
		std::ifstream F(argv[1], std::ios::binary);
		const std::string Text((std::istreambuf_iterator<char>(F)), std::istreambuf_iterator<char>());
		if (!Scene.Parse(Text.c_str()))
		{
			std::fprintf(stderr, "scene: cannot read %s\n", argv[1]);
			return 2;
		}
	}
	int Threads = 1, Groups = TANKSND_GROUP_ALL, Hull = 1, Reflection = 1;
	std::string Crew = "driver", Dry;
	for (int I = 5; I + 1 < argc; I += 2)
	{
		const std::string A = argv[I];
		const char* V = argv[I + 1];
		if (A == "--groups") { Groups = std::atoi(V); }
		else if (A == "--hull") { Hull = std::atoi(V); }
		else if (A == "--reflection") { Reflection = std::atoi(V); }
		else if (A == "--threads") { Threads = std::atoi(V); }
		else if (A == "--crew") { Crew = V; }
		else if (A == "--dry") { Dry = V; }
	}

	FSettings S;
	S.DataDir = argv[2];
	S.InteriorDir = std::strcmp(argv[3], "-") ? argv[3] : nullptr;
	S.Crew = Crew.c_str();
	FTankVehicleSound Sound;
	if (!Sound.Init(S) || (S.InteriorDir && !Sound.HasInterior()))
	{
		std::fprintf(stderr, "init: %s\n", Sound.Error());
		return 1;
	}
	tanksnd_vehicle_set_groups(Sound.Get(), Groups);
	tanksnd_vehicle_set_outdoor(Sound.Get(), Hull, Reflection);

	std::vector<std::string> Reps;
	std::FILE* DryFile = nullptr;
	if (!Dry.empty())
	{
		std::ifstream Names(Dry + ".txt");
		std::string N;
		while (Names >> N) { Reps.push_back(N); }
		DryFile = std::fopen(Dry.c_str(), "wb");
	}
	std::FILE* Out = std::fopen(argv[4], "wb");
	if (!Out || (!Dry.empty() && !DryFile))
	{
		std::fprintf(stderr, "cannot write\n");
		return 1;
	}
	FStages Stages;
	if (Threads > 1) { Stages.Start(); }
	const double BlockMs = 1000.0 * BlockSize / TANKSND_SAMPLE_RATE;
	float L[BlockSize], R[BlockSize], LR[2 * BlockSize];
	const float Zero[BlockSize] = {};
	double Worst = 0.0, Total = 0.0;
	long Late = 0, Count = 0;
	tanksnd_vehicle_input In;
	tanksnd_vehicle_listener Listener;
	Scene.Prepare(Sound);
	while (Scene.Next(Sound, In, Listener))
	{
		const auto T0 = std::chrono::steady_clock::now();
		if (Threads > 1) { Sound.ProcessBlockParallel(In, Listener, L, R, &FStages::Run, &Stages); }
		else { Sound.ProcessBlock(In, Listener, L, R); }
		const double Ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - T0).count();
		if (!Scene.InClip()) { continue; }
		Total += Ms;
		Worst = std::max(Worst, Ms);
		Late += Ms > BlockMs;
		for (int K = 0; K < BlockSize; ++K) { LR[2 * K] = L[K]; LR[2 * K + 1] = R[K]; }
		std::fwrite(LR, sizeof(float), 2 * BlockSize, Out);
		for (const auto& N : Reps)
		{
			const float* X = tanksnd_vehicle_interior_dry(Sound.Get(), N.c_str());
			std::fwrite(X ? X : Zero, sizeof(float), BlockSize, DryFile);
		}
		if (Count++ % 188 == 0)
		{
			const auto& St = Sound.State();
			std::printf("t %5.1f  rpm %6.0f  load %.3f  gear %d  %5.1f km/h  fan %d\n", Scene.Time(), St.Rpm, St.Load, St.Gear,
				St.Speed * 3.6, St.FanStage);
		}
	}
	std::fclose(Out);
	if (DryFile) { std::fclose(DryFile); }
	std::printf("interior points %d; block mean %.3f ms (%.0f %% of real time), worst %.2f ms, late %ld of %ld\n",
		Sound.InteriorPoints(), Total / Count, 100.0 * Total / (Count * BlockMs), Worst, Late, Count);
	return 0;
}
