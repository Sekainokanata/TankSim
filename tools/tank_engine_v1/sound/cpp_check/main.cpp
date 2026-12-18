// Standalone renderer for the C++ exhaust model (the same source files UE builds).
//
//   hl230_check <rpm> <load> <seconds> <out.bin> [rpm_end]
//
// Writes the listener pressure (Pa, float64, little endian) after the same 0.6 s
// pre-roll as sound/engine_sound.py render(). With rpm_end the speed ramps
// linearly from rpm to rpm_end over the recorded part. Build and compare with
// sound/cpp_check/compare.py.

#include "HL230ExhaustModel.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>
#include <vector>

int main(int argc, char** argv)
{
	if (argc < 5)
	{
		std::fprintf(stderr, "usage: hl230_check rpm load seconds out.bin [rpm_end]\n");
		return 2;
	}
	const double Rpm = std::atof(argv[1]);
	const double Load = std::atof(argv[2]);
	const double Seconds = std::atof(argv[3]);
	const double RpmEnd = argc > 5 ? std::atof(argv[5]) : Rpm;

	const HL230Sound::FParams P = HL230Sound::DefaultParams();
	const auto T0 = std::chrono::steady_clock::now();
	HL230Sound::FExhaustModel Model(P);
	const auto T1 = std::chrono::steady_clock::now();
	std::vector<std::pair<int64_t, int>> Log;
	Model.OnFiredContext = &Log;
	Model.OnFired = [](void* Ctx, int64_t Sample, int Cyl)
	{
		static_cast<std::vector<std::pair<int64_t, int>>*>(Ctx)->emplace_back(Sample, Cyl);
	};
	Model.Load = Load;

	const double Fs = Model.Fs;
	const double Dx = P.ListenerDistanceBehind;
	const double Dy = P.OutletOffset;
	const double Dz = P.ListenerHeight - P.OutletHeight;
	const double R = std::sqrt(Dx * Dx + Dy * Dy + Dz * Dz);
	const double K = Model.Rho0 / (4.0 * 3.141592653589793 * R);
	const int64_t NPre = static_cast<int64_t>(0.6 * Fs);
	const int64_t N = static_cast<int64_t>(Seconds * Fs);
	std::vector<double> Out;
	Out.reserve(static_cast<size_t>(N));
	for (int64_t I = 0; I < NPre + N; ++I)
	{
		const double T = static_cast<double>(I - NPre) / Fs;
		const double Tc = T > 0.0 ? T : 0.0;
		Model.Rpm = Rpm + (RpmEnd - Rpm) * (Seconds > 0.0 ? Tc / Seconds : 0.0);
		Model.ProcessSample();
		if (I >= NPre)
		{
			Out.push_back(K * (Model.DUDt[0] + Model.DUDt[1]));
		}
	}
	const auto T2 = std::chrono::steady_clock::now();
	FILE* F = nullptr;
#ifdef _MSC_VER
	if (fopen_s(&F, argv[4], "wb") != 0 || !F)
#else
	F = std::fopen(argv[4], "wb");  // Linux / g++ (2026-12-17, cloud check)
	if (!F)
#endif
	{
		return 1;
	}
	std::fwrite(Out.data(), sizeof(double), Out.size(), F);
	std::fclose(F);
	const double InitMs = std::chrono::duration<double, std::milli>(T1 - T0).count();
	const double RunS = std::chrono::duration<double>(T2 - T1).count();
	int64_t Fired = 0;
	for (const auto& E : Log)
	{
		Fired += E.first >= NPre ? 1 : 0;
	}
	std::printf("init %.1f ms, %.2f s of audio in %.3f s (%.1f%% of one core), firings %lld\n",
		InitMs, (NPre + N) / Fs, RunS, 100.0 * RunS / ((NPre + N) / Fs), static_cast<long long>(Fired));
	return 0;
}
