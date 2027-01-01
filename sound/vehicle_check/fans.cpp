// The cooling fans with their clutch in, out, or switched, behind a host that holds the engine's speed (as UE does).
//
//   fan_check <data dir> <interior dir or -> <out.f32> <groups> <seconds> <rpm> <throttle in> <throttle out> <stage> <t on|off>...
//
// The vehicle stands. With an interior the driver listens, else a place 20 m to the left. The clutch is as the first
// pair says from the start. Throttle: what holds the speed with the fans and without. out.f32: float32, left, right
// (Pa), speed of the fans (rad/s), their load (N m). Read by fans.py.

#include "TankVehicleSound.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

int main(int Argc, char** Argv)
{
	using namespace TankVehicleSound;
	if (Argc < 12)
	{
		std::fprintf(stderr, "usage: fan_check data interior|- out.f32 groups seconds rpm throttle_in throttle_out stage t on|off ...\n");
		return 2;
	}
	FSettings S;
	S.DataDir = Argv[1];
	S.InteriorDir = std::strcmp(Argv[2], "-") ? Argv[2] : nullptr;
	S.Crew = "driver";
	S.StartRpm = std::atof(Argv[6]);
	FTankVehicleSound Sound;
	if (!Sound.Init(S) || (S.InteriorDir && !Sound.HasInterior())) { std::fprintf(stderr, "init: %s\n", Sound.Error()); return 1; }
	std::FILE* Out = std::fopen(Argv[3], "wb");
	if (!Out) { return 1; }
	tanksnd_vehicle* V = Sound.Get();
	const tanksnd_drivetrain* Chain = tanksnd_vehicle_drivetrain(V);
	tanksnd_vehicle_set_groups(V, std::atoi(Argv[4]));
	tanksnd_vehicle_set_ground(V, TANKSND_PROP_GROUND_SOIL);
	tanksnd_vehicle_set_fan_stage(V, std::atoi(Argv[9]));
	tanksnd_vehicle_motion M = {};
	M.drive.crank = S.StartRpm * 3.14159265358979323846 / 30;
	for (auto& Side : M.wheel_load) { for (double& X : Side) { X = 3.4e4; } }
	tanksnd_vehicle_listener L = {};
	L.inside = S.InteriorDir ? 1 : 0;
	L.pos[0] = -2; L.pos[1] = 20; L.pos[2] = 1.6; L.left[0] = -1;
	const int Blocks = static_cast<int>(std::atof(Argv[5]) * TANKSND_SAMPLE_RATE / BlockSize);
	int Next = 10;
	float Left[BlockSize], Right[BlockSize], Row[4 * BlockSize];
	for (int B = 0; B < Blocks; ++B)
	{
		while (Next + 1 < Argc && std::atof(Argv[Next]) <= static_cast<double>(B) * BlockSize / TANKSND_SAMPLE_RATE)
		{
			tanksnd_vehicle_set_fans(V, !std::strcmp(Argv[Next + 1], "on"));
			Next += 2;
		}
		tanksnd_vehicle_input In = {};
		In.driver.throttle = std::atof(Argv[!std::strcmp(Argv[Next - 1], "on") ? 7 : 8]);
		tanksnd_vehicle_follow(V, &M);
		Sound.ProcessBlock(In, L, Left, Right);
		for (int K = 0; K < BlockSize; ++K)
		{
			Row[4 * K] = Left[K];
			Row[4 * K + 1] = Right[K];
			Row[4 * K + 2] = static_cast<float>(tanksnd_vehicle_fan_speed(V, 0));
			Row[4 * K + 3] = static_cast<float>(tanksnd_drivetrain_fan_load(Chain));
		}
		std::fwrite(Row, sizeof(float), 4 * BlockSize, Out);
	}
	return std::fclose(Out) == 0 ? 0 : 1;
}
