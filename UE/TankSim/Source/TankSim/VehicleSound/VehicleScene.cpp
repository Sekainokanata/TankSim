#include "VehicleScene.h"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace TankVehicleSound
{
	double FVehicleScene::FTrack::Linear(double Time) const
	{
		if (Num == 0)
		{
			return 0.0;
		}
		if (Time <= T[0])
		{
			return V[0];
		}
		for (int I = 1; I < Num; ++I)
		{
			if (Time < T[I])
			{
				return V[I - 1] + (V[I] - V[I - 1]) * (Time - T[I - 1]) / (T[I] - T[I - 1]);
			}
		}
		return V[Num - 1];
	}

	double FVehicleScene::FTrack::Step(double Time, double Before) const
	{
		double Value = Before;
		for (int I = 0; I < Num; ++I)
		{
			if (Time >= T[I])
			{
				Value = V[I];
			}
		}
		return Value;
	}

	bool FVehicleScene::Parse(const char* Text)
	{
		static const char* const Names[NumTracks] = {"throttle", "clutch", "brake", "traverse", "gear", "steer", "smoke", "fan", "inside"};
		*this = FVehicleScene();
		while (*Text)
		{
			char Line[256] = {};
			const char* LineEnd = std::strchr(Text, '\n');
			const size_t Length = LineEnd ? static_cast<size_t>(LineEnd - Text) : std::strlen(Text);
			std::memcpy(Line, Text, Length < sizeof(Line) - 1 ? Length : sizeof(Line) - 1);
			Text += Length + (LineEnd ? 1 : 0);

			char Key[32] = {};
			double A = 0.0, B = 0.0, C = 0.0, D = 0.0;
#if defined(_MSC_VER)
			const int Num = sscanf_s(Line, "%31s %lf %lf %lf %lf", Key, static_cast<unsigned>(sizeof(Key)), &A, &B, &C, &D);
#else
			const int Num = std::sscanf(Line, "%31s %lf %lf %lf %lf", Key, &A, &B, &C, &D);
#endif
			if (Num < 2)
			{
				continue;
			}
			if (!std::strcmp(Key, "pre")) { Pre = A; }
			else if (!std::strcmp(Key, "duration")) { Duration = A; }
			else if (!std::strcmp(Key, "ground")) { Ground = static_cast<int>(A); }
			else if (!std::strcmp(Key, "hold")) { bHold = A != 0.0; }
			else if (!std::strcmp(Key, "listener") && Num == 5)
			{
				bHasListener = true;
				Fixed.pos[0] = A; Fixed.pos[1] = B; Fixed.pos[2] = C;
				const double Yaw = D * 3.14159265358979323846 / 180.0;
				Fixed.left[0] = -std::sin(Yaw); Fixed.left[1] = std::cos(Yaw); Fixed.left[2] = 0.0;
			}
			else if (Num >= 3)
			{
				for (int I = 0; I < NumTracks; ++I)
				{
					if (std::strcmp(Key, Names[I]) == 0)
					{
						FTrack& Track = Tracks[I];
						if (Track.Num == MaxPoints)
						{
							return false;
						}
						Track.T[Track.Num] = A;
						Track.V[Track.Num++] = B;
					}
				}
			}
		}
		const double BlockTime = static_cast<double>(BlockSize) / TANKSND_SAMPLE_RATE;
		First = std::llround(Pre / BlockTime);
		End = std::llround((Pre + Duration) / BlockTime);
		return Duration > 0.0;
	}

	void FVehicleScene::Inputs(FTankVehicleSound& Sound, tanksnd_vehicle_input& In)
	{
		const double BlockTime = static_cast<double>(BlockSize) / TANKSND_SAMPLE_RATE;
		const double T0 = static_cast<double>(Block) * BlockTime - Pre, T1 = T0 + BlockTime;
		In = tanksnd_vehicle_input{};
		In.driver.throttle = Tracks[Throttle].Linear(T1);
		In.driver.clutch_pedal = Tracks[Clutch].Linear(T1);
		In.driver.brake_l = In.driver.brake_r = Tracks[Brake].Linear(T1);
		In.driver.steer = static_cast<int>(Tracks[Steer].Step(T0, 0.0));
		In.traverse_pedal = Tracks[Traverse].Step(T0, 0.0);
		In.smoke_fan = static_cast<int>(Tracks[Smoke].Step(T0, 0.0));
		if (NextGear < Tracks[Gear].Num && T1 > Tracks[Gear].T[NextGear])
		{
			tanksnd_vehicle_request_gear(Sound.Get(), static_cast<int>(Tracks[Gear].V[NextGear++]));
		}
		if (Tracks[Fan].Num > 0)
		{
			Sound.SetFanStage(static_cast<int>(Tracks[Fan].Step(T0, 1.0)));
		}
	}

	void FVehicleScene::Prepare(FTankVehicleSound& Sound)
	{
		tanksnd_vehicle_hold_pose(Sound.Get(), bHold ? 1 : 0);
		if (Ground >= 0)
		{
			tanksnd_vehicle_set_ground(Sound.Get(), Ground);
		}
		Block = 0;
		NextGear = 0;
		tanksnd_vehicle_input In;
		for (; Block < First - 200; ++Block)
		{
			Inputs(Sound, In);
			tanksnd_vehicle_begin(Sound.Get(), 0, &In);
		}
	}

	bool FVehicleScene::Next(FTankVehicleSound& Sound, tanksnd_vehicle_input& In, tanksnd_vehicle_listener& Listener)
	{
		if (Block >= End)
		{
			return false;
		}
		Inputs(Sound, In);
		Listener = Fixed;
		const double T0 = static_cast<double>(Block - First) * BlockSize / TANKSND_SAMPLE_RATE;
		Listener.inside = static_cast<int>(Tracks[Inside].Step(T0, bHasListener ? 0.0 : 1.0));
		++Block;
		return true;
	}
}
