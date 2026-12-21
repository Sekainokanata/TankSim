// A driving scene from a text file, played block by block (engine independent C++).
//
// The same file gives the same samples in UE (console TankSim.VehicleSound.Scene) and in the
// stand-alone sound/vehicle_check, so what UE plays can be checked sample by sample.
//
// One entry per line, times in clip seconds (the clip starts after "pre" seconds of run-up):
//   pre <s>        duration <s>       ground <TANKSND_PROP_GROUND_*>
//   hold 1         the vehicle stays at the world origin while the tracks run
//   listener <x> <y> <z> <yaw deg>    outside, tanksnd world (m); without it the crew position
//   throttle|clutch|brake <t> <value>            straight lines between the points
//   traverse|gear|steer|smoke|fan|inside <t> <value>   steps

#pragma once

#include "TankVehicleSound.h"

namespace TankVehicleSound
{
	class FVehicleScene
	{
	public:
		/** False when the text has no duration or too many points. */
		bool Parse(const char* Text);

		/** Applies the settings and drives the run-up up to about 1 s before the clip (only the parts that
		 *  carry the state, much faster than real time). */
		void Prepare(FTankVehicleSound& Sound);

		/** Inputs of the next block; applies gear and fan changes. False after the end of the clip. */
		bool Next(FTankVehicleSound& Sound, tanksnd_vehicle_input& In, tanksnd_vehicle_listener& Listener);

		/** True when the block given by the last Next belongs to the clip. */
		bool InClip() const { return Block > First; }
		long long ClipBlocks() const { return End - First; }
		double Time() const { return static_cast<double>(Block - First) * BlockSize / TANKSND_SAMPLE_RATE; }

		bool bHasListener = false;
		bool bHold = false;
		int Ground = -1;
		tanksnd_vehicle_listener Fixed = {};

	private:
		enum ETrack { Throttle, Clutch, Brake, Traverse, Gear, Steer, Smoke, Fan, Inside, NumTracks };
		static constexpr int MaxPoints = 64;
		struct FTrack
		{
			double T[MaxPoints] = {}, V[MaxPoints] = {};
			int Num = 0;
			double Linear(double Time) const;
			double Step(double Time, double Before) const;
		};
		void Inputs(FTankVehicleSound& Sound, tanksnd_vehicle_input& In);

		FTrack Tracks[NumTracks];
		double Pre = 0.0, Duration = 0.0;
		long long Block = 0, First = 0, End = 0;
		int NextGear = 0;
	};
}
