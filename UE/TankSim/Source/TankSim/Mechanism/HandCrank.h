// Two men at the hand crank behind the rear plate: they spin the flywheel of the inertia starter (EngineStartHand.h).
// No Unreal in here; sound/drive_check runs it alone.

#pragma once

#include "EngineStartHand.h"

#include <cmath>

namespace TigerDrive
{
	class FHandCrank
	{
	public:
		double Rpm = 0;                      // of the crank; the flywheel turns 143 times as fast

		/** bTurned: the men turn it, else it runs down by itself. */
		void Step(double Seconds, bool bTurned)
		{
			using namespace EngineStartHand;
			if (!bTurned)
			{
				Rpm = Rpm > 0.5 ? Rpm * std::exp(-Seconds / HandleRun) : 0;
				return;
			}
			int K = 0;                       // from where on the curve they go on
			while (K < HandleCount - 2 && Handle[K + 1] <= Rpm)
			{
				++K;
			}
			const double Rise = Handle[K + 1] - Handle[K];
			double At = K + (Rise > 0 ? (Rpm - Handle[K]) / Rise : 1) + Seconds / HandleStep;
			At = At < HandleCount - 1 ? At : HandleCount - 1;
			K = At < HandleCount - 2 ? static_cast<int>(At) : HandleCount - 2;
			const double Now = Handle[K] + (Handle[K + 1] - Handle[K]) * (At - K);
			Rpm = Now > Rpm ? Now : Rpm;
		}

		/** Which of the curves the engine follows when the lever is pulled now. */
		int Level() const
		{
			const int L = static_cast<int>(std::lround(Rpm / EngineStartHand::LevelStep)) - 1;
			return L < 0 ? 0 : L < EngineStartHand::Levels ? L : EngineStartHand::Levels - 1;
		}

		/** The flywheel is fast enough to start the engine. */
		bool Enough() const { return Level() >= EngineStartHand::FirstLevel; }
	};
}
