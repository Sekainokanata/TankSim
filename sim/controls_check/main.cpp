// Reads "value name n numbers", then "run seconds gear steer shifting runs starts throttle hand brake clutch rpm kmh heat water oil
// handbrake lever_l lever_r visor" lines;
// prints the channels after each run. check.py feeds it.
#include "Controls.h"

#include <cstdio>
#include <iostream>
#include <string>

int main()
{
	TigerDrive::FControls C;
	TigerDrive::FSeen S;
	TigerDrive::FHands H;
	bool bPlaced = false;
	for (std::string Word; std::cin >> Word;)
	{
		if (Word == "value")
		{
			std::string Name;
			int N = 0;
			double V[2] = {};
			std::cin >> Name >> N;
			for (int K = 0; K < N && K < 2; ++K)
			{
				std::cin >> V[K];
			}
			if (!C.Set(Name.c_str(), V, N))
			{
				std::fprintf(stderr, "unknown value %s\n", Name.c_str());
				return 1;
			}
			continue;
		}
		if (const char* Missing = C.Missing())
		{
			std::fprintf(stderr, "missing %s\n", Missing);
			return 1;
		}
		double Seconds = 0;
		std::cin >> Seconds >> S.Gear >> S.Steer >> S.bShifting >> S.bRuns >> S.bStarts >> S.Throttle >> S.HandThrottle >> S.Brake >> S.Clutch >> S.Rpm >> S.Kmh
			>> S.bHeat >> S.Water >> S.Oil >> H.bHandBrake >> H.Lever[0] >> H.Lever[1] >> H.Visor;
		if (!bPlaced)
		{
			C.Place(S);
			bPlaced = true;
		}
		const double Dt = Seconds > 100 ? 1.0 : 1.0 / 60;
		for (double T = 0; T < Seconds - 1e-9; T += Dt)
		{
			C.Reach(Dt, H);
			C.Step(Dt, S);
		}
		for (int K = 0; K < C.Channels; ++K)
		{
			std::printf("%s %.6f ", C.Names[K], C.Value[K]);
		}
		std::printf("open %.6f\n", C.VisorOpen());
	}
}
