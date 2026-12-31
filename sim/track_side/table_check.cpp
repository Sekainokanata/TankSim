// Prints the numbers of TigerSideTable.h as the compiler sees them, for check.py.
#include "TigerSideTable.h"

#include <cstdio>

int main()
{
	using namespace TigerPrint;
	std::printf("%d %d %d %.6f\n", SideDepths, SideWays, SideLength, SideStep);
	for (const double Way : SideWay) { std::printf("%.6f ", Way); }
	std::printf("\n");
	const double* Height = &TableSide[0][0][0][0][0][0];
	for (int N = 0; N < 8 * SideDepths * SideWays * SideLength; ++N) { std::printf("%.6f ", Height[N]); }
	std::printf("\n");
	const double* Wider = &TableWider[0][0][0][0][0];
	for (int N = 0; N < 8 * SideDepths * SideWays; ++N) { std::printf("%.6f ", Wider[N]); }
	std::printf("\n");
	return 0;
}
