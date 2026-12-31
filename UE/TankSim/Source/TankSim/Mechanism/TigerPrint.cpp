#include "TigerPrint.h"

#include "TigerPrintTable.h"

#include <initializer_list>

namespace TigerPrint
{
	namespace
	{
		constexpr double Grid = 0.1;                  // m, as in FRuts
		constexpr int MostPoints = 96;
		constexpr double Least = 0.002;               // m, a rut

		/** What one of the two tracks pushes up: by the nearest point of its rut, looked for in each row first and then over the rows. */
		void AddBeside(const double* Depth, const unsigned char* Code, const unsigned char* Kind, int Wide, int Sd, double* Out)
		{
			constexpr short Nothing = 1000;
			static thread_local short Near[MostPoints][MostPoints];       // column of the nearest one in the row
			for (int I = 0; I < Wide; ++I)
			{
				int Last = -Nothing;
				for (int J = 0; J < Wide; ++J)
				{
					const int A = I * Wide + J;
					if (Depth[A] > Least && Code[A] != None && (Code[A] & RightSide ? 1 : 0) == Sd) { Last = J; }
					Near[I][J] = static_cast<short>(Last);
				}
				Last = Wide + Nothing;
				for (int J = Wide - 1; J >= 0; --J)
				{
					if (Near[I][J] == J) { Last = J; }
					if (Last - J < J - Near[I][J]) { Near[I][J] = static_cast<short>(Last); }
				}
			}
			const int Row = Wide - 2 * Reach;
			for (int I = 0; I < Row; ++I)
			{
				for (int J = 0; J < Row; ++J)
				{
					const int X = I + Reach, Y = J + Reach;
					if (Depth[X * Wide + Y] > Least) { continue; }
					int Best = Reach * Reach, Ni = -1;
					for (int D = 0; D * D < Best; ++D)
					{
						for (const int A : {X - D, X + D})
						{
							const int Dj = Near[A][Y] - Y;
							if (D * D + Dj * Dj < Best) { Best = D * D + Dj * Dj; Ni = A; }
						}
					}
					if (Ni < 0) { continue; }
					const double Away = Grid * std::sqrt(static_cast<double>(Best)), End = Reach * Grid;
					// in the softest soil it goes on a little further than the points looked at: let it run out
					const double Fade = Away < 0.75 * End ? 1 : (End - Away) / (0.25 * End);
					const int Nj = Near[Ni][Y];
					double Deep = 0;                          // of the rut, not of its edge
					for (int A = Ni > 0 ? Ni - 1 : 0; A <= Ni + 1 && A < Wide; ++A)
					{
						for (int B = Nj > 0 ? Nj - 1 : 0; B <= Nj + 1 && B < Wide; ++B) { Deep = Depth[A * Wide + B] > Deep ? Depth[A * Wide + B] : Deep; }
					}
					Out[I * Row + J] += Beside(Kind[Ni * Wide + Nj], Deep, Away) * Fade;
				}
			}
		}
	}

	double Beside(int Kind, double Depth, double Away)
	{
		if (Kind < 1 || Kind > 2 || !(Depth > 0)) { return 0; }
		const double* At = TableDepth[Kind - 1];      // the first one is 0
		int D = 0;
		while (D < TableDepths - 2 && Depth > At[D + 1]) { ++D; }
		const double S = Depth >= At[TableDepths - 1] ? 1 : (Depth - At[D]) / (At[D + 1] - At[D]);
		const double X = Away / TableStep;
		const int N = static_cast<int>(X);
		if (N >= TableLength - 1) { return 0; }
		const double F = X - N;
		auto Read = [&](int K) { return TableBeside[Kind - 1][K][N] * (1 - F) + TableBeside[Kind - 1][K][N + 1] * F; };
		return Read(D) * (1 - S) + Read(D + 1) * S;
	}

	void Shape(const double* Depth, const unsigned char* Code, const unsigned char* Kind, int Wide, double* Out)
	{
		if (Wide > MostPoints || Wide <= 2 * Reach) { return; }
		const int Row = Wide - 2 * Reach;
		bool bCrater = false, bTrack[2] = {};
		for (int A = 0; A < Wide * Wide; ++A)
		{
			if (Depth[A] <= Least) { continue; }
			if (Code[A] == None) { bCrater = true; }
			else { bTrack[Code[A] & RightSide ? 1 : 0] = true; }
		}
		for (int A = 0; A < Row * Row; ++A) { Out[A] = 0; }
		for (int Sd = 0; Sd < 2; ++Sd)
		{
			if (bTrack[Sd]) { AddBeside(Depth, Code, Kind, Wide, Sd, Out); }
		}
		for (int I = 0; I < Row; ++I)
		{
			for (int J = 0; J < Row; ++J)
			{
				const int X = I + Reach, Y = J + Reach;
				double& To = Out[I * Row + J];
				if (Depth[X * Wide + Y] > Least)
				{
					To = -Depth[X * Wide + Y];
				}
				else if (bCrater)
				{
					// thrown up round a crater: about a fifth of the depth, within 0.35 m
					constexpr int Around = 3;
					for (int Di = -Around; Di <= Around; ++Di)
					{
						for (int Dj = -Around; Dj <= Around; ++Dj)
						{
							const int B = (X + Di) * Wide + Y + Dj;
							const double High = Code[B] == None ? 0.22 * Depth[B] * (1 - std::sqrt(static_cast<double>(Di * Di + Dj * Dj)) / (Around + 0.5)) : 0;
							To = High > To ? High : To;
						}
					}
				}
			}
		}
	}
}
