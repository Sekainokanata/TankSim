// The print that the track leaves: a height field under the links, in three dimensions.
//
//   print press job out     the sole is pushed down into the soil (along the track the picture repeats with the pitch)
//   print leave job out     the links lift off behind the last road wheel, sliding backwards if the track slips
//
// Coordinates: x along the track (forward +), y across (outer side +), z up; mm; z = 0 is the old ground.
// Files are written and read by build.py: a head of doubles, then arrays of doubles [x][y].
//
// press  Soil that the sole meets partly flows to the nearest place under the link where there is room, between the
//        grousers, and partly goes down. Flow: (1 - L^2 lap) q = e in the area of contact, q = 0 where there is
//        room; q goes down, e - q comes up between the grousers. L: how far soil flows round a grouser. What goes down
//        is packed or comes up beside the track; how much of it does which follows from the cross-section (press.cpp).
// leave  Each link is a rigid body that follows the pins round the wheel. Soil that a link meets is pushed along in the
//        direction in which its sole moves. The links that still lie on the ground carry the soil between their grousers with them.
//        Slopes steeper than the soil holds slide down.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace
{
	using Field = std::vector<double>;
	constexpr double Open = 500.0;                      // height of a hole in the sole

	std::vector<double> Read(std::FILE* F, std::size_t N)
	{
		std::vector<double> V(N);
		if (std::fread(V.data(), sizeof(double), N, F) != N) { std::fprintf(stderr, "file too short\n"); std::exit(1); }
		return V;
	}

	/** Slopes: soil slides down until none is steeper than it holds. Periodic along x if bRound. Rows X0..X1 only. */
	void Slide(Field& H, const Field& Loose, int Nx, int Ny, double Dx, double Dy, double TanFirm, double TanLoose, int Rounds, bool bRound,
		int X0, int X1, const Field* Tool)
	{
		const double Diagonal = std::sqrt(Dx * Dx + Dy * Dy);
		const int Di[4] = {1, 0, 1, 1}, Dj[4] = {0, 1, 1, -1};
		const double Far[4] = {Dx, Dy, Diagonal, Diagonal};
		for (int R = 0; R < Rounds; ++R)
		{
			double Worst = 0;
			for (int K = 0; K < 4; ++K)
			{
				for (int I = X0; I < X1; ++I)
				{
					int A = I + Di[K];
					if (A >= X1) { if (!bRound || A < Nx) { continue; } A -= Nx; }
					for (int J = std::max(0, -Dj[K]); J < Ny - std::max(0, Dj[K]); ++J)
					{
						const std::size_t P = static_cast<std::size_t>(I) * Ny + J, Q = static_cast<std::size_t>(A) * Ny + J + Dj[K];
						const double D = H[P] - H[Q];
						const std::size_t Up = D > 0 ? P : Q, Low = D > 0 ? Q : P;
						const double L = std::min(1.0, Loose[Up]);
						const double Over = std::fabs(D) - Far[K] * (TanFirm + (TanLoose - TanFirm) * L);
						if (Over <= 0.01) { continue; }
						double Move = 0.25 * Over;
						if (Tool) { Move = std::min(Move, std::max(0.0, (*Tool)[Low] - H[Low])); }
						H[Up] -= Move;
						H[Low] += Move;
						Worst = std::max(Worst, Over);
					}
				}
			}
			if (Worst < 0.05) { break; }
		}
	}

	int Press(std::FILE* In, std::FILE* Out)
	{
		const auto Head = Read(In, 9);
		const int Nx = static_cast<int>(Head[0]), Ny = static_cast<int>(Head[1]);
		const double Dx = Head[2], Dy = Head[3], Deep = Head[4], Reach = Head[5], Fine = Head[6];
		const int J0 = static_cast<int>(Head[7]), J1 = static_cast<int>(Head[8]);         // columns of the track
		const std::size_t N = static_cast<std::size_t>(Nx) * Ny;
		const Field Sole = Read(In, N);
		Field H = Read(In, N);
		Field Q(N, 0), E(N, 0), R(N, 0), P(N, 0), Ap(N, 0), Rise(N, 0), Next(N, 0), Down(N, 0);
		std::vector<char> Hit(N, 0);
		const double Ax = Reach * Reach / (Dx * Dx), Ay = Reach * Reach / (Dy * Dy);
		auto At = [Ny](int I, int J) { return static_cast<std::size_t>(I) * Ny + J; };
		const int Steps = std::max(8, static_cast<int>(std::ceil(Deep / Fine)));
		for (int S = 1; S <= Steps + 40; ++S)
		{
			const double Z = -Deep * std::min(1.0, static_cast<double>(S) / Steps);
			double Total = 0, Most = 0;
			for (int I = 0; I < Nx; ++I)
			{
				for (int J = 0; J < Ny; ++J)
				{
					const std::size_t A = At(I, J);
					const double Over = J >= J0 && J < J1 ? H[A] - (Z + Sole[A]) : 0;
					Hit[A] = Over > 1e-9;
					E[A] = Hit[A] ? Over : 0;
					if (!Hit[A]) { Q[A] = 0; }
					Total += E[A];
					Most = std::max(Most, E[A]);
				}
			}
			if (S > Steps && Most < 0.02) { break; }
			if (Total <= 0) { continue; }
			// conjugate gradients on the area of contact
			auto Apply = [&](const Field& V, Field& W)
			{
				double Dot = 0;
				for (int I = 0; I < Nx; ++I)
				{
					const int F = I + 1 < Nx ? I + 1 : 0, B = I > 0 ? I - 1 : Nx - 1;
					for (int J = J0; J < J1; ++J)
					{
						const std::size_t A = At(I, J);
						if (!Hit[A]) { W[A] = 0; continue; }
						const double L = J > J0 ? V[A - 1] : V[A], U = J + 1 < J1 ? V[A + 1] : V[A];     // V is 0 where there is room
						W[A] = V[A] + Ax * (2 * V[A] - V[At(F, J)] - V[At(B, J)]) + Ay * (2 * V[A] - L - U);
						Dot += V[A] * W[A];
					}
				}
				return Dot;
			};
			Apply(Q, Ap);
			double Rr = 0, Start = 0;
			for (std::size_t A = 0; A < N; ++A) { R[A] = Hit[A] ? E[A] - Ap[A] : 0; P[A] = R[A]; Rr += R[A] * R[A]; Start += E[A] * E[A]; }
			for (int K = 0; K < 1500 && Rr > 1e-10 * Start; ++K)
			{
				const double Al = Rr / Apply(P, Ap);
				double New = 0;
				for (std::size_t A = 0; A < N; ++A) { if (Hit[A]) { Q[A] += Al * P[A]; R[A] -= Al * Ap[A]; New += R[A] * R[A]; } }
				const double Be = New / Rr;
				Rr = New;
				for (std::size_t A = 0; A < N; ++A) { if (Hit[A]) { P[A] = R[A] + Be * P[A]; } }
			}
			// what comes out goes into the cell next to the area of contact
			std::fill(Rise.begin(), Rise.end(), 0.0);
			for (int I = 0; I < Nx; ++I)
			{
				const int F = I + 1 < Nx ? I + 1 : 0, B = I > 0 ? I - 1 : Nx - 1;
				for (int J = J0; J < J1; ++J)
				{
					const std::size_t A = At(I, J);
					if (!Hit[A]) { continue; }
					H[A] -= E[A];
					Down[A] += Q[A];
					if (!Hit[At(F, J)]) { Rise[At(F, J)] += Ax * Q[A]; }
					if (!Hit[At(B, J)]) { Rise[At(B, J)] += Ax * Q[A]; }
					if (J > J0 && !Hit[A - 1]) { Rise[A - 1] += Ay * Q[A]; }
					if (J + 1 < J1 && !Hit[A + 1]) { Rise[A + 1] += Ay * Q[A]; }
				}
			}
			// it lifts the soil there over a width of some centimetres, not of one cell
			for (int K = 0; K < 60; ++K)
			{
				for (int I = 0; I < Nx; ++I)
				{
					const int F = I + 1 < Nx ? I + 1 : 0, B = I > 0 ? I - 1 : Nx - 1;
					for (int J = J0; J < J1; ++J)
					{
						const std::size_t A = At(I, J);
						double V = Rise[A];
						if (!Hit[A])
						{
							for (const std::size_t C : {At(F, J), At(B, J)}) { if (!Hit[C]) { V += 0.2 * (Rise[C] - Rise[A]); } }
							if (J > J0 && !Hit[A - 1]) { V += 0.2 * (Rise[A - 1] - Rise[A]); }
							if (J + 1 < J1 && !Hit[A + 1]) { V += 0.2 * (Rise[A + 1] - Rise[A]); }
						}
						Next[A] = V;
					}
				}
				std::swap(Rise, Next);
			}
			for (std::size_t A = 0; A < N; ++A) { H[A] += Rise[A]; }
		}
		// anything still above the sole goes down
		for (int I = 0; I < Nx; ++I)
		{
			for (int J = J0; J < J1; ++J)
			{
				const std::size_t A = At(I, J);
				const double Over = H[A] - (Sole[A] - Deep);
				if (Over > 0) { H[A] -= Over; Down[A] += Over; }
			}
		}
		std::fwrite(H.data(), sizeof(double), N, Out);
		std::fwrite(Down.data(), sizeof(double), N, Out);
		return 0;
	}

	int Leave(std::FILE* In, std::FILE* Out)
	{
		const auto Head = Read(In, 14);
		const int Np = static_cast<int>(Head[0]), Ny = static_cast<int>(Head[1]);
		const double Dx = Head[2], Dy = Head[3], Deep = Head[4], Slip = Head[5], TanFirm = Head[6], TanLoose = Head[7], Swell = Head[8];
		const int J0 = static_cast<int>(Head[9]), J1 = static_cast<int>(Head[10]);
		const double Radius = Head[11], Climb = Head[12], PinUp = Head[13];      // of the pins round the wheel; angle to the idler; pin over the tips
		const std::size_t N = static_cast<std::size_t>(Np) * Ny;
		const Field Sole = Read(In, N);
		const Field Under = Read(In, N);                  // the soil between the grousers of a link that lies on the ground
		const Field Broken = Read(In, N);                 // 0 firm .. 1 loose
		const Field Outside = Read(In, static_cast<std::size_t>(Ny));    // the ground beside the track
		const double Pitch = Np * Dx;
		const int Print = static_cast<int>(std::lround(Np * (1 - Slip)));          // cells from one print to the next
		constexpr int Links = 12;
		const int Nx = Np * 2 + Print * (Links + 2) + Np;
		const std::size_t Cells = static_cast<std::size_t>(Nx) * Ny;
		Field H(Cells, 0), Loose(Cells, 0), Tool(Cells, 0);
		for (int I = 0; I < Nx; ++I) { for (int J = 0; J < Ny; ++J) { H[static_cast<std::size_t>(I) * Ny + J] = J >= J0 && J < J1 ? -Deep : Outside[J]; } }

		// link K lies with its rear pin at Rear0 + K * Pitch - slid; it is let go when the wheel has passed that pin
		int Slid = 0;                                     // cells
		const int Rear0 = Np * 2 + Print;
		double Wheel = Rear0 * Dx - 1.0;                  // x of the last wheel
		int Free = 0;                                     // links let go
		const double Ratio = Slip > 0 ? Dx * (1 - Slip) / Slip : 2.4;            // way of the vehicle in one step
		const int Parts = std::max(1, static_cast<int>(std::ceil(Ratio / 2.4)));
		double Lost = 0;                                  // packed because it found no room
		auto Row = [Ny](int I) { return static_cast<std::size_t>(I) * Ny; };

		/** Push soil out of a cell along x to the next one with room under the links. */
		auto Shove = [&](int I, int J, double Amount, int Way, bool bNew)
		{
			double Rest = bNew ? Amount * Swell : Amount;
			for (int K = 1; K <= 3 * Np && Rest > 1e-9; ++K)
			{
				const int A = I + Way * K;
				if (A < 0 || A >= Rear0 + Free * Np - Slid) { break; }
				const std::size_t C = Row(A) + J;
				const double Room = Tool[C] - H[C];
				if (Room <= 0) { continue; }
				// no higher than a heap over what is there: the rest goes on
				const double Take = std::min({Rest, Room, std::max(0.4 * Rest, 1.0)});
				H[C] += Take;
				Loose[C] = 1;
				Rest -= Take;
			}
			for (int K = 1; K <= 3 * Np && Rest > 1e-9; ++K)
			{
				for (const int A : {I + Way * K, I - Way * K})
				{
					if (A < 0 || A >= Rear0 + Free * Np - Slid || Rest <= 1e-9) { continue; }
					const std::size_t C = Row(A) + J;
					const double Take = std::min(Rest, std::max(0.0, Tool[C] - H[C]));
					if (Take <= 0) { continue; }
					H[C] += Take; Loose[C] = 1; Rest -= Take;
				}
			}
			Lost += Rest;
		};

		/** Point of the line of the pins at a way behind the point where it leaves the ground. */
		auto Pin = [&](double Way, double& X, double& Z)
		{
			if (Way <= 0) { X = Wheel - Way; Z = 0; return; }
			const double Turn = std::min(Way / Radius, Climb), Straight = Way - Turn * Radius;
			X = Wheel - Radius * std::sin(Turn) - Straight * std::cos(Turn);
			Z = Radius * (1 - std::cos(Turn)) + Straight * std::sin(Turn);
		};

		std::vector<char> Same(static_cast<std::size_t>(Ny), 0);          // columns of the sole like the one before
		for (int J = J0 + 1; J < J1; ++J)
		{
			Same[J] = 1;
			for (int I = 0; I < Np && Same[J]; ++I) { Same[J] = Sole[Row(I) + J] == Sole[Row(I) + J - 1]; }
		}
		std::vector<double> Lowest(static_cast<std::size_t>(Ny), Open);
		for (int I = 0; I < Np; ++I) { for (int J = 0; J < Ny; ++J) { Lowest[J] = std::min(Lowest[J], Sole[Row(I) + J]); } }
		auto Place = [&]()
		{
			std::fill(Tool.begin(), Tool.end(), Open);
			for (int K = std::max(0, Free - 5); K < Free; ++K)
			{
				// the pins of link K: how far they are behind the wheel along the track
				const double RearPin = Wheel - (Rear0 * Dx + K * Pitch - Slid * Dx), FrontPin = RearPin - Pitch;
				double Xa, Za, Xb, Zb;
				Pin(FrontPin, Xa, Za);
				Pin(RearPin, Xb, Zb);
				const double Long = std::hypot(Xa - Xb, Za - Zb), C = (Xa - Xb) / Long, S = (Za - Zb) / Long;   // S < 0: the rear is up
				if (std::min(Za, Zb) > Deep + 400) { continue; }
				const double Xm = (Xa + Xb) / 2, Zm = (Za + Zb) / 2 - Deep + PinUp;
				auto Lay = [&](double L0, double U0, double L1, double U1, int J)
				{
					// from one point of the sole to the next; U: height over the tips
					const double Pa = Xm + L0 * C - (U0 - PinUp) * S, Qa = Zm + L0 * S + (U0 - PinUp) * C;
					const double Pb = Xm + L1 * C - (U1 - PinUp) * S, Qb = Zm + L1 * S + (U1 - PinUp) * C;
					const double Low = std::min(Pa, Pb), High = std::max(Pa, Pb);
					int I = std::max(0, static_cast<int>(std::ceil(Low / Dx - 0.5)));
					for (; I < Nx && (I + 0.5) * Dx <= High; ++I)
					{
						const double T = High - Low > 1e-9 ? ((I + 0.5) * Dx - Pa) / (Pb - Pa) : 0;
						double& Z = Tool[Row(I) + J];
						Z = std::min(Z, Qa + T * (Qb - Qa));
					}
				};
				for (int J = J0; J < J1; ++J)
				{
					if (Same[J]) { continue; }
					for (int I = 0; I < Np; ++I)
					{
						const double U = Sole[Row(I) + J], L = (I + 0.5) * Dx - Pitch / 2;
						if (U < Open) { Lay(L - Dx / 2, U, L + Dx / 2, U, J); }
						if (I + 1 < Np)
						{
							const double V = Sole[Row(I + 1) + J];
							if (std::fabs(U - V) > 0.5) { Lay(L + Dx / 2, std::min(U, 200.0), L + Dx / 2, std::min(V, 200.0), J); }
						}
					}
				}
			}
			for (int I = std::max(0, Rear0 + (Free - 7) * Np - Slid); I < Nx; ++I)
			{
				for (int J = J0 + 1; J < J1; ++J) { if (Same[J]) { Tool[Row(I) + J] = Tool[Row(I) + J - 1]; } }
			}
		};

		while (Free < Links || Wheel < (Rear0 + Free * Np - Slid) * Dx)
		{
			for (int Part = 0; Part < Parts; ++Part)
			{
				Wheel += Ratio / Parts;
				if (Part + 1 == Parts && Slip > 0)
				{
					// the links on the ground go back by one cell and take the soil between their grousers along
					++Slid;
					const int I = Rear0 + Free * Np - Slid;
					if (I > 0 && I < Nx && Free > 0)
					{
						for (int J = J0; J < J1; ++J)
						{
							const std::size_t C = Row(I) + J;
							const double Base = Lowest[J] - Deep, Layer = H[C] - Base;     // cut off at the lowest point of the sole here
							if (Layer <= 0) { continue; }
							H[C] = Base;
							Shove(I, J, Layer, -1, false);
						}
					}
				}
				while (Free < Links && Wheel > (Rear0 + Free * Np - Slid) * Dx)
				{
					// link number Free is let go: from here its soil lies still
					const int I0 = Rear0 + Free * Np - Slid;
					for (int I = 0; I < Np; ++I)
					{
						for (int J = J0; J < J1; ++J)
						{
							H[Row(I0 + I) + J] = Under[Row(I) + J];
							Loose[Row(I0 + I) + J] = Broken[Row(I) + J];
						}
					}
					++Free;
				}
				if (Free == 0) { continue; }
				Place();
				const int Edge = std::min(Nx, Rear0 + Free * Np - Slid), From = std::max(0, Edge - 5 * Np);
				// which way the tips of the link that lifts move over the ground
				const double Turn = std::min(Climb, 0.5 * Pitch / Radius);
				const int Way = 1 - (1 + PinUp / Radius) * std::cos(Turn) / (1 - Slip) < 0 ? -1 : 1;
				for (int S = 0; S < Edge - From; ++S)
				{
					const int I = Way < 0 ? Edge - 1 - S : From + S;
					for (int J = J0; J < J1; ++J)
					{
						const std::size_t C = Row(I) + J;
						const double Over = H[C] - Tool[C];
						if (Over <= 1e-6) { continue; }
						H[C] = Tool[C];
						Shove(I, J, Over, Way, Loose[C] < 0.5);
					}
				}
				Slide(H, Loose, Nx, Ny, Dx, Dy, TanFirm, TanLoose, 2, false, From, Edge, &Tool);
			}
		}
		std::fill(Tool.begin(), Tool.end(), Open);
		const int Done = Rear0 + 8 * Print;
		Slide(H, Loose, Nx, Ny, Dx, Dy, TanFirm, TanLoose, 3000, false, Print, Done, nullptr);
		// three prints from the middle
		const int First = Rear0 + 3 * Print;
		const double Info[3] = {static_cast<double>(Print), Lost * Dx * Dy / Links, 0};
		std::fwrite(Info, sizeof(double), 3, Out);
		std::fwrite(&H[Row(First)], sizeof(double), static_cast<std::size_t>(3 * Print) * Ny, Out);
		return 0;
	}
}

int main(int Count, char** Args)
{
	if (Count != 4) { std::fprintf(stderr, "print press|leave job out\n"); return 1; }
	std::FILE* In = std::fopen(Args[2], "rb");
	std::FILE* Out = std::fopen(Args[3], "wb");
	if (!In || !Out) { std::fprintf(stderr, "cannot open the files\n"); return 1; }
	const int Result = std::string(Args[1]) == "press" ? Press(In, Out) : Leave(In, Out);
	std::fclose(In);
	std::fclose(Out);
	return Result;
}
