// The soil that a track pushes aside when it moves sideways in its rut, as it does in a turn.
//
// Cross-section of the track (across, up), plane strain, both sides: the plate of sim/track_print/press.cpp is pressed
// down, moves sideways at its depth, moves back or not, and is lifted. The soil is the one of press.cpp (material point
// method, modified Cam clay with cohesion). New here, and only from the moment the plate moves sideways:
//   - the sides of the plate push and rub, its sole rubs (press.cpp: rough everywhere)
//   - soil that is sheared far loses cohesion, soil that is torn apart carries nothing until the gap is closed again,
//     and soil does not swell without end
//   - far from the track the ground is held still, which saves time
//
//   side values.txt out.txt        values.txt: lines "name value [value ...]", see build.py
// SI units. X: + is the side to which the plate moves first.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

namespace
{
	constexpr double Gravity = 9.81;
	constexpr int Pad = 3;

	struct Values
	{
		double Width = 0, Deep = 0, Density = 0, Young = 0, Poisson = 0, Cohesion = 0, Friction = 0, Pc0 = 0, Lambda = 0, Air = 0;
		double Dx = 0, PressSpeed = 1, SideSpeed = 1, Long = 0, High = 0, More = 0;      // More: extra room on the side X > 0
		double Still = 0, StillDeep = 0;                    // beyond this far from the edges, and below this, the ground is held still (0: nowhere)
		double Left = 1, Shear = 1, Swell = 1, Swells = 0.3;            // part of the cohesion that is left after this shear strain; volume of loose soil, and how fast it gets there: volume strain per shear strain
		double RubSole = 0.5, RubSide = 0.4, Settle = 0.5, Courant = 0.4, Wall = 0, Deeper = 0, Again = 0, Carry = 0, Strong = 0;
		// Wall: height of the sides of the plate (0: no end, the wheels stand on the track); Deeper: part of the depth pressed only after the way out; Again: a second track on the heap, from this way on (0: none);
		// Carry: 1 = the load stays the same on the way, 0 = the depth stays the same;
		// Strong: 1 = soil packed harder than it is loaded keeps the strength of the Cam clay, as in press.cpp
		std::vector<double> Ways;
	};

	bool Read(const char* Path, Values& V)
	{
		std::FILE* File = std::fopen(Path, "r");
		if (!File) { return false; }
		struct { const char* Name; double* To; } const Names[] = {
			{"width", &V.Width}, {"depth", &V.Deep}, {"density", &V.Density}, {"young", &V.Young}, {"poisson", &V.Poisson}, {"cohesion", &V.Cohesion},
			{"friction", &V.Friction}, {"packed_before", &V.Pc0}, {"packing", &V.Lambda}, {"air", &V.Air}, {"dx", &V.Dx}, {"press_speed", &V.PressSpeed},
			{"side_speed", &V.SideSpeed}, {"long", &V.Long}, {"high", &V.High}, {"more", &V.More}, {"still", &V.Still}, {"still_deep", &V.StillDeep},
			{"cohesion_left", &V.Left}, {"shear_to_loose", &V.Shear}, {"swell", &V.Swell}, {"swells", &V.Swells}, {"rub_sole", &V.RubSole}, {"rub_side", &V.RubSide},
			{"settle", &V.Settle}, {"courant", &V.Courant}, {"wall", &V.Wall}, {"deeper", &V.Deeper}, {"again", &V.Again}, {"carry", &V.Carry}, {"strong", &V.Strong}};
		char Line[512];
		bool bKnown = true;
		while (std::fgets(Line, sizeof Line, File))
		{
			char* Next = std::strtok(Line, " \t\r\n");
			if (!Next) { continue; }
			const std::string Name = Next;
			if (Name == "ways")
			{
				while ((Next = std::strtok(nullptr, " \t\r\n")) != nullptr) { V.Ways.push_back(std::atof(Next)); }
				continue;
			}
			Next = std::strtok(nullptr, " \t\r\n");
			bool bFound = false;
			for (const auto& N : Names) { if (Name == N.Name && Next) { *N.To = std::atof(Next); bFound = true; } }
			if (!bFound) { std::fprintf(stderr, "unknown: %s\n", Name.c_str()); bKnown = false; }
		}
		std::fclose(File);
		return bKnown && V.Width > 0 && V.Deep > 0 && V.Dx > 0;
	}

	struct Point
	{
		double X, Y, U = 0, V = 0;
		double C[4] = {0, 0, 0, 0};                  // affine velocity
		double Sxx, Syy, Szz, Sxy = 0;               // stress, tension positive
		double Volume, Mass, Pc, Packed = 0;         // Packed: plastic volume strain, + = closer
		double Sheared = 0, Gap = 0;                 // plastic shear strain since the plate moves sideways; strain of open cracks
	};
	struct Node { double Mass = 0, U = 0, V = 0; };

	/** What the plate feels, per metre of track. */
	struct Load { double Down = 0, Ahead = 0, Sole = 0; };       // N/m: on the sole, on the side that pushes, rubbing under the sole (both against the motion)

	class Section
	{
	public:
		explicit Section(const Values& In) : P(In)
		{
			Half = P.Width / 2;
			Bulk = P.Young / (3 * (1 - 2 * P.Poisson));
			Shear = P.Young / (2 * (1 + P.Poisson));
			const double Phi = P.Friction * 3.14159265358979 / 180;
			M = std::sqrt(3.0) * std::sin(Phi);
			PtFirm = P.Cohesion / std::tan(Phi);
			Loosest = -std::log(P.Swell);
			Nx = static_cast<int>((2 * P.Long + P.More) / P.Dx) + 2 * Pad;
			Ny = static_cast<int>((P.High + 0.9 * P.Width) / P.Dx) + 2 * Pad;
			const double Wave = std::sqrt((Bulk + 4 * Shear / 3) / P.Density);
			Dt = P.Courant * P.Dx / Wave;
			Floor = Edge = Pad * P.Dx;
			Top = Floor + std::round(P.High / P.Dx) * P.Dx;
			Middle = Edge + std::round(P.Long / P.Dx) * P.Dx;
			End = Middle + std::round((P.Long + P.More) / P.Dx) * P.Dx;
			const double Step = P.Dx / 2;
			for (double X = Edge + Step / 2; X < End; X += Step)
			{
				for (double Y = Floor + Step / 2; Y < Top; Y += Step)
				{
					Point Q;
					Q.X = X; Q.Y = Y;
					Q.Volume = Step * Step;
					Q.Mass = P.Density * Q.Volume;
					const double Over = P.Density * Gravity * (Top - Y);
					Q.Syy = -Over;
					Q.Sxx = Q.Szz = -Over * (1 - std::sin(Phi));
					Q.Pc = P.Pc0 + 1.5 * Over;
					Points.push_back(Q);
				}
			}
			Grid.resize(static_cast<std::size_t>(Nx) * Ny);
		}

		void Press(double Way)
		{
			const double Time = Way / P.PressSpeed;
			for (double T = 0; T < Time; T += Dt)
			{
				Step(0, -P.PressSpeed * std::min(1.0, T / (0.05 * Time)));
				Carried += (Now.Down - Carried) * std::min(1.0, Dt / (0.01 * Time));
			}
			for (double T = 0; T < 0.15 * Time; T += Dt) { Step(0, 0); }
		}

		/** From here on the ground far away stands still and the loosening counts. */
		void Loosen()
		{
			bLoose = true;
			if (P.Still <= 0) { return; }
			LowX = Middle - Half - P.Still;
			HighX = Middle + Half + P.More + P.Still;
			LowY = Top - P.StillDeep;
			// the resting points no longer take part, but they still belong to the ground when the surface is drawn
			auto Rests = [this](const Point& Q) { return Q.X < LowX - 3 * P.Dx || Q.X > HighX + 3 * P.Dx || Q.Y < LowY - 3 * P.Dx; };
			for (const Point& Q : Points) { if (Rests(Q)) { Resting.push_back(Q); } }
			Points.erase(std::remove_if(Points.begin(), Points.end(), Rests), Points.end());
		}

		void Aside(double Way)                               // signed
		{
			const double Time = std::fabs(Way) / P.SideSpeed, Speed = Way > 0 ? P.SideSpeed : -P.SideSpeed;
			Load Sum;
			const double Goal = Place + Way;
			double Smooth = Carried;
			for (double T = 0; T < Time; T += Dt)
			{
				// with a load: the plate sinks until the ground carries it again; without: it keeps its depth
				Step(Speed, P.Carry > 0 && Smooth < Carried ? -0.5 * (1 - Smooth / Carried) : 0);
				Smooth += (Now.Down - Smooth) * std::min(1.0, Dt / 0.004);
				if (T > Time - 0.02 / P.SideSpeed) { Sum.Down += Now.Down; Sum.Ahead += Now.Ahead; Sum.Sole += Now.Sole; Count += 1; }
			}
			Place = Goal;
			if (Count > 0) { Mean = {Sum.Down / Count, Sum.Ahead / Count, Sum.Sole / Count}; }
			Count = 0;
		}

		void Lift()
		{
			double Highest = 0;                                     // of the soil that touches the plate or stands beside it
			for (const Point& Q : Points) { Highest = std::max(Highest, Q.Y - Top); }
			while (Depth > -Highest - 2 * P.Dx) { Step(0, 0.5); }
			Place = 1e3;                                            // out of the way
			for (double T = 0; T < P.Settle; T += Dt) { Step(0, 0); }
		}

		/** Set the plate down over X (from the middle of the first place) to the depth of the first rut, or until it carries Force (N/m) before that. */
		double Tread(double X, double Force)
		{
			Place = X;
			Depth = 0;
			for (const Point& Q : Points) { Depth = std::min(Depth, Top - Q.Y - 2 * P.Dx); }
			double Smooth = 0;
			while (Smooth < Force && Depth < P.Deep)
			{
				Step(0, -P.PressSpeed);
				Smooth += (Now.Down - Smooth) * std::min(1.0, Dt / 0.002);
			}
			return Depth;
		}

		void Step(double PlateU, double PlateV)
		{
			Depth -= PlateV * Dt;
			Place += PlateU * Dt;
			const double Sole = Top - Depth, Dx = P.Dx, Right = Middle + Place + Half, Leftmost = Middle + Place - Half;
			std::fill(Grid.begin(), Grid.end(), Node());
			for (const Point& Q : Points)
			{
				const int I = static_cast<int>(Q.X / Dx - 0.5), J = static_cast<int>(Q.Y / Dx - 0.5);
				const double Fx = Q.X / Dx - I, Fy = Q.Y / Dx - J;
				const double Wx[3] = {0.5 * (1.5 - Fx) * (1.5 - Fx), 0.75 - (Fx - 1) * (Fx - 1), 0.5 * (Fx - 0.5) * (Fx - 0.5)};
				const double Wy[3] = {0.5 * (1.5 - Fy) * (1.5 - Fy), 0.75 - (Fy - 1) * (Fy - 1), 0.5 * (Fy - 0.5) * (Fy - 0.5)};
				const double S = -Dt * Q.Volume * 4 / (Dx * Dx);
				const double Axx = S * Q.Sxx + Q.Mass * Q.C[0], Axy = S * Q.Sxy + Q.Mass * Q.C[1], Ayx = S * Q.Sxy + Q.Mass * Q.C[2], Ayy = S * Q.Syy + Q.Mass * Q.C[3];
				for (int A = 0; A < 3; ++A)
				{
					const double Rx = (A - Fx) * Dx, Px = Q.Mass * Q.U + Axx * Rx, Py = Q.Mass * Q.V + Ayx * Rx;
					Node* G = &Grid[static_cast<std::size_t>(I + A) * Ny + J];
					for (int B = 0; B < 3; ++B)
					{
						const double Ry = (B - Fy) * Dx, W = Wx[A] * Wy[B];
						G[B].Mass += W * Q.Mass;
						G[B].U += W * (Px + Axy * Ry);
						G[B].V += W * (Py + Ayy * Ry);
					}
				}
			}
			Now = Load();
			const double Damp = 1 - std::min(0.5, 6.0 * Dt);        // quiet, not a wave experiment
			for (int I = 0; I < Nx; ++I)
			{
				const double X = I * Dx;
				const bool bHeld = P.Still > 0 && bLoose && (X <= LowX || X >= HighX);
				for (int J = 0; J < Ny; ++J)
				{
					Node& G = Grid[static_cast<std::size_t>(I) * Ny + J];
					if (G.Mass <= 0) { continue; }
					const double Y = J * Dx;
					if (bHeld || Y <= Floor + 1e-9 || (P.Still > 0 && bLoose && Y <= LowY)) { G.U = G.V = 0; continue; }
					G.U /= G.Mass; G.V /= G.Mass;
					G.V -= Gravity * Dt;
					G.U *= Damp; G.V *= Damp;
					if (X <= Edge + 1e-9 || X >= End - 1e-9) { G.U = 0; }
					if (X < Leftmost - 1e-9 || X > Right + 1e-9 || Y < Sole) { continue; }
					if (P.Wall > 0 && Y > Sole + P.Wall) { continue; }
					if (!bLoose)
					{
						if (G.V > PlateV - 1e-12)
						{
							Now.Down += G.Mass * (G.V - PlateV) / Dt;       // the plate only pushes
							G.V = PlateV;
							G.U = 0;                                        // rough
						}
						continue;
					}
					const double Up = Y - Sole, In = std::min(X - Leftmost, Right - X);
					if (P.Wall > 0 && P.Wall - Up < std::min(Up, In))       // soil that has fallen on the track
					{
						if (G.V < PlateV)
						{
							const double Push = PlateV - G.V;
							G.V = PlateV;
							G.U += std::clamp(PlateU - G.U, -P.RubSole * Push, P.RubSole * Push);
						}
						continue;
					}
					if (Up <= In)
					{
						if (G.V <= PlateV) { continue; }
						const double Push = G.V - PlateV, Rub = std::clamp(PlateU - G.U, -P.RubSole * Push, P.RubSole * Push);
						G.V = PlateV;
						G.U += Rub;
						Now.Down += G.Mass * Push / Dt;
						Now.Sole += G.Mass * Rub * (PlateU < 0 ? -1 : 1) / Dt;
					}
					else
					{
						const double Out = Right - X < X - Leftmost ? 1 : -1;
						const double Push = Out * (PlateU - G.U);           // the side goes into the soil
						if (Push <= 0) { continue; }
						G.U = PlateU;
						// a rising plate does not carry the heap up with it: the links really roll off
						if (PlateV <= 0) { G.V += std::clamp(PlateV - G.V, -P.RubSide * Push, P.RubSide * Push); }
						if (Out * PlateU > 0) { Now.Ahead += G.Mass * Push / Dt; }
					}
				}
			}
			for (Point& Q : Points) { Move(Q); }
		}

		/** Height of the ground without its gaps, m over the old ground, at steps of Fine from the middle of the first place. */
		std::vector<double> Surface(double From, double To, double Fine) const
		{
			const int N = static_cast<int>(std::lround((To - From) / Fine)) + 1;
			std::vector<double> H(N, 0);
			const double R = P.Dx;                              // a point spreads over a smooth hump two cells wide
			for (const std::vector<Point>* Set : {&Points, &Resting})
			{
				for (const Point& Q : *Set)
				{
					const double At = Q.X - Middle, Area = Q.Volume * std::exp(-Q.Gap);
					const int I0 = std::max(0, static_cast<int>(std::ceil((At - R - From) / Fine))), I1 = std::min(N - 1, static_cast<int>(std::floor((At + R - From) / Fine)));
					for (int I = I0; I <= I1; ++I)
					{
						const double D = 1 - std::fabs(From + I * Fine - At) / R;
						H[I] += Area * D / R;
					}
				}
			}
			for (double& Value : H) { Value -= Top - Floor; }
			return H;
		}

		/** As press.cpp draws it: the topmost points in columns of one cell. */
		std::vector<double> Topmost(double From, double To, double Fine) const
		{
			const int N = static_cast<int>(std::lround((To - From) / Fine)) + 1;
			std::vector<double> High(Nx, -1), H(N, 0);
			for (const std::vector<Point>* Set : {&Points, &Resting})
			{
				for (const Point& Q : *Set)
				{
					double& Value = High[static_cast<int>((Q.X - Edge) / P.Dx)];
					Value = std::max(Value, Q.Y + 0.5 * std::sqrt(Q.Volume) - Top);
				}
			}
			for (int I = 0; I < N; ++I) { H[I] = High[std::clamp(static_cast<int>((From + I * Fine + Middle - Edge) / P.Dx), 0, Nx - 1)]; }
			return H;
		}

		/** Area (m2) that the soil has lost by packing, gained by swelling. */
		double Closer() const
		{
			double Sum = 0;
			for (const std::vector<Point>* Set : {&Points, &Resting}) { for (const Point& Q : *Set) { Sum += Q.Mass / P.Density - Q.Volume * std::exp(-Q.Gap); } }
			return Sum;
		}

		std::size_t Moving() const { return Points.size(); }

		Load Now, Mean;
		double Depth = 0, Place = 0, Carried = 0;            // Carried: N/m, at the end of the pressing

	private:
		void Move(Point& Q) const
		{
			const double Dx = P.Dx;
			const int I = static_cast<int>(Q.X / Dx - 0.5), J = static_cast<int>(Q.Y / Dx - 0.5);
			const double Fx = Q.X / Dx - I, Fy = Q.Y / Dx - J;
			const double Wx[3] = {0.5 * (1.5 - Fx) * (1.5 - Fx), 0.75 - (Fx - 1) * (Fx - 1), 0.5 * (Fx - 0.5) * (Fx - 0.5)};
			const double Wy[3] = {0.5 * (1.5 - Fy) * (1.5 - Fy), 0.75 - (Fy - 1) * (Fy - 1), 0.5 * (Fy - 0.5) * (Fy - 0.5)};
			double U = 0, V = 0, C[4] = {0, 0, 0, 0};
			for (int A = 0; A < 3; ++A)
			{
				const Node* G = &Grid[static_cast<std::size_t>(I + A) * Ny + J];
				const double Rx = (A - Fx) * Dx;
				for (int B = 0; B < 3; ++B)
				{
					const double W = Wx[A] * Wy[B], Ry = (B - Fy) * Dx, Wu = W * G[B].U, Wv = W * G[B].V;
					U += Wu; V += Wv;
					C[0] += Wu * Rx; C[1] += Wu * Ry; C[2] += Wv * Rx; C[3] += Wv * Ry;
				}
			}
			const double K4 = 4 / (Dx * Dx);
			for (int K = 0; K < 4; ++K) { Q.C[K] = C[K] * K4; }
			Q.U = U; Q.V = V;
			Q.X = std::clamp(Q.X + U * Dt, Edge + 1e-6, End - 1e-6);
			Q.Y = std::clamp(Q.Y + V * Dt, Floor + 1e-6, (Ny - 3) * Dx);
			// stress: turn with the material, elastic step, back to the yield surface
			const double Ex = Q.C[0] * Dt, Ey = Q.C[3] * Dt, Exy = 0.5 * (Q.C[1] + Q.C[2]) * Dt, Spin = 0.5 * (Q.C[1] - Q.C[2]) * Dt;
			Q.Volume *= 1 + Ex + Ey;
			const double Sxx = Q.Sxx, Syy = Q.Syy;
			Q.Sxx += 2 * Spin * Q.Sxy; Q.Syy -= 2 * Spin * Q.Sxy; Q.Sxy += Spin * (Syy - Sxx);
			const double Ev = Ex + Ey, La = Bulk - 2 * Shear / 3;
			Q.Sxx += La * Ev + 2 * Shear * Ex; Q.Syy += La * Ev + 2 * Shear * Ey; Q.Szz += La * Ev; Q.Sxy += 2 * Shear * Exy;
			double Press = -(Q.Sxx + Q.Syy + Q.Szz) / 3;
			const double Dxx = Q.Sxx + Press, Dyy = Q.Syy + Press, Dzz = Q.Szz + Press;
			const double Qt = std::sqrt(1.5 * (Dxx * Dxx + Dyy * Dyy + Dzz * Dzz + 2 * Q.Sxy * Q.Sxy));
			double S = Qt;
			const double Pt = bLoose ? PtFirm * (1 - (1 - P.Left) * std::min(1.0, Q.Sheared / P.Shear)) : PtFirm;
			if (bLoose && Q.Gap > 0 && Press > 0)                       // the crack closes before the soil carries again
			{
				const double Close = std::min(Q.Gap, Press / Bulk);
				Q.Gap -= Close;
				Press -= Bulk * Close;
			}
			if (Press < -Pt)                                            // torn apart: no stress
			{
				if (bLoose) { Q.Gap += (-Pt - Press) / Bulk; Q.Sheared = std::max(Q.Sheared, P.Shear * std::min(1.0, Q.Gap / 0.02)); }
				Press = -Pt;
				S = 0;
			}
						for (int K = 0; K < 30; ++K)
			{
				if (bLoose && P.Strong <= 0 && 2 * Press + Pt < Q.Pc)
				{
					// packed harder than it is loaded: it slides at its measured cohesion and friction (the ellipse of the Cam clay
					// would hold several times as much), and swells on the way until it is as loose as it gets
					const double Over = S - M * (Press + Pt);
					if (Over > 0)
					{
						S -= Over;
						const double Swells = std::clamp(P.Swells * Over / (3 * Shear), 0.0, std::max(0.0, Q.Packed - Loosest));
						Q.Packed -= Swells;
						Press += Bulk * Swells;
					}
					break;
				}
				const double F = S * S + M * M * (Press + Pt) * (Press - Q.Pc);
				if (F <= 1e-6 * M * M * Q.Pc * Q.Pc) { break; }
				const double Dp = M * M * (2 * Press + Pt - Q.Pc), Dq = 2 * S;
				// beyond the air in it the soil does not pack
				const double Room = std::max(1e-3, 1 - std::max(0.0, Q.Packed) / P.Air);
				const double Harden = Q.Pc / (P.Lambda * Room);
				const double Gm = F / (Bulk * Dp * Dp + 3 * Shear * Dq * Dq + std::max(0.0, M * M * (Press + Pt) * Harden * Dp) + 1e-9);
				const double Dv = Gm * Dp;
				Press -= Bulk * Dv;
				S = std::max(0.0, S - 3 * Shear * Gm * Dq);
				Q.Packed += Dv;
				Q.Pc = std::max(0.2 * P.Pc0, Q.Pc * std::exp(std::clamp(Dv / (P.Lambda * Room), -0.5, 0.5)));
				if (Press < -Pt) { Press = -Pt; S = 0; break; }
			}
			if (bLoose) { Q.Sheared += (Qt - S) / (3 * Shear) * std::sqrt(3.0); }
			const double R = Qt > 1e-9 ? S / Qt : 0;
			Q.Sxx = Dxx * R - Press; Q.Syy = Dyy * R - Press; Q.Szz = Dzz * R - Press; Q.Sxy *= R;
		}

		Values P;
		double Half, Bulk, Shear, M, PtFirm, Loosest, Dt, Floor, Edge, Top, Middle, End, LowX = 0, HighX = 0, LowY = 0;
		int Nx, Ny, Count = 0;
		bool bLoose = false;
		std::vector<Point> Points, Resting;
		std::vector<Node> Grid;
	};
}

int main(int Arguments, char** Args)
{
	Values V;
	if (Arguments < 3 || !Read(Args[1], V)) { std::fprintf(stderr, "side values.txt out.txt\n"); return 1; }
	const int Threads = Arguments > 3 ? std::atoi(Args[3]) : 1;
	const double From = -(V.Width / 2 + 2.1), To = V.Width / 2 + V.More + 2.1, Fine = 0.005;
	std::FILE* Out = std::fopen(Args[2], "w");
	if (!Out) { return 1; }

	Section Start(V);
	Start.Press(V.Deep * (1 - V.Deeper));
	const double Carried = Start.Carried;
	if (!V.Ways.empty()) { Start.Loosen(); }              // without a way sideways: just press.cpp
	struct Job { int Motion; double Way; Section State; Load Force; double Again, Closer, Depth; std::vector<double> H, T, H2; };
	std::vector<Job> Jobs;
	Jobs.push_back({0, 0.0, Start, Load(), 0, 0, 0, {}, {}, {}});
	if (V.Deeper > 0) { Section S = Start; S.Press(V.Deep * V.Deeper); Jobs[0].State = S; }
	Section Moves = Start;
	double Went = 0;
	for (double Way : V.Ways)
	{
		Moves.Aside(Way - Went);
		Went = Way;
		for (int Motion = 0; Motion < 2; ++Motion) { Jobs.push_back({Motion, Way, Moves, Moves.Mean, 0, 0, 0, {}, {}, {}}); }
	}
	std::atomic<int> Next(static_cast<int>(Jobs.size()) - 1);
	auto Work = [&]()
	{
		for (int N = Next--; N >= 0; N = Next--)
		{
			Job& J = Jobs[N];
			if (V.Deeper > 0 && J.Way > 0) { J.State.Press(V.Deep * V.Deeper); }
			if (J.Motion == 1) { J.State.Aside(-J.Way); J.Force = J.State.Mean; }
			J.Depth = J.State.Depth;
			J.State.Lift();
			J.H = J.State.Surface(From, To, Fine);
			J.T = J.State.Topmost(From, To, Fine);
			J.Closer = J.State.Closer();
			if (V.Again > 0 && J.Motion == 0 && J.Way >= V.Again - 1e-9)
			{
				// a second track whose middle runs over the top of the heap
				int Best = 0;
				for (int I = 0; I < static_cast<int>(J.H.size()); ++I) { if (J.H[I] > J.H[Best]) { Best = I; } }
				J.Again = J.State.Tread(std::min(From + Best * Fine, J.Way + V.Width / 2 + 0.3), Carried);
				J.State.Lift();
				J.H2 = J.State.Surface(From, To, Fine);
			}
		}
	};
	std::vector<std::thread> Pool;
	for (int N = 1; N < Threads; ++N) { Pool.emplace_back(Work); }
	Work();
	for (std::thread& T : Pool) { T.join(); }
	std::fprintf(Out, "grid %.6f %.6f\npressed %.1f\npoints %zu\n", From, Fine, Carried, Start.Moving());
	for (const Job& J : Jobs)
	{
		std::fprintf(Out, "case %d %.4f %.1f %.1f %.1f %.7f %.5f %.5f\n", J.Motion, J.Way, J.Force.Down, J.Force.Ahead, J.Force.Sole, J.Closer, J.Again, J.Depth);
		for (const auto* H : {&J.H, &J.T, &J.H2})
		{
			std::fprintf(Out, "%s", H == &J.H ? "fill" : H == &J.T ? "top" : "again");
			for (double Value : *H) { std::fprintf(Out, " %.5f", Value); }
			std::fprintf(Out, "\n");
		}
	}
	std::fclose(Out);
	return 0;
}
