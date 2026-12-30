// How much of the soil under a sinking track is squeezed out beside it, and how much is only packed closer.
//
// Cross-section of the track (across, up), plane strain, half of it: a rigid rough plate of the width of the track
// is pressed down, then lifted. Material point method (MLS-MPM with affine velocities, quadratic weights), modified
// Cam clay with cohesion: soil packs closer under load (the cap grows) and shears without changing volume in the
// critical state. The answer: pressure over depth, the profile of the surface, and the volume above the old surface.
//
//   press width depth  density young poisson cohesion friction_deg  pc0 lambda  void_air  dx speed long high out.csv
//   (SI units; pc0: pressure to which the soil was packed before; lambda: d ln(volume) per d ln(pressure);
//    long, high: size of the piece of ground, half of the track at its end;
//    void_air: part of the volume that is air, beyond it the soil cannot be packed)
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace
{
	struct Point
	{
		double X, Y, U = 0, V = 0;
		double C[4] = {0, 0, 0, 0};                  // affine velocity
		double Sxx, Syy, Szz, Sxy = 0;               // stress, tension positive
		double Volume, Mass, Pc, Packed = 0;         // Packed: plastic volume strain, + = closer
	};
}

int main(int Count, char** Args)
{
	if (Count != 16) { std::fprintf(stderr, "15 values, see the head of press.cpp\n"); return 1; }
	const double Width = std::atof(Args[1]), Deep = std::atof(Args[2]), Density = std::atof(Args[3]), Young = std::atof(Args[4]),
		Poisson = std::atof(Args[5]), Cohesion = std::atof(Args[6]), Friction = std::atof(Args[7]) * 3.14159265358979 / 180,
		Pc0 = std::atof(Args[8]), Lambda = std::atof(Args[9]), Air = std::atof(Args[10]), Dx = std::atof(Args[11]), Speed = std::atof(Args[12]);
	constexpr double Gravity = 9.81;
	const double Half = Width / 2, Bulk = Young / (3 * (1 - 2 * Poisson)), Shear = Young / (2 * (1 + Poisson));
	// critical state line in plane strain without change of volume: q = M p + k with the Mohr circle of c and phi
	const double M = std::sqrt(3.0) * std::sin(Friction), Pt = Cohesion / std::tan(Friction);
	const double Long = std::atof(Args[13]), High = std::atof(Args[14]), Above = 0.4 * Width;       // of the soil; room over it
	const int Pad = 3, Nx = static_cast<int>(Long / Dx) + 2 * Pad, Ny = static_cast<int>((High + Above) / Dx) + 2 * Pad;
	const double Wave = std::sqrt((Bulk + 4 * Shear / 3) / Density), Dt = 0.4 * Dx / Wave;
	const double Floor = Pad * Dx, Left = Pad * Dx, Top = Floor + std::round(High / Dx) * Dx;

	std::vector<Point> Points;
	const double Step = Dx / 2;
	for (double X = Left + Step / 2; X < Left + Long; X += Step)
	{
		for (double Y = Floor + Step / 2; Y < Top; Y += Step)
		{
			Point P;
			P.X = X; P.Y = Y;
			P.Volume = Step * Step;
			P.Mass = Density * P.Volume;
			const double Down = Density * Gravity * (Top - Y);
			P.Syy = -Down;
			P.Sxx = P.Szz = -Down * (1 - std::sin(Friction));
			P.Pc = Pc0 + 1.5 * Down;
			Points.push_back(P);
		}
	}
	struct Node { double Mass = 0, U = 0, V = 0; };
	std::vector<Node> Grid(static_cast<std::size_t>(Nx) * Ny);
	const double Load = Deep / Speed, Hold = 0.15 * Load, End = Load + Hold + 0.25;
	double Depth = 0, Smooth = 0, NextOut = 0, Peak = 0;
	std::FILE* Out = std::fopen(Args[15], "w");
	std::fprintf(Out, "kind,a,b\n");
	const long Steps = static_cast<long>(End / Dt);
	for (long N = 0; N < Steps; ++N)
	{
		const double T = N * Dt;
		// down with a soft start, stand, up
		double Plate = 0;
		if (T < Load) { Plate = -Speed * std::min(1.0, T / (0.05 * Load)); }
		else if (T > Load + Hold) { Plate = 0.5; }
		Depth -= Plate * Dt;
		const double Sole = Top - Depth;
		std::fill(Grid.begin(), Grid.end(), Node());
		for (Point& P : Points)
		{
			const int I = static_cast<int>(P.X / Dx - 0.5), J = static_cast<int>(P.Y / Dx - 0.5);
			const double Fx = P.X / Dx - I, Fy = P.Y / Dx - J;
			const double Wx[3] = {0.5 * (1.5 - Fx) * (1.5 - Fx), 0.75 - (Fx - 1) * (Fx - 1), 0.5 * (Fx - 0.5) * (Fx - 0.5)};
			const double Wy[3] = {0.5 * (1.5 - Fy) * (1.5 - Fy), 0.75 - (Fy - 1) * (Fy - 1), 0.5 * (Fy - 0.5) * (Fy - 0.5)};
			const double S = -Dt * P.Volume * 4 / (Dx * Dx);
			const double Axx = S * P.Sxx + P.Mass * P.C[0], Axy = S * P.Sxy + P.Mass * P.C[1], Ayx = S * P.Sxy + P.Mass * P.C[2], Ayy = S * P.Syy + P.Mass * P.C[3];
			for (int A = 0; A < 3; ++A)
			{
				for (int B = 0; B < 3; ++B)
				{
					const double Rx = (A - Fx) * Dx, Ry = (B - Fy) * Dx, W = Wx[A] * Wy[B];
					Node& G = Grid[static_cast<std::size_t>(I + A) * Ny + J + B];
					G.Mass += W * P.Mass;
					G.U += W * (P.Mass * P.U + Axx * Rx + Axy * Ry);
					G.V += W * (P.Mass * P.V + Ayx * Rx + Ayy * Ry);
				}
			}
		}
		double Force = 0;
		const double Damp = 1 - std::min(0.5, 6.0 * Dt);           // quiet, not a wave experiment
		for (int I = 0; I < Nx; ++I)
		{
			for (int J = 0; J < Ny; ++J)
			{
				Node& G = Grid[static_cast<std::size_t>(I) * Ny + J];
				if (G.Mass <= 0) { continue; }
				G.U /= G.Mass; G.V /= G.Mass;
				G.V -= Gravity * Dt;
				G.U *= Damp; G.V *= Damp;
				const double X = I * Dx, Y = J * Dx;
				if (X <= Left + 1e-9) { G.U = 0; }
				if (X >= Left + Long - 1e-9) { G.U = 0; }
				if (Y <= Floor + 1e-9) { G.U = G.V = 0; }
				if (X <= Left + Half + 1e-9 && Y >= Sole && G.V > Plate - 1e-12)
				{
					Force += G.Mass * (G.V - Plate) / Dt;           // the plate only pushes
					G.V = Plate;
					G.U = 0;                                        // rough
				}
			}
		}
		Smooth += (Force / Half - Smooth) * std::min(1.0, Dt / (0.01 * Load));
		if (T < Load && Depth >= NextOut) { std::fprintf(Out, "load,%.5f,%.1f\n", Depth, Smooth); NextOut += Deep / 60; }
		Peak = std::max(Peak, Depth);
		for (Point& P : Points)
		{
			const int I = static_cast<int>(P.X / Dx - 0.5), J = static_cast<int>(P.Y / Dx - 0.5);
			const double Fx = P.X / Dx - I, Fy = P.Y / Dx - J;
			const double Wx[3] = {0.5 * (1.5 - Fx) * (1.5 - Fx), 0.75 - (Fx - 1) * (Fx - 1), 0.5 * (Fx - 0.5) * (Fx - 0.5)};
			const double Wy[3] = {0.5 * (1.5 - Fy) * (1.5 - Fy), 0.75 - (Fy - 1) * (Fy - 1), 0.5 * (Fy - 0.5) * (Fy - 0.5)};
			double U = 0, V = 0, C[4] = {0, 0, 0, 0};
			for (int A = 0; A < 3; ++A)
			{
				for (int B = 0; B < 3; ++B)
				{
					const Node& G = Grid[static_cast<std::size_t>(I + A) * Ny + J + B];
					const double W = Wx[A] * Wy[B], Rx = (A - Fx) * Dx, Ry = (B - Fy) * Dx;
					U += W * G.U; V += W * G.V;
					C[0] += W * G.U * Rx; C[1] += W * G.U * Ry; C[2] += W * G.V * Rx; C[3] += W * G.V * Ry;
				}
			}
			const double K4 = 4 / (Dx * Dx);
			for (int K = 0; K < 4; ++K) { P.C[K] = C[K] * K4; }
			P.U = U; P.V = V;
			P.X = std::clamp(P.X + U * Dt, Left + 1e-6, Left + Long - 1e-6);
			P.Y = std::clamp(P.Y + V * Dt, Floor + 1e-6, (Ny - 3) * Dx);
			// stress: turn with the material, elastic step, back to the yield surface
			const double Ex = P.C[0] * Dt, Ey = P.C[3] * Dt, Exy = 0.5 * (P.C[1] + P.C[2]) * Dt, Spin = 0.5 * (P.C[1] - P.C[2]) * Dt;
			P.Volume *= 1 + Ex + Ey;
			const double Sxx = P.Sxx, Syy = P.Syy;
			P.Sxx += 2 * Spin * P.Sxy; P.Syy -= 2 * Spin * P.Sxy; P.Sxy += Spin * (Syy - Sxx);
			const double Ev = Ex + Ey, La = Bulk - 2 * Shear / 3;
			P.Sxx += La * Ev + 2 * Shear * Ex; P.Syy += La * Ev + 2 * Shear * Ey; P.Szz += La * Ev; P.Sxy += 2 * Shear * Exy;
			double Press = -(P.Sxx + P.Syy + P.Szz) / 3;
			const double Dxx = P.Sxx + Press, Dyy = P.Syy + Press, Dzz = P.Szz + Press;
			const double Qt = std::sqrt(1.5 * (Dxx * Dxx + Dyy * Dyy + Dzz * Dzz + 2 * P.Sxy * P.Sxy));
			double Q = Qt;
			if (Press < -Pt) { Press = -Pt; Q = 0; }                // torn apart: no stress
			for (int K = 0; K < 30; ++K)
			{
				const double F = Q * Q + M * M * (Press + Pt) * (Press - P.Pc);
				if (F <= 1e-6 * M * M * P.Pc * P.Pc) { break; }
				const double Dp = M * M * (2 * Press + Pt - P.Pc), Dq = 2 * Q;
				// beyond the air in it the soil does not pack
				const double Room = std::max(1e-3, 1 - std::max(0.0, P.Packed) / Air);
				const double Harden = P.Pc / (Lambda * Room);
				const double Gm = F / (Bulk * Dp * Dp + 3 * Shear * Dq * Dq + std::max(0.0, M * M * (Press + Pt) * Harden * Dp) + 1e-9);
				const double Dv = Gm * Dp;
				Press -= Bulk * Dv;
				Q = std::max(0.0, Q - 3 * Shear * Gm * Dq);
				P.Packed += Dv;
				P.Pc = std::max(0.2 * Pc0, P.Pc * std::exp(std::clamp(Dv / (Lambda * Room), -0.5, 0.5)));
				if (Press < -Pt) { Press = -Pt; Q = 0; break; }
			}
			const double R = Qt > 1e-9 ? Q / Qt : 0;
			P.Sxx = Dxx * R - Press; P.Syy = Dyy * R - Press; P.Szz = Dzz * R - Press; P.Sxy *= R;
		}
	}
	// the surface: the height of the topmost points in columns, on top of half a point
	const int Columns = static_cast<int>(Long / Dx);
	std::vector<double> Surface(Columns, 0), Closer(Columns, 0);
	for (const Point& P : Points)
	{
		const int I = std::min(Columns - 1, static_cast<int>((P.X - Left) / Dx));
		Surface[I] = std::max(Surface[I], P.Y + 0.5 * std::sqrt(P.Volume));
		Closer[I] += P.Mass / Density - P.Volume;
	}
	for (int I = 0; I < Columns; ++I) { std::fprintf(Out, "surface,%.4f,%.5f\n", (I + 0.5) * Dx, Surface[I] - Top); }
	for (int I = 0; I < Columns; ++I) { std::fprintf(Out, "closer,%.4f,%.5f\n", (I + 0.5) * Dx, Closer[I] / Dx); }
	std::fclose(Out);
	std::printf("%.5f %.1f %ld %zu\n", Peak, Smooth, Steps, Points.size());
	return 0;
}
