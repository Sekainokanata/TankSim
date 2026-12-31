// Drives the Tiger over soil without Unreal and looks at what the ground shows afterwards: the bytes of the prints
// (TigerPrint.h), the soil beside the ruts, and the very shader of the game (terrain/ue/print.hlsl), run here as C++.
//
//   soil_check drive.txt prints.raw width height field|soft out.ppm [seconds] [steer at s] [near m]      checks, and a picture of the ground from above
#include "TigerDrive.h"
#include "TigerPrint.h"
#include "TigerPrintTable.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

// ---- as much of HLSL as the shader needs
namespace Shader
{
	struct float2
	{
		float x = 0, y = 0;
		float2() = default;
		float2(double A, double B) : x(static_cast<float>(A)), y(static_cast<float>(B)) {}
	};
	struct float3
	{
		union { struct { float x, y, z; }; float2 xy; };
		float3(double A = 0, double B = 0, double C = 0) : x(static_cast<float>(A)), y(static_cast<float>(B)), z(static_cast<float>(C)) {}
	};
	struct float4
	{
		float x = 0, y = 0, z = 0, w = 0, r = 0;
		float4() = default;
		float4(double A, double B, double C, double D) : x(static_cast<float>(A)), y(static_cast<float>(B)), z(static_cast<float>(C)), w(static_cast<float>(D)), r(x) {}
	};
	struct int2 { int x, y; explicit int2(float2 V) : x(static_cast<int>(V.x)), y(static_cast<int>(V.y)) {} };
	struct int3 { int x, y, z; int3(int2 V, int C) : x(V.x), y(V.y), z(C) {} };
	float2 operator+(float2 A, float2 B) { return {A.x + B.x, A.y + B.y}; }
	float2 operator-(float2 A, float2 B) { return {A.x - B.x, A.y - B.y}; }
	float2 operator+(float2 A, double B) { return {A.x + B, A.y + B}; }
	float2 operator*(float2 A, double B) { return {A.x * B, A.y * B}; }
	float2 operator/(float2 A, double B) { return {A.x / B, A.y / B}; }
	float2 operator/(float2 A, float2 B) { return {A.x / B.x, A.y / B.y}; }
	float4 operator*(float4 A, double B) { return {A.x * B, A.y * B, A.z * B, A.w * B}; }
	double saturate(double X) { return X < 0 ? 0 : X > 1 ? 1 : X; }
	double lerp(double A, double B, double S) { return A + (B - A) * S; }
	double smoothstep(double A, double B, double X) { const double T = saturate((X - A) / (B - A)); return T * T * (3 - 2 * T); }
	double frac(double X) { return X - std::floor(X); }
	double clamp(double X, double A, double B) { return X < A ? A : X > B ? B : X; }
	float2 clamp(float2 X, double A, double B) { return {clamp(X.x, A, B), clamp(X.y, A, B)}; }
	double min(double A, double B) { return A < B ? A : B; }
	double max(double A, double B) { return A > B ? A : B; }
	float2 min(float2 A, double B) { return {min(A.x, B), min(A.y, B)}; }
	double round(double X) { return std::floor(X + 0.5); }
	float2 round(float2 A) { return {round(A.x), round(A.y)}; }
	float4 round(float4 A) { return {round(A.x), round(A.y), round(A.z), round(A.w)}; }
	double floor(double X) { return std::floor(X); }
	float2 floor(float2 A) { return {std::floor(A.x), std::floor(A.y)}; }
	double dot(float2 A, float2 B) { return A.x * B.x + A.y * B.y; }
	double dot(float3 A, float3 B) { return A.x * B.x + A.y * B.y + A.z * B.z; }
	float3 normalize(float3 A) { const double L = std::sqrt(dot(A, A)); return {A.x / L, A.y / L, A.z / L}; }
	double fmod(double A, double B) { return std::fmod(A, B); }
	double abs(double A) { return std::fabs(A); }
	using std::cos;
	using std::sin;

	struct SamplerState {};
	struct FPicture
	{
		int Wide = 0, High = 0;
		std::vector<unsigned short> Heights;          // T_prints
		std::vector<unsigned char> Bytes;             // RT_Prints
		float4 Load(int3 At) const
		{
			if (At.x < 0 || At.y < 0 || At.x >= Wide || At.y >= High) { std::fprintf(stderr, "read outside the picture\n"); std::exit(1); }
			const unsigned char* B = &Bytes[4 * (static_cast<std::size_t>(At.y) * Wide + At.x)];
			return float4(B[0] / 255.0, B[1] / 255.0, B[2] / 255.0, B[3] / 255.0);
		}
	};
	using Texture2D = const FPicture&;
	float4 Texture2DSampleLevel(Texture2D T, SamplerState, float2 Uv, int)
	{
		const double X = Uv.x * T.Wide - 0.5, Y = Uv.y * T.High - 0.5, Fx = std::floor(X), Fy = std::floor(Y);
		auto At = [&](double A, double B)
		{
			const int I = static_cast<int>(clamp(A, 0, T.Wide - 1)), J = static_cast<int>(clamp(B, 0, T.High - 1));
			return T.Heights[static_cast<std::size_t>(J) * T.Wide + I] / 65535.0;
		};
		const double V = lerp(lerp(At(Fx, Fy), At(Fx + 1, Fy), X - Fx), lerp(At(Fx, Fy + 1), At(Fx + 1, Fy + 1), X - Fx), Y - Fy);
		return float4(V, 0, 0, 0);
	}

	float3 Print(float3 Pos, float2 Local, float2 Slot, float3 Sight, float3 Up, float Near, float Deep, float Soft, Texture2D Prints, Texture2D Sheet)
	{
		const SamplerState SheetSampler;
#include "print_table.hlsl"
#include "print.hlsl"
		return Result;
	}
}

namespace
{
	constexpr int Cells = TigerDrive::FRuts::Cells, Row = Cells + 1;
	constexpr double Grid = TigerDrive::FRuts::Grid, Pi = 3.14159265358979323846;
	int Bad = 0;

	void Say(const char* Name, bool bOk, const std::string& Text)
	{
		std::printf("%s %s: %s\n", bOk ? "ok  " : "FAIL", Name, Text.c_str());
		Bad += bOk ? 0 : 1;
	}

	std::string Format(const char* Text, double A = 0, double B = 0, double C = 0)
	{
		char To[400];
		std::snprintf(To, sizeof(To), Text, A, B, C);
		return To;
	}

	struct FFlat : TigerDrive::IGround
	{
		int Kind = 1;
		double Height(double, double) override { return 0; }
		int Soil(double, double) override { return Kind; }
	};

	int Down(int A, int B) { return A >= 0 ? A / B : -((B - 1 - A) / B); }
}

int main(int Argc, char** Argv)
{
	if (Argc < 7) { std::fprintf(stderr, "usage: see the top of the file\n"); return 2; }
	TigerDrive::FParams P;
	std::ifstream In(Argv[1]);
	for (std::string Line; std::getline(In, Line);)
	{
		std::istringstream S(Line);
		std::string Name;
		int N = 0;
		S >> Name >> N;
		std::vector<double> V(N);
		for (double& X : V) { S >> X; }
		if (!S || !P.Set(Name.c_str(), V.data(), N)) { std::fprintf(stderr, "bad value: %s\n", Line.c_str()); return 2; }
	}
	Shader::FPicture Sheet, Prints;
	Sheet.Wide = std::atoi(Argv[3]);
	Sheet.High = std::atoi(Argv[4]);
	Sheet.Heights.resize(static_cast<std::size_t>(Sheet.Wide) * Sheet.High);
	std::ifstream Raw(Argv[2], std::ios::binary);
	if (!Raw.read(reinterpret_cast<char*>(Sheet.Heights.data()), static_cast<std::streamsize>(2 * Sheet.Heights.size()))) { std::fprintf(stderr, "no pictures\n"); return 2; }
	FFlat Ground;
	Ground.Kind = std::string(Argv[5]) == "soft" ? 2 : 1;
	const double Seconds = Argc > 7 ? std::atof(Argv[7]) : 9, SteerAt = Argc > 8 ? std::atof(Argv[8]) : 1e9, Near = Argc > 9 ? std::atof(Argv[9]) : 4;

	auto Drive = std::make_unique<TigerDrive::FDrive>();
	if (const char* Error = Drive->Init(P)) { std::fprintf(stderr, "missing: %s\n", Error); return 2; }
	Drive->Place(0.03, 0.02, 0, Ground);
	TigerDrive::FInput Input;
	Input.Throttle = 1;
	auto Shape = std::make_unique<TigerDrive::FTrackShape>();
	// where the pins of the left track lay on the ground, straight ahead
	std::vector<double> Laid;
	double Slowest = 1e9, Most = 0;
	std::vector<double> Trail;                    // x, y, forward x and y of both tracks, in the turn
	for (double T = 0; T < Seconds; T += 1.0 / 60)
	{
		Input.Gear = T < 2.5 ? 1 : 2;
		Input.bShifting = T < 0.8 || (T > 2.5 && T < 3.3);
		Input.Steer = T > SteerAt ? 2 : 0;
		Drive->Step(1.0 / 60, Input, Ground);
		if (T > SteerAt)
		{
			const TigerDrive::FVec A = Drive->Rotation().Rotate({1, 0, 0}), O = Drive->Origin();
			const double L = std::hypot(A.X, A.Y);
			for (const double Y : {P.TrackY, -P.TrackY}) { for (const double V : {O.X - A.Y / L * Y, O.Y + A.X / L * Y, A.X / L, A.Y / L}) { Trail.push_back(V); } }
		}
		if (T < SteerAt && T > 4)
		{
			TigerDrive::FProfile Under;
			Drive->GroundUnder(0, Ground, Under);
			Shape->Update(P, Drive->Wheels[0], Drive->SideAngle[0], &Under);
			for (int K = 0; K < TigerDrive::Links; ++K)
			{
				const double X = Shape->Pins[K][0];
				if (std::fabs(X - P.StationX[7]) < P.Pitch / 2 && Shape->Pins[K][1] < 0.3) { Laid.push_back(Drive->Origin().X + X); }
			}
			const double Slip = 1 - Drive->ForwardSpeed() / (Drive->Side[0] * P.SprocketRadius);
			Slowest = std::min(Slowest, Slip);
			Most = std::max(Most, Slip);
		}
	}
	TigerDrive::FRuts& Ruts = Drive->Ruts;

	// bytes there and back
	double Worst[4] = {};
	for (int K = 0; K < 2000; ++K)
	{
		const double H = 0.0031 * K, U = 0.37 * K, O = -0.44 + 0.88 * (K % 97) / 96, S = -0.25 + 0.9 * (K % 89) / 88;
		unsigned char B[4];
		TigerPrint::Pack(B, H, U, O, S, false, K & 1);
		Worst[0] = std::max(Worst[0], std::fabs(std::remainder(B[0] * 2 * Pi / 256 - H, 2 * Pi)));
		Worst[1] = std::max(Worst[1], std::fabs(std::remainder((B[1] + 0.5) / 256 - U, 1.0)));
		Worst[2] = std::max(Worst[2], std::fabs((B[2] / 255.0 * 2 - 1) * TigerPrint::Widest - O));
		Worst[3] = std::max(Worst[3], std::fabs(((B[3] & 127) - 2) / 125.0 * 0.9 - 0.25 - S));
		if ((B[3] >> 7) != (K & 1) || (B[3] & 127) < 2) { Worst[3] = 1; }
	}
	Say("bytes", Worst[0] < 0.0123 && Worst[1] < 0.002 && Worst[2] < 0.0018 && Worst[3] < 0.0037, Format("heading within %.2f deg, along %.2f mm, across %.2f mm", Worst[0] * 180 / Pi, Worst[1] * 130, Worst[2] * 1000));

	// a pile by itself: what is pushed there lies there, as steep as it may
	{
		auto Alone = std::make_unique<TigerDrive::FRuts>();
		const double C = std::cos(0.4), Sn = std::sin(0.4);
		for (int K = 0; K < 20; ++K) { Alone->Shove(1.3, -0.7, C, Sn, 0.36, 1.0, 1, 0.003, TigerPrint::HeapSlope); }
		double Sum = 0, High = 0;
		for (int I = -60; I < 60; ++I) { for (int J = -60; J < 60; ++J) { const double H = Alone->PointHeap(I, J); Sum += H * Grid * Grid; High = std::max(High, H); } }
		const double Top = std::sqrt(2 * TigerPrint::HeapSlope * 0.06);
		Say("a pile", std::fabs(Sum / 0.06 - 1) < 0.04 && High > 0.6 * Top && High < 1.2 * Top, Format("%.1f l of 60, %.0f mm high, as a wedge %.0f", 1000 * Sum, 1000 * High, 1000 * Top));
	}
	{
		double Sum = 0, High = 0, Inside = 0;
		for (int K = 0; K < Ruts.Num(); ++K)
		{
			for (int I = 0; I < Cells; ++I)
			{
				for (int J = 0; J < Cells; ++J)
				{
					const double H = Ruts.Tile(K).Heap[I][J];
					Sum += H * Grid * Grid;
					High = std::max(High, H);
					Inside += Ruts.Tile(K).Depth[I][J] > 0.002f ? H * Grid * Grid : 0;
				}
			}
		}
		const bool bTurned = SteerAt < Seconds;
		if (bTurned)
		{
			// a turn to the left: which side of its track each heap lies on. The front third slides inwards and the rest outwards (the driving model
			// turns about the third wheel at this speed), so that more lies outside; on the inner side there is what the front has pushed
			double Side[2] = {};
			for (int K = 0; K < Ruts.Num(); ++K)
			{
				for (int I = 0; I < Cells * Cells; ++I)
				{
					const double X = (Ruts.Tile(K).I * Cells + I / Cells) * Grid, Y = (Ruts.Tile(K).J * Cells + I % Cells) * Grid, H = Ruts.Tile(K).Heap[I / Cells][I % Cells];
					double Least = 1.5, Left = 0;
					for (std::size_t N = 0; H > 0 && N < Trail.size(); N += 4)
					{
						const double Dx = X - Trail[N], Dy = Y - Trail[N + 1], D = std::hypot(Dx, Dy);
						if (D < Least) { Least = D; Left = Trail[N + 2] * Dy - Trail[N + 3] * Dx; }
					}
					if (Least < 1.5) { Side[Left > 0 ? 0 : 1] += H * Grid * Grid; }
				}
			}
			Say("piles on both sides of a tight turn", Side[1] > Side[0] && Side[0] > 0.03 * Side[1], Format("%.0f l on the inner side, %.0f l on the outer one, %.1f km/h", 1000 * Side[0], 1000 * Side[1], 3.6 * Drive->ForwardSpeed()));
		}
		Say("soil pushed aside", Inside < 1e-3 + 0.01 * Sum && High < 0.30 && (bTurned ? High > 0.02 : High < 0.01), Format("%.0f l of loose soil, %.0f mm at most, %.2f l in the ruts", 1000 * Sum, 1000 * High, 1000 * Inside));
	}

	// along the ruts the phase of each point against the next one
	if (SteerAt > Seconds)
	{
		double Off = 0, Pin = 0;
		int Count = 0, Without = 0, Pins = 0;
		for (int Sd = 0; Sd < 2; ++Sd)
		{
			const int J = static_cast<int>(std::floor((Sd == 0 ? P.TrackY : -P.TrackY) / Grid + 0.5));
			for (int I = -20; I < static_cast<int>((Drive->Origin().X - 5) / Grid); ++I)
			{
				const unsigned char* A = Ruts.PointPrint(I, J);
				const unsigned char* B = Ruts.PointPrint(I + 1, J);
				if (!A || !B || (A[3] & 127) < 2 || (B[3] & 127) < 2) { ++Without; continue; }
				const double Slip = ((A[3] & 127) + (B[3] & 127) - 4) / 250.0 * 0.9 - 0.25;
				Off = std::max(Off, std::fabs(std::remainder((B[1] - A[1]) / 256.0 - Grid / (0.13 * (1 - Slip)), 1.0)) * 130);
				++Count;
			}
		}
		Say("one print follows the other", Off < 4 && Without == 0 && Count > 40, Format("neighbours along the ruts fit within %.1f mm, %.0f points, %.0f without a print", Off, Count, Without));
		for (const double X : Laid)
		{
			const int I = static_cast<int>(std::floor(X / Grid + 0.5)), J = static_cast<int>(std::floor(P.TrackY / Grid + 0.5));
			const unsigned char* A = Ruts.PointPrint(I, J);
			if (!A || (A[3] & 127) < 2 || X > Drive->Origin().X + P.StationX[7] - 0.2) { continue; }
			const double Period = 0.13 * (1 - (((A[3] & 127) - 2) / 125.0 * 0.9 - 0.25));
			Pin = std::max(Pin, std::fabs(std::remainder((A[1] + 0.5) / 256 + (X - I * Grid) / Period, 1.0)) * 130);
			++Pins;
		}
		Say("prints under the links one sees", Pin < 12 && Pins > 20, Format("ends of the prints within %.1f mm of the pins of the track shape, %.0f pins; slip %.3f at most", Pin, Pins, Most));
	}

	// the ground as the tiles draw it
	int I0 = 1 << 20, I1 = -I0, J0 = I0, J1 = -I0;
	for (int K = 0; K < Ruts.Num(); ++K)
	{
		I0 = std::min(I0, Ruts.Tile(K).I); I1 = std::max(I1, Ruts.Tile(K).I + 1);
		J0 = std::min(J0, Ruts.Tile(K).J); J1 = std::max(J1, Ruts.Tile(K).J + 1);
	}
	const int Nx = (I1 - I0) * Cells + 1, Ny = (J1 - J0) * Cells + 1;
	std::vector<double> High(static_cast<std::size_t>(Nx) * Ny), Pressed(High.size());
	constexpr int Wide = Row + 2 * TigerPrint::Reach;
	std::vector<double> Depth(Wide * Wide), Out(Row * Row);
	std::vector<unsigned char> Code(Wide * Wide), Kind(Wide * Wide, static_cast<unsigned char>(Ground.Kind));
	double Seam = 0, Busy = 0;
	for (int A = I0; A < I1; ++A)
	{
		for (int B = J0; B < J1; ++B)
		{
			for (int I = 0; I < Wide; ++I)
			{
				for (int J = 0; J < Wide; ++J)
				{
					const int X = A * Cells + I - TigerPrint::Reach, Y = B * Cells + J - TigerPrint::Reach;
					const unsigned char* Print = Ruts.PointPrint(X, Y);
					Depth[I * Wide + J] = Ruts.PointDepth(X, Y);
					Code[I * Wide + J] = Print ? Print[3] : static_cast<unsigned char>(0);
				}
			}
			const auto Start = std::chrono::steady_clock::now();
			TigerPrint::Shape(Depth.data(), Code.data(), Kind.data(), Wide, Out.data());
			Busy += std::chrono::duration<double>(std::chrono::steady_clock::now() - Start).count();
			for (int I = 0; I < Row; ++I)
			{
				for (int J = 0; J < Row; ++J)
				{
					const std::size_t At = static_cast<std::size_t>((A - I0) * Cells + I) * Ny + (B - J0) * Cells + J;
					if ((I == 0 && A > I0) || (J == 0 && B > J0)) { Seam = std::max(Seam, std::fabs(High[At] - (Out[I * Row + J] < 0 ? Out[I * Row + J] : Out[I * Row + J] + Ruts.SeenHeap(A * Cells + I, B * Cells + J)))); }
					High[At] = Out[I * Row + J] < 0 ? Out[I * Row + J] : Out[I * Row + J] + Ruts.SeenHeap(A * Cells + I, B * Cells + J);
					Pressed[At] = Ruts.PointDepth(A * Cells + I, B * Cells + J);
				}
			}
		}
	}
	Say("tiles meet", Seam < 1e-12, Format("largest step where two tiles meet %.6f mm; %.2f ms for each", 1000 * Seam, 1000 * Busy / ((I1 - I0) * (J1 - J0))));
	{
		// across the ruts, well behind the vehicle or under it
		const int I = static_cast<int>((Drive->Origin().X - 3) / Grid) - I0 * Cells;
		double Up = 0, Hole = 0, Top = 0, Want = 0, Deep = 0;
		int Two = 0;
		for (int J = 0; J < Ny && I > 0 && I < Nx; ++J)
		{
			const double H = High[static_cast<std::size_t>(I) * Ny + J];
			(H > 0 ? Up : Hole) += std::fabs(H) * Grid;
			Top = std::max(Top, H);
			Deep = std::max(Deep, -H);
			Two += H < 0 ? 1 : 0;
		}
		for (int N = 0; N < TigerPrint::Reach; ++N) { Want += 4 * Grid * TigerPrint::Beside(Ground.Kind, Deep, (N + 1) * Grid); }
		if (SteerAt > Seconds) { Say("soil beside the ruts", std::fabs(Up / Want - 1) < 0.12, Format("%.1f l per metre on four sides, table %.1f, at most %.0f mm high", 1000 * Up, 1000 * Want, 1000 * Top)); }
	}

	// a tile of RT_Prints for each tile, as TigerSoil.cpp writes them
	Prints.Wide = 32 * Row;
	Prints.High = 16 * Row;
	Prints.Bytes.assign(static_cast<std::size_t>(4) * Prints.Wide * Prints.High, 0);
	for (int K = 0; K < Ruts.Num(); ++K)
	{
		for (int I = 0; I < Row; ++I)
		{
			for (int J = 0; J < Row; ++J)
			{
				const unsigned char* Print = Ruts.PointPrint(Ruts.Tile(K).I * Cells + I, Ruts.Tile(K).J * Cells + J);
				unsigned char* To = &Prints.Bytes[4 * (static_cast<std::size_t>((K / 32) * Row + J) * Prints.Wide + (K % 32) * Row + I)];
				for (int N = 0; N < 4; ++N) { To[N] = Print ? Print[N] : static_cast<unsigned char>(0); }
			}
		}
	}
	// 3.4 m along the left rut behind the last wheel, from straight above, light from the front left
	// in a turn: 12 m square with the vehicle at its middle
	const bool bTurn = SteerAt < Seconds;
	const double Mm = bTurn ? 10 : 5, LongX = bTurn ? 12 : 4, LongY = bTurn ? 12 : 6;
	const double From = bTurn ? Drive->Origin().X - 6 : Drive->Origin().X + P.StationX[7] - 4.2, Left = Drive->Origin().Y + (bTurn ? 6 : 3.5);
	const int W = static_cast<int>(LongX * 1000 / Mm), H = static_cast<int>(LongY * 1000 / Mm);
	std::ofstream Pic(Argv[6], std::ios::binary);
	Pic << "P6\n" << W << ' ' << H << "\n255\n";
	for (int V = 0; V < H; ++V)
	{
		for (int U = 0; U < W; ++U)
		{
			const double X = From + U * Mm / 1000, Y = Left - V * Mm / 1000;
			const int A = Down(static_cast<int>(std::floor(X / Grid)), Cells), B = Down(static_cast<int>(std::floor(Y / Grid)), Cells);
			int Tile = -1;
			for (int K = 0; K < Ruts.Num(); ++K) { if (Ruts.Tile(K).I == A && Ruts.Tile(K).J == B) { Tile = K; } }
			auto At = [&](const std::vector<double>& F, double Qx, double Qy)
			{
				const double Gx = Shader::clamp(Qx / Grid - I0 * Cells, 0, Nx - 1.001), Gy = Shader::clamp(Qy / Grid - J0 * Cells, 0, Ny - 1.001);
				const int I = static_cast<int>(Gx), J = static_cast<int>(Gy);
				const std::size_t N = static_cast<std::size_t>(I) * Ny + J;
				return Shader::lerp(Shader::lerp(F[N], F[N + 1], Gy - J), Shader::lerp(F[N + Ny], F[N + Ny + 1], Gy - J), Gx - I);
			};
			const double Sx = (At(High, X + 0.05, Y) - At(High, X - 0.05, Y)) / 0.1, Sy = (At(High, X, Y + 0.05) - At(High, X, Y - 0.05)) / 0.1;
			Shader::float3 Print(0, 0, 1);
			if (Tile >= 0)
			{
				const Shader::float2 Local(X - A * Cells * Grid, Y - B * Cells * Grid), Slot(Tile % 32, Tile / 32);
				Print = Shader::Print(Shader::float3(X, -Y, 0), Local, Slot, Shader::float3(0, 0, 1), Shader::normalize(Shader::float3(-Sx, Sy, 1)), static_cast<float>(Near),
					static_cast<float>(At(Pressed, X, Y)), Ground.Kind == 2 ? 1.f : 0.f, Prints, Sheet);
			}
			const Shader::float3 N = Shader::normalize(Shader::float3(-Sx - Print.x, Sy - Print.y, 1));       // y south, as in the game
			const double Light = std::max(0.0, Shader::dot(N, Shader::normalize(Shader::float3(0.67, -0.47, 0.57)))) * 1.1 + 0.25;
			for (const double C : {168.0, 138.0, 100.0}) { Pic.put(static_cast<char>(static_cast<unsigned char>(Shader::clamp(C * Light * Print.z, 0, 255)))); }
		}
	}
	std::printf("%d checks failed\n", Bad);
	return Bad ? 1 : 0;
}
