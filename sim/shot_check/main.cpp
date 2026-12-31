// Runs the shots of UE/TankSim/Source/TankSim/Shots without Unreal, by commands from the standard input; check.py asks the questions.
//   shot_check <shots.txt>
//   set <name> <values>                         another value
//   fly <shell> <elevation deg>                 -> range, drift to the right, time, top, angle of fall deg, speed; air without wind
//   ground <shell> <soil> <speed> <angle deg>   -> what the way through flat ground gives
//   burst <kg TNT> <depth m> <soil>
//   throw <shell> <soil> <speed> <angle deg> <count>   -> the pieces, how high and how far they fly
//   gas                                         -> what comes out of the muzzle: time, momentum, heat, the three puffs
//   dust <joule> <distance> <soil>              -> kg/m2 that the wave raises
//   puff <shell> <soil> <speed> <angle deg> <count> <seconds>   -> the dust and gas of an impact after that time
//   jet <seconds of fire> <seconds> <wind 0/1> <file or ->   -> smoke of a burst of the machine gun after that time, from the side
//   strike <shell> <soil> <speed> <angle deg> <seconds> <cell> <file or ->   -> the same for the cloud of an impact
//   card <0 muzzle, 1 impact> <seconds> <cell> <file or -> [same]   -> the same cloud by FCloud (cpu) and by the passes of the graphics card (gpu)
//   nonsense                                    -> how many sets of impossible sums from the graphics card have an effect
//   stream <seconds of fire> <seconds> <cell> <file or ->   -> the smoke of the machine gun in the grid of the graphics card, still air
//   cloud <soil> <height of the bore> <seconds> <cell> <file or ->   -> a line each tenth of a second or so; pictures into <file>_<n>.ppm

#include "Cloud.h"
#include "gpu.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

using namespace Shot;

static bool Read(FParams& P, std::istream& In)
{
	std::string Name;
	if (!(In >> Name)) { return true; }
	std::vector<double> V;
	for (double X; In >> X;) { V.push_back(X); }
	return P.Set(Name.c_str(), V.data(), static_cast<int>(V.size()));
}

static void Print(const FHit& H)
{
	std::printf("leaves %d speed %.2f angle %.2f deepest %.3f time %.4f spent %.4g bursts %d burst_in %.4f thrown %.4g joule %.4g drift %.2f length %.3f radius %.3f depth %.3f volume %.4g\n",
		H.bLeaves, H.Speed.Size(), std::atan2(H.Speed.Z, H.Speed.X) * 180 / Pi, H.Deepest, H.Time, H.Spent, H.bBursts, H.BurstIn, H.Thrown,
		H.ThrownJoule, H.Drift.Size(), H.Crater.Length, H.Crater.Radius, H.Crater.Depth, H.Crater.Volume);
}

static void TwoCores(int Number, const std::function<void(int)>& Body)
{
	std::atomic<int> Next{0};
	auto Work = [&] { for (int K; (K = Next++) < Number;) { Body(K); } };
	std::vector<std::thread> Q;
	for (unsigned K = 1; K < std::min(std::max(std::thread::hardware_concurrency(), 1u), 2u); ++K) { Q.emplace_back(Work); }
	Work();
	for (std::thread& T : Q) { T.join(); }
}

/** The tank as boxes; the muzzle is at 0, 0. */
static std::vector<FBox> TankBoxes()
{
	auto Box = [](double X0, double X1, double Y, double Z0, double Z1)
	{
		return FBox{{(X0 + X1) / 2 - 3.368, 0, (Z0 + Z1) / 2}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {(X1 - X0) / 2, Y, (Z1 - Z0) / 2}};
	};
	return {Box(-4.96, 0.36, 1.57, 0.9, 1.8), Box(-4.96, 1.167, 0.96, 0.47, 1.38), Box(-3.1, -0.75, 1.1, 1.8, 2.625), Box(-0.75, 3.3, 0.1, 2.1, 2.29),
		Box(-4.6, 0.9, 1.68, 0, 0.9)};
}

/** What the eye sees from there, by marching through the cubes; as the material in Unreal does. */
struct FView
{
	const std::vector<FCloud::FLook>& Picture;
	FVec Low;
	double Side;
	int Fine = 1;                                // cubes along one of FCloud
	FVec Filled[2] = {{0, 0, 0}, {FCloud::Nx, FCloud::Ny, FCloud::Nz}};
	int Nx = FCloud::Nx * Fine, Ny = FCloud::Ny * Fine, Nz = FCloud::Nz * Fine;
	const std::vector<FCloud::FLook>& Look() const { return Picture; }
	FVec Corner() const { return Low; }
	double Cell() const { return Side; }
};

/** As cad/ue/shot_light.hlsl, for a clear day; 1 is about the white of the picture. */
static FVec Shining(double Smoke, double Dust, double Arrives, double Cos, double High)
{
	const double Sun[3] = {2.6, 2.4, 2.1}, Sky[3] = {0.22, 0.28, 0.38}, Loose[3] = {0.955, 0.90, 0.80}, Earth[3] = {0.30, 0.25, 0.17};
	double Out[3];
	for (int C = 0; C < 3; ++C)
	{
		const double Own = (0.9 * Smoke + Loose[C] * Dust) / (Smoke + Dust);
		double Deep = -std::log(std::max(Arrives, 1e-6)), G = 0.55, Part = Own, Sum = 0;
		for (int K = 0; K < 5; ++K)
		{
			Sum += Part * (1 - G * G) / std::pow(1 + G * G - 2 * G * Cos, 1.5) / 12.566 * std::exp(-Deep);
			Part *= 0.8 * Own;
			Deep *= 0.4;
			G *= 0.4;
		}
		const double Ground = Earth[C] * (Sun[C] * High / 3.1416 + Sky[C]), Lost = Own / (1 + 3 * (1 - Own));
		Out[C] = Sum * Sun[C] + 0.5 * (Sky[C] + Ground) * Lost * (0.35 + 0.65 * std::pow(std::max(Arrives, 1e-6), 0.25));
	}
	return {Out[0], Out[1], Out[2]};
}

/** Of the pictures. */
static FVec Eye(-6, 17, 2.6), LookTo(0.5, 0, 2.2), SunWay = FVec(-0.35, 0.55, 0.62).Unit();
static double Zoom = 1;

static void Draw(const FView& C, const std::vector<FBox>& Tank, const std::string& Name)
{
	constexpr int W = 480, H = 270;
	const FVec Sun = SunWay;
	const FVec Ahead = (LookTo - Eye).Unit(), Side = Ahead.Cross(FVec(0, 0, 1)).Unit(), Up = Side.Cross(Ahead);
	std::vector<unsigned char> Image(W * H * 3);
	const auto& Look = C.Look();
	TwoCores(H, [&](int Row)
	{
		for (int Col = 0; Col < W; ++Col)
		{
			const FVec D = (Ahead + Side * ((Col - W / 2) / (360.0 * Zoom)) + Up * ((H / 2 - Row) / (360.0 * Zoom))).Unit();
			double Far = D.Z < 0 ? -Eye.Z / D.Z : 1e3;
			FVec Behind = D.Z < 0 ? FVec(0.40, 0.33, 0.22) : FVec(0.42, 0.55, 0.75) + FVec(0.3, 0.25, 0.15) * (1 - D.Z);
			for (const FBox& B : Tank)
			{
				double T0 = 0, T1 = 1e3;
				const double O[3] = {Eye.X - B.Middle.X, Eye.Y - B.Middle.Y, Eye.Z - B.Middle.Z}, Dd[3] = {D.X, D.Y, D.Z}, Hh[3] = {B.Half.X, B.Half.Y, B.Half.Z};
				for (int A = 0; A < 3; ++A)
				{
					const double Q0 = (-Hh[A] - O[A]) / Dd[A], Q1 = (Hh[A] - O[A]) / Dd[A];
					T0 = std::max(T0, std::min(Q0, Q1));
					T1 = std::min(T1, std::max(Q0, Q1));
				}
				if (T0 < T1 && T0 < Far) { Far = T0; Behind = FVec(0.20, 0.17, 0.11); }
			}
			if (Far < 200) { Behind = Behind * (0.35 + 0.65 * SunThrough(Look, C.Corner(), C.Cell() * C.Fine, C.Filled[0], C.Filled[1], Eye + D * Far, Sun)); }
			FVec Sum;
			double Rest = 1;
			for (double T = 0.25 * C.Cell(); T < std::min(Far, 80.0) && Rest > 0.01; T += 0.25 * C.Cell())
			{
				const FVec X = (Eye + D * T - C.Corner()) * (1 / C.Cell()) - FVec(0.5, 0.5, 0.5);
				if (X.X < 0 || X.Y < 0 || X.Z < 0 || X.X >= C.Nx - 1 || X.Y >= C.Ny - 1 || X.Z >= C.Nz - 1) { continue; }
				const int I = static_cast<int>(X.X), J = static_cast<int>(X.Y), K = static_cast<int>(X.Z);
				double S = 0, U = 0, L = 0;
				for (int A = 0; A < 8; ++A)
				{
					const int Di = A & 1, Dj = A >> 1 & 1, Dk = A >> 2;
					const double G = (Di ? X.X - I : 1 - X.X + I) * (Dj ? X.Y - J : 1 - X.Y + J) * (Dk ? X.Z - K : 1 - X.Z + K);
					const auto& Q = Look[static_cast<size_t>(I + Di + C.Nx * (J + Dj + C.Ny * (K + Dk)))];
					S += G * Q.Smoke;
					U += G * Q.Dust;
					L += G * Q.Sun;
				}
				const double E = S + U;
				if (E < 1e-5) { continue; }
				const double Out = 1 - std::exp(-E * 0.25 * C.Cell());
				Sum = Sum + Shining(S, U, L, D.Dot(Sun), Sun.Z) * (Rest * Out);
				Rest *= 1 - Out;
			}
			const FVec Colour = Sum + Behind * Rest;
			const double Q[3] = {Colour.X, Colour.Y, Colour.Z};
			for (int A = 0; A < 3; ++A) { Image[static_cast<size_t>((Row * W + Col) * 3 + A)] = static_cast<unsigned char>(255 * std::pow(std::min(std::max(Q[A], 0.0), 1.0), 1 / 2.2)); }
		}
	});
	std::ofstream Out(Name, std::ios::binary);
	Out << "P6\n" << W << " " << H << "\n255\n";
	Out.write(reinterpret_cast<const char*>(Image.data()), static_cast<std::streamsize>(Image.size()));
}

/** Lets the cloud go on, a line for each while, and draws it. */
static void Watch(FCloud& C, const std::vector<FBox>& Tank, double Seconds, const std::string& Name)
{
	int Shot = 0;
	for (double T = 0; T < Seconds && !C.Over();)
	{
		const double Go = T < 0.5 ? 0.1 : T < 2 ? 0.25 : 1.0;
		const auto T0 = std::chrono::steady_clock::now();
		const double Was = C.Time();
		int Steps = 0;
		while (C.Time() < Was + Go - 1e-6 && !C.Over()) { C.Run(Was + Go - C.Time(), 1, TwoCores); ++Steps; }
		const auto T1 = std::chrono::steady_clock::now();
		C.Shine(SunWay);
		const auto T2 = std::chrono::steady_clock::now();
		T = C.Time();
		double Deep = 0, Top = 0;
		for (int K = 0; K < FCloud::Nz; ++K)
		{
			for (int J = 0; J < FCloud::Ny; ++J)
			{
				double Sum = 0;
				for (int I = 0; I < FCloud::Nx; ++I)
				{
					const FCloud::FLook& L = C.Look()[static_cast<size_t>(I + FCloud::Nx * (J + FCloud::Ny * K))];
					Sum += (L.Smoke + L.Dust) * C.Cell();
				}
				Deep = std::max(Deep, Sum);
				if (Sum > 0.1) { Top = C.Corner().Z + (K + 1) * C.Cell(); }
			}
		}
		std::printf("time %.2f cell %.3f smoke %.4f dust %.3f fastest %.2f leak %.4g deep %.2f top %.2f steps %d ms %.1f light_ms %.1f\n", T, C.Cell(), C.SmokeMass(), C.DustMass(),
			C.Fastest(), C.Leak, Deep, Top, Steps, std::chrono::duration<double, std::milli>(T1 - T0).count() / std::max(Steps, 1), std::chrono::duration<double, std::milli>(T2 - T1).count());
		std::fflush(stdout);
		if (Name != "-") { Draw({C.Look(), C.Corner(), C.Cell()}, Tank, Name + "_" + std::to_string(Shot++) + ".ppm"); }
	}
}

/** What a shot of the main gun over flat ground, or the high explosive shell in it, starts with. */
static FCloud Scene(const FParams& P, bool bImpact, double Cell, std::vector<FBox>& Tank)
{
	FGroundPatch Land;
	Land.Nx = Land.Ny = 81;
	Land.Grid = 2;
	Land.X0 = Land.Y0 = -80;
	Land.Height.assign(81 * 81, 0.f);
	Land.Kind.assign(81 * 81, static_cast<unsigned char>(Field));
	FCloud C;
	if (!bImpact)
	{
		Tank = TankBoxes();
		const FMuzzleGas M = Discharge(P, {0, 0, 2.2}, {1, 0, 0}, {0, 1, 0}, 40);
		C.Boxes(Tank);
		const std::vector<FPuff> Gas(M.Puff, M.Puff + 3);
		FVec Middle;
		FCloud::Room(P, Land, Gas, Middle, Cell);
		C.Begin(P, Land, Middle, Cell, 5);
		C.AddBlast({0, 0, 2.2}, M.Blast);
		for (const FPuff& Q : Gas) { C.Add(Q); }
		return C;
	}
	Tank.clear();
	FFlight F;
	F.Kind = 1;
	F.Speed = FVec(-0.95, 0, -0.31).Unit() * 500;
	F.Place = {3, 0, 0};
	const FHit H = Enter(P, F, {0, 0, 1}, Field);
	FDice Dice(3);
	std::vector<FPuff> Q;
	Splash(P, H, H.bBursts ? P.Shell[F.Kind].Charge : 0, {0, 0, 1}, Field, 144, Dice, Q);
	Settle(P, Q, 40, 0);
	FVec Middle;
	FCloud::Room(P, Land, Q, Middle, Cell);
	C.Begin(P, Land, Middle, Cell, 5);
	if (H.bBursts) { C.AddBlast(H.Place, P.Shell[F.Kind].Charge * 4.184e6); }
	for (const FPuff& A : Q) { C.Add(A); }
	return C;
}

static void Measure(const char* Who, double Time, const FView& V, double Smoke, double Dust, double Fastest)
{
	// by the light it takes: how much (m2), its middle, how wide, how high, how much sun arrives in it
	double All = 0, X = 0, Y = 0, Z = 0, X2 = 0, Y2 = 0, Z2 = 0, Sun = 0, Hot = 0, Deep = 0, Top = 0, Out = 0;
	for (int K = 0; K < V.Nz; ++K)
	{
		for (int J = 0; J < V.Ny; ++J)
		{
			double Row = 0;
			for (int I = 0; I < V.Nx; ++I)
			{
				const FCloud::FLook& L = V.Picture[static_cast<size_t>(I + V.Nx * (J + V.Ny * K))];
				const double W = L.Smoke + L.Dust, Px = V.Low.X + (I + 0.5) * V.Side, Py = V.Low.Y + (J + 0.5) * V.Side, Pz = V.Low.Z + (K + 0.5) * V.Side;
				Row += W * V.Side;
				All += W;
				X += W * Px;
				Y += W * Py;
				Z += W * Pz;
				X2 += W * Px * Px;
				Y2 += W * Py * Py;
				Z2 += W * Pz * Pz;
				Sun += W * L.Sun;
				Hot = std::max(Hot, static_cast<double>(L.Hot));
				if (I == 0 || J == 0 || K == V.Nz - 1 || I == V.Nx - 1 || J == V.Ny - 1) { Out = std::max(Out, W * V.Side); }
			}
			Deep = std::max(Deep, Row);
			if (Row > 0.1) { Top = V.Low.Z + (K + 1) * V.Side; }
		}
	}
	const double M = std::max(All, 1e-12);
	std::printf("%s time %.3f cell %.3f smoke %.4f dust %.3f fastest %.2f takes %.4g x %.3f y %.3f z %.3f wide %.3f deep %.3f high %.3f top %.2f thick %.3f sun %.4f hot %.2f border %.4f\n", Who, Time, V.Side,
		Smoke, Dust, Fastest, All * V.Side * V.Side * V.Side, X / M, Y / M, Z / M, std::sqrt(std::max(X2 / M - X * X / M / M, 0.0)), std::sqrt(std::max(Y2 / M - Y * Y / M / M, 0.0)),
		std::sqrt(std::max(Z2 / M - Z * Z / M / M, 0.0)), Top, Deep, Sun / M, Hot, Out);
}

/** The same start for both; the sums of the card come three frames late, as in the game. Same: also the same steps, and the sums at once. */
static void Compare(const FParams& P, bool bImpact, double Seconds, double Cell, const std::string& Name, bool bSame, bool bFine)
{
	std::vector<FBox> Tank;
	FCloud C = Scene(P, bImpact, Cell, Tank);
	const FVec Sun = SunWay;
	std::printf("begin cell %.3f corner %.2f %.2f %.2f smoke %.4f dust %.3f\n", C.Cell(), C.Corner().X, C.Corner().Y, C.Corner().Z, C.SmokeMass(), C.DustMass());
	FCloudPlan Plan;
	FCloudStart Start;
	if (bSame) { Plan.Margin = 4; }              // as FCloud, which knows at once
	Plan.bFine = bFine && !bSame;
	constexpr int Fine = FCloudPlan::Finer;
	Plan.Boxes(Tank);
	Plan.Begin(C, Start);
	FFakeCard Card;
	Card.Begin(Start);
	// as the game does: a picture first, without a step; then the sums hold nothing yet and must not be read
	std::vector<FCloudPass> First;
	Plan.Run(0, 0, Sun, First);
	Card.Run(First);
	if (Plan.Mark() != 0 || Plan.Hear(Card.Sums(), 1)) { std::printf("outside\n"); }
	struct FLate { int Mark; std::vector<float> Numbers; };
	std::vector<FLate> Mail;
	int Shot = 0, Missed = 0;
	double Next = std::min(0.1, Seconds);
	for (double T = 0; T < Seconds - 1e-6;)
	{
		// as long as a step or two, but not less than a frame
		const double Go = bSame ? 0.004 : std::min(std::max(1.0 / 60, std::min(4 * Plan.Cell() / std::max(Plan.Fastest, 0.1), T < 5 ? 0.05 : 0.1)), Next - T);
		std::vector<FCloudPass> Passes;
		Plan.Run(Go, 100, Sun, Passes);
		Card.Run(Passes);
		if (Plan.Mark() > 0) { Mail.push_back({Plan.Mark(), std::vector<float>(Card.Sums(), Card.Sums() + 16)}); }
		if (Mail.size() > (bSame ? 0u : 3u))
		{
			Plan.Hear(Mail.front().Numbers.data(), Mail.front().Mark);
			Mail.erase(Mail.begin());
		}
		T += Go;
		if (bSame) { C.Run(Go, 1, TwoCores); }
		FVec Low, High;
		Plan.Reach(Low, High);
		const auto Look = Card.Picture();
		for (int N = 0; N < static_cast<int>(Look.size()); ++N)
		{
			const int I = N % (Fine * FCloud::Nx) / Fine, J = N / (Fine * FCloud::Nx) % (Fine * FCloud::Ny) / Fine, K = N / (Fine * Fine * FCloud::Nx * FCloud::Ny) / Fine;
			const bool bIn = I >= Low.X && J >= Low.Y && K >= Low.Z && I < High.X && J < High.Y && K < High.Z;
			const FCloud::FLook& L = Look[static_cast<size_t>(N)];
			if (!bIn && (L.Smoke + L.Dust) * Plan.Cell() > 0.004) { ++Missed; }
		}
		if (T > Next - 1e-6)
		{
			while (!bSame && C.Time() < T - 1e-6 && !C.Over()) { C.Run(T - C.Time(), 1, TwoCores); }
			C.Shine(Sun);
			Measure("cpu", C.Time(), {C.Look(), C.Corner(), C.Cell()}, C.SmokeMass(), C.DustMass(), C.Fastest());
			const auto Rough = Card.Rough();
			if (bSame) { Measure("gpu", Plan.Time(), {Rough, Plan.Corner(), Plan.Cell()}, Plan.SmokeMass, Plan.DustMass, Plan.Fastest); }
			else { Measure("gpu", Plan.Time(), {Look, Plan.Corner(), Plan.Cell() / Fine, Fine, {Low, High}}, Plan.SmokeMass, Plan.DustMass, Plan.Fastest); }
			std::printf("steps %d %d passes %d missed %d over %d %d\n", C.Steps(), Plan.Steps(), static_cast<int>(Passes.size()), Missed, C.Over(), Plan.Over());
			std::fflush(stdout);
			if (Name != "-")
			{
				Draw({C.Look(), C.Corner(), C.Cell()}, Tank, Name + "_cpu_" + std::to_string(Shot) + ".ppm");
				Draw({Look, Plan.Corner(), Plan.Cell() / Fine, Fine, {Low, High}}, Tank, Name + "_gpu_" + std::to_string(Shot++) + ".ppm");
			}
			Next = Next < 0.35 ? Next + 0.2 : Next < 0.75 ? 1 : Next < 1.5 ? 2 : Next + 2;
			Next = std::min(Next, Seconds);
			if (C.Over() && Plan.Over()) { break; }
		}
	}
	std::printf("end\n");
}

/** The machine gun gives a cloud puff by puff, as in the game. */
static void Stream(FParams P, double Fires, double Seconds, double Cell, const std::string& Name, bool bFine)
{
	constexpr int Fine = FCloudPlan::Finer;
	P.Wind[0] = P.Wind[1] = 0;
	const FVec Tip(0, 0, 2.27), Bore(1, 0, 0), Sun = SunWay;
	FDice Dice(3);
	FPuff Gas[MachineParts];
	MachinePuffs(P, Tip, Bore, Dice, Gas);
	std::vector<FPuff> Room(Gas, Gas + MachineParts);
	Room.push_back(Gas[0]);
	Room.back().Place = Tip + Bore * JetAhead;
	Room.back().Speed = FVec();
	Room.back().Radius = JetWide;
	double Given = 0, Side = Cell;
	FVec Middle;
	FCloud C;
	FCloud::Room(P, FGroundPatch(), Room, Middle, Side);
	C.Begin(P, FGroundPatch(), Middle, Side, 5);
	auto Count = [&] { for (const FPuff& A : Gas) { Given += A.Speed.X * A.Air; } };
	Count();
	FCloudPlan Plan;
	FCloudStart Start;
	Plan.bFine = bFine;
	Plan.Begin(C, Start);
	Plan.Give(Gas, MachineParts);
	FFakeCard Card;
	Card.Begin(Start);
	// as the game does: a picture first, without a step; then the sums hold nothing yet and must not be read
	std::vector<FCloudPass> First;
	Plan.Run(0, 0, Sun, First);
	Card.Run(First);
	if (Plan.Mark() != 0 || Plan.Hear(Card.Sums(), 1)) { std::printf("outside\n"); }
	struct FLate { int Mark; std::vector<float> Numbers; };
	std::vector<FLate> Mail;
	double Next = 1 / P.MgRate, Say = 0.5;
	int Shots = 1, Picture = 0, Missed = 0;
	for (double T = 0; T < Seconds - 1e-6 && !Plan.Over();)
	{
		for (; Next <= T && Next < Fires; Next += 1 / P.MgRate)
		{
			if (!Plan.Holds(Tip + Bore, 6)) { std::printf("outside\n"); }
			MachinePuffs(P, Tip, Bore, Dice, Gas);
			Plan.Give(Gas, MachineParts);
			Count();
			++Shots;
		}
		std::vector<FCloudPass> Passes;
		T += Plan.Run(T < 0.3 ? 0.017 : 0.05, 4, Sun, Passes);
		Card.Run(Passes);
		if (Plan.Mark() > 0) { Mail.push_back({Plan.Mark(), std::vector<float>(Card.Sums(), Card.Sums() + 16)}); }
		if (Mail.size() > 3)
		{
			Plan.Hear(Mail.front().Numbers.data(), Mail.front().Mark);
			Mail.erase(Mail.begin());
		}
		const auto Look = Card.Picture();
		FVec Low, High;
		Plan.Reach(Low, High);
		for (int N = 0; N < static_cast<int>(Look.size()); ++N)
		{
			const int I = N % (Fine * FCloud::Nx) / Fine, J = N / (Fine * FCloud::Nx) % (Fine * FCloud::Ny) / Fine, K = N / (Fine * Fine * FCloud::Nx * FCloud::Ny) / Fine;
			const bool bIn = I >= Low.X && J >= Low.Y && K >= Low.Z && I < High.X && J < High.Y && K < High.Z;
			const FCloud::FLook& L = Look[static_cast<size_t>(N)];
			Missed += !bIn && (L.Smoke + L.Dust) * Plan.Cell() > 0.004;
		}
		if (T > Say - 1e-6)
		{
			Say += 0.5;
			double Shade = 0;                    // light that does not come down to the ground, m2 across the sun
			for (double X = -20; X < 20; X += 0.1)
			{
				for (double Y = -20; Y < 20; Y += 0.1) { Shade += 0.01 * Sun.Z * (1 - SunThrough(Look, Plan.Corner(), Plan.Cell(), Low, High, {X, Y, 0}, Sun)); }
			}
			std::printf("shade %.4g shots %d steps %d missed %d given %.4g smoke_given %.4g speed_5m %.3f ", Shade, Shots, Plan.Steps(), Missed, Given, Shots * P.MgCharge * P.MgSmoke, Card.Along(Tip + Bore * 5, Plan.Corner(), Plan.Cell()));
			std::fflush(stdout);
			Measure("card", Plan.Time(), {Look, Plan.Corner(), Plan.Cell() / Fine, Fine, {Low, High}}, Plan.SmokeMass, Plan.DustMass, Plan.Fastest);
			if (Name != "-") { Draw({Look, Plan.Corner(), Plan.Cell() / Fine, Fine, {Low, High}}, TankBoxes(), Name + "_" + std::to_string(Picture++) + ".ppm"); }
		}
	}
	std::printf("end\n");
}

/** Sums that can not be true, for a cloud that has gone on a little: none may change the plan or the box that is drawn. Gives how many did. */
static int Nonsense(const FParams& P)
{
	std::vector<FBox> Tank;
	const FCloud C = Scene(P, true, 0.16, Tank);
	const FVec Sun = SunWay;
	FCloudPlan Plan;
	FCloudStart Start;
	Plan.Begin(C, Start);
	FFakeCard Card;
	Card.Begin(Start);
	std::vector<FCloudPass> Passes;
	Plan.Run(0.05, 2, Sun, Passes);
	Card.Run(Passes);
	const std::vector<float> True(Card.Sums(), Card.Sums() + 16);
	FVec Low, High, Low1, High1;
	Plan.Reach(Low, High);
	const double Fast = Plan.Fastest;
	int Bad = 0;
	for (const float X : {std::nanf(""), -std::nanf(""), INFINITY, -INFINITY, 1e30f, -1e30f, -5.f})
	{
		for (int N = 0; N < 16; ++N)
		{
			if ((N == 2 || N == 3) && std::isfinite(X)) { continue; }         // masses before the correction: nobody uses them
			std::vector<float> Wrong = True;
			Wrong[static_cast<size_t>(N)] = X;
			FCloudPlan Other = Plan;
			const bool bTaken = Other.Hear(Wrong.data(), Plan.Mark());
			Other.Reach(Low1, High1);
			Bad += bTaken || Other.Fastest != Fast || !((Low1 - Low).Size() + (High1 - High).Size() == 0);
		}
	}
	return Bad + !Plan.Hear(True.data(), Plan.Mark());
}

int main(int Count, char** Words)
{
	FParams P;
	std::ifstream File(Count > 1 ? Words[1] : "");
	for (std::string Line; std::getline(File, Line);)
	{
		std::istringstream In(Line);
		if (!Read(P, In)) { std::fprintf(stderr, "not understood: %s\n", Line.c_str()); return 1; }
	}
	if (const char* Name = P.Missing()) { std::fprintf(stderr, "missing: %s\n", Name); return 1; }
	for (std::string Line; std::getline(std::cin, Line);)
	{
		std::istringstream In(Line);
		std::string Word;
		In >> Word;
		if (Word == "set")
		{
			if (!Read(P, In)) { std::printf("not understood\n"); }
		}
		else if (Word == "fly")
		{
			FFlight F;
			double Up = 0, Top = 0;
			In >> F.Kind >> Up;
			F.Muzzle = P.Shell[F.Kind].Speed;
			F.Speed = FVec(std::cos(Up * Pi / 180), 0, std::sin(Up * Pi / 180)) * F.Muzzle;
			FFlight Was = F;
			const double Dt = 1.0 / 60;                      // as the game does
			while (F.Time < 200 && (F.Place.Z > 0 || F.Speed.Z > 0 || F.Time == 0))
			{
				Was = F;
				F.Step(P, Dt, 0);
				Top = std::max(Top, F.Place.Z);
			}
			const double A = Was.Place.Z / (Was.Place.Z - F.Place.Z);
			const FVec X = Was.Place + (F.Place - Was.Place) * A, V = Was.Speed + (F.Speed - Was.Speed) * A;
			std::printf("%.2f %.3f %.4f %.2f %.4f %.2f\n", X.X, -X.Y, Was.Time + A * Dt, Top, std::atan2(-V.Z, V.X) * 180 / Pi, V.Size());
		}
		else if (Word == "ground" || Word == "throw")
		{
			FFlight F;
			int Soil = 0, Number = 0;
			double Speed = 0, Angle = 0;
			In >> F.Kind >> Soil >> Speed >> Angle >> Number;
			F.Speed = FVec(std::cos(Angle * Pi / 180), 0, -std::sin(Angle * Pi / 180)) * Speed;
			const FHit H = Enter(P, F, {0, 0, 1}, Soil);
			if (Word == "ground") { Print(H); continue; }
			FDice Dice(7);
			std::vector<FPiece> Q;
			Throw(P, H, {0, 0, 1}, Soil, Number, 0.001, 1, Dice, Q);
			double Joule = 0, Fastest = 0, High = 0, Far = 0;
			for (FPiece& A : Q)
			{
				Joule += 0.5 * A.Mass * A.Speed.Dot(A.Speed);
				Fastest = std::max(Fastest, A.Speed.Size());
				for (int K = 0; K < 2000 && A.Place.Z >= 0; ++K)
				{
					Fly(P, A, {}, 0.01);
					High = std::max(High, A.Place.Z);
				}
				Far = std::max(Far, std::hypot(A.Place.X, A.Place.Y));
			}
			std::printf("pieces %d joule %.4g fastest %.2f high %.2f far %.2f\n", static_cast<int>(Q.size()), Joule, Fastest, High, Far);
		}
		else if (Word == "burst")
		{
			double Charge = 0, Depth = 0;
			int Soil = 0;
			In >> Charge >> Depth >> Soil;
			Print(Burst(P, Charge, {0, 0, -Depth}, {0, 0, 1}, Depth, Soil));
		}
		else if (Word == "gas")
		{
			const FMuzzleGas M = Discharge(P, {0, 0, 2.2}, {1, 0, 0}, {0, 1, 0}, 40);
			std::printf("time %.4f momentum %.1f heat %.4g blast %.4g empty %.4f\n", M.Time, M.Momentum, M.Heat, M.Blast, M.Empty);
			for (const FPuff& Q : M.Puff)
			{
				std::printf("  at %.2f %.2f %.2f speed %.2f %.2f %.2f radius %.3f air %.3f heat %.4g smoke %.4f\n", Q.Place.X, Q.Place.Y, Q.Place.Z, Q.Speed.X, Q.Speed.Y, Q.Speed.Z, Q.Radius, Q.Air, Q.Heat, Q.Smoke);
			}
		}
		else if (Word == "dust")
		{
			double Joule = 0, Distance = 0;
			int Soil = 0;
			In >> Joule >> Distance >> Soil;
			std::printf("%.6g\n", BlastDust(P, Joule, Distance, Soil));
		}
		else if (Word == "puff")
		{
			FFlight F;
			int Soil = 0, Number = 0;
			double Speed = 0, Angle = 0, Seconds = 0;
			In >> F.Kind >> Soil >> Speed >> Angle >> Number >> Seconds;
			F.Speed = FVec(std::cos(Angle * Pi / 180), 0, -std::sin(Angle * Pi / 180)) * Speed;
			FHit H = Enter(P, F, {0, 0, 1}, Soil);
			if (P.Shell[F.Kind].Charge > 0 && H.bBursts) { const double D = H.Deepest; H = Burst(P, P.Shell[F.Kind].Charge, H.Place, {0, 0, 1}, D, Soil); }
			FDice Dice(3);
			std::vector<FPuff> Q;
			Splash(P, H, P.Shell[F.Kind].Charge, {0, 0, 1}, Soil, Number, Dice, Q);
			double Fast = 0, Dust = 0, Smoke = 0, Top = 0, Wide = 0;
			for (FPuff& A : Q)
			{
				Fast = std::max(Fast, A.Speed.Size());
				Dust += A.Dust;
				Smoke += A.Smoke;
				for (double T = 0; T < Seconds; T += 0.01) { A.Step(P, 0.01, 0); }
				Top = std::max(Top, A.Place.Z + A.Radius);
				Wide = std::max(Wide, A.Radius);
			}
			std::printf("dust %.4g smoke %.4g fastest %.2f top %.2f radius %.2f\n", Dust, Smoke, Fast, Top, Wide);
		}
		else if (Word == "jet")
		{
			// a burst of the machine gun in still or moving air: the air that all shots together push, and how much light the smoke takes from the side
			double Fires = 0, Seconds = 0, Windy = 0;
			std::string Name = "-";
			In >> Fires >> Seconds >> Windy >> Name;
			FParams Air = P;
			if (Windy == 0) { Air.Wind[0] = Air.Wind[1] = 0; }
			FDice Dice(3);
			std::vector<FPuff> Q;
			std::vector<double> Grounds;
			double Next = 0, Given = 0, Smoke = 0;
			for (double T = 0; T < Seconds; T += 1.0 / 60)
			{
				for (; Next <= T && Next < Fires; Next += 1 / P.MgRate)
				{
					FPuff Gas[MachineParts];
					MachinePuffs(Air, {0, 0, 2.27}, {1, 0, 0}, Dice, Gas);
					for (const FPuff& A : Gas)
					{
						Q.push_back(A);
						Grounds.push_back(0);
						Given += A.Speed.X * A.Air;
					}
				}
				Together(Air, Q.data(), Grounds.data(), static_cast<int>(Q.size()), 1.0 / 60, Dice);
			}
			if (Name != "-")
			{
				// from the side, 2 cm to a point
				std::ofstream Picture(Name, std::ios::binary);
				Picture << "P5\n800 300\n255\n";
				for (int Row = 0; Row < 300; ++Row)
				{
					for (int Col = 0; Col < 800; ++Col)
					{
						const double X = Col * 0.02 - 0.5, Z = 5.5 - Row * 0.02;
						double Sum = 0;
						for (const FPuff& A : Q)
						{
							const double G = 0.5 * A.Radius, D2 = (A.Place.X - X) * (A.Place.X - X) + (A.Place.Z - Z) * (A.Place.Z - Z);
							Sum += P.SmokeOptics * A.Smoke / (2 * Pi * G * G) * std::exp(-D2 / (2 * G * G));
						}
						Picture.put(static_cast<char>(60 + 195 * (1 - std::exp(-Sum))));
					}
				}
			}
			double Has = 0, Fast = 0, Weight = 0, Thick = 0, Far = 0;
			for (const FPuff& A : Q)
			{
				Has += A.Speed.X * A.Air;
				Smoke += A.Smoke;
				Far = std::max(Far, A.Place.X);
				if (std::fabs(A.Place.X - 5) < 1) { Fast += A.Speed.X; Weight += 1; }
			}
			for (double X = 0; X < 30; X += 0.1)
			{
				for (double Z = 0; Z < 8; Z += 0.1)
				{
					double Sum = 0;
					for (const FPuff& A : Q)
					{
						const double G = 0.5 * A.Radius, D2 = (A.Place.X - X) * (A.Place.X - X) + (A.Place.Z - Z) * (A.Place.Z - Z);
						Sum += P.SmokeOptics * A.Smoke / (2 * Pi * G * G) * std::exp(-D2 / (2 * G * G));
					}
					Thick = std::max(Thick, Sum);
				}
			}
			std::printf("puffs %d given %.4g has %.4g smoke %.4g at_5m %.3g far %.3g thick %.4g\n", static_cast<int>(Q.size()), Given, Has, Smoke, Weight > 0 ? Fast / Weight : 0, Far, Thick);
		}
		else if (Word == "strike")
		{
			FFlight F;
			int Soil = 0;
			double Speed = 0, Angle = 0, Seconds = 0, Cell = 0.2;
			std::string Name = "-";
			In >> F.Kind >> Soil >> Speed >> Angle >> Seconds >> Cell >> Name;
			F.Speed = FVec(-std::cos(Angle * Pi / 180), 0, -std::sin(Angle * Pi / 180)) * Speed;
			F.Place = {3, 0, 0};
			const FHit H = Enter(P, F, {0, 0, 1}, Soil);
			FGroundPatch Land;
			Land.Nx = Land.Ny = 41;
			Land.Grid = 2;
			Land.X0 = Land.Y0 = -40;
			Land.Height.assign(41 * 41, 0.f);
			Land.Kind.assign(41 * 41, static_cast<unsigned char>(Soil));
			FDice Dice(3);
			std::vector<FPuff> Q;
			Splash(P, H, H.bBursts ? P.Shell[F.Kind].Charge : 0, {0, 0, 1}, Soil, 144, Dice, Q);
			const double Start = Settle(P, Q, 40, 0);
			std::printf("start %.4f\n", Start);
			FCloud C;
			C.Begin(P, Land, H.Crater.Place + FVec(0, 0, 2), Cell, 5);
			if (H.bBursts) { C.AddBlast(H.Place, P.Shell[F.Kind].Charge * 4.184e6); }
			for (const FPuff& A : Q) { C.Add(A); }
			Watch(C, {}, Seconds, Name);
			std::printf("end\n");
		}
		else if (Word == "card")
		{
			int Kind = 0;
			double Seconds = 1, Cell = 0.2;
			std::string Name = "-";
			In >> Kind >> Seconds >> Cell >> Name;
			std::string Same;
			In >> Same;
			Compare(P, Kind != 0, Seconds, Cell, Name, Same == "same", Same != "plain");
		}
		else if (Word == "eye")
		{
			In >> Eye.X >> Eye.Y >> Eye.Z >> LookTo.X >> LookTo.Y >> LookTo.Z >> Zoom;
		}
		else if (Word == "sun")
		{
			In >> SunWay.X >> SunWay.Y >> SunWay.Z;
			SunWay = SunWay.Unit();
		}
		else if (Word == "nonsense")
		{
			std::printf("wrong %d\n", Nonsense(P));
		}
		else if (Word == "stream")
		{
			double Fires = 2, Seconds = 3, Cell = 0.1;
			std::string Name = "-";
			In >> Fires >> Seconds >> Cell >> Name;
			std::string How;
			In >> How;
			Stream(P, Fires, Seconds, Cell, Name, How != "plain");
		}
		else if (Word == "cloud")
		{
			int Soil = 0;
			double High = 2.2, Seconds = 1, Cell = 0.2;
			std::string Name = "-";
			In >> Soil >> High >> Seconds >> Cell >> Name;
			FGroundPatch Land;
			Land.Nx = Land.Ny = 81;
			Land.Grid = 2;
			Land.X0 = Land.Y0 = -80;
			Land.Height.assign(81 * 81, 0.f);
			Land.Kind.assign(81 * 81, static_cast<unsigned char>(Soil));
			const std::vector<FBox> Tank = TankBoxes();
			const FMuzzleGas M = Discharge(P, {0, 0, High}, {1, 0, 0}, {0, 1, 0}, 40);
			FCloud C;
			C.Boxes(Tank);
			C.Begin(P, Land, {1, 0, High}, Cell, 5);
			C.AddBlast({0, 0, High}, M.Blast);
			for (const FPuff& Q : M.Puff) { C.Add(Q); }
			Watch(C, Tank, Seconds, Name);
			std::printf("end\n");
		}
		std::fflush(stdout);
	}
	return 0;
}
