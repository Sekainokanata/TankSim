#include "TigerDrive.h"
#include "TigerPrint.h"

#include "EngineStart.h"
#include "EngineStartHand.h"

#include <cmath>
#include <cstring>
#include <initializer_list>

namespace TigerDrive
{
	namespace
	{
		constexpr double Pi = 3.14159265358979323846;
		constexpr double G = 9.81;
		constexpr double ToRpm = 30.0 / Pi;

		double Clamp(double X, double A, double B) { return X < A ? A : X > B ? B : X; }
		double Dot(const FVec& A, const FVec& B) { return A.X * B.X + A.Y * B.Y + A.Z * B.Z; }
		FVec Cross(const FVec& A, const FVec& B) { return {A.Y * B.Z - A.Z * B.Y, A.Z * B.X - A.X * B.Z, A.X * B.Y - A.Y * B.X}; }
		double Length(const FVec& A) { return std::sqrt(Dot(A, A)); }
		FVec Unit(const FVec& A) { const double L = Length(A); return L > 1e-12 ? A * (1.0 / L) : FVec(0, 0, 1); }
	}

	FVec FQuatD::Rotate(const FVec& V) const
	{
		const FVec U(X, Y, Z);
		const FVec T = Cross(U, V) * 2.0;
		return V + T * W + Cross(U, T);
	}

	FVec FQuatD::Unrotate(const FVec& V) const
	{
		const FQuatD B{W, -X, -Y, -Z};
		return B.Rotate(V);
	}

	// ------------------------------------------------------------- values ----

	namespace
	{
		struct FField { const char* Name; double* To; int Count; bool bZeroAllowed; };

		int Fields(FParams& P, FField* Out)
		{
			int N = 0;
			auto One = [&](const char* Name, double& V, bool bZero = false) { Out[N++] = {Name, &V, 1, bZero}; };
			auto Many = [&](const char* Name, double* V, int Count) { Out[N++] = {Name, V, Count, true}; };
			One("mass", P.Mass); One("centre_x", P.CentreX); One("centre_z", P.CentreZ);
			One("ixx", P.Ixx); One("iyy", P.Iyy); One("izz", P.Izz); One("unsprung", P.Unsprung);
			Many("station_x", P.StationX, Stations); Many("pivot_x_left", P.PivotX[0], Stations); Many("pivot_x_right", P.PivotX[1], Stations);
			One("pivot_z", P.PivotZ); One("arm_length", P.ArmLength); One("arm_angle", P.ArmAngle); Many("bar_rate", P.BarRate, Stations);
			One("track_y", P.TrackY); One("wheel_radius", P.WheelRadius); One("wheel_z", P.WheelZ);
			One("pin_offset", P.PinOffset); One("pitch", P.Pitch);
			One("sprocket_x", P.SprocketX); One("sprocket_z", P.SprocketZ); One("sprocket_radius", P.SprocketRadius); One("sprocket_teeth", P.SprocketTeeth);
			One("idler_x", P.IdlerX); One("idler_z", P.IdlerZ); One("idler_radius", P.IdlerRadius); One("grouser", P.Grouser);
			Many("rest_pin", P.RestPin, 2); One("rest_pin_index", P.RestPinIndex, true); One("rest_sag", P.RestSag);
			One("bump_travel", P.BumpTravel); One("bump_stiffness", P.BumpStiffness); Many("max_travel", P.MaxTravel, Stations); One("max_stiffness", P.MaxStiffness);
			One("damper_rebound", P.DamperRebound); One("arm_friction", P.ArmFriction);
			One("wheel_stiffness", P.WheelStiffness); One("wheel_damping", P.WheelDamping);
			One("belt_stiffness", P.BeltStiffness); One("belt_damping", P.BeltDamping);
			One("track_stiffness", P.TrackStiffness); One("track_damping", P.TrackDamping);
			Many("friction_long", P.FrictionLong, Soils); Many("friction_lat", P.FrictionLat, Soils);
			Many("cohesion", P.Cohesion, Soils); Many("shear_length", P.ShearLength, Soils);
			Many("soil_modulus", P.SoilModulus, Soils); Many("soil_exponent", P.SoilExponent, Soils); One("soil_weight", P.SoilWeight);
			One("track_width", P.TrackWidth); One("patch_length", P.PatchLength);
			One("shear_damping", P.ShearDamping); One("rolling", P.Rolling); One("gear_loss", P.GearLoss, true);
			Many("curve_rpm", P.CurveRpm, CurvePoints); Many("curve_nm", P.CurveNm, CurvePoints);
			One("engine_friction", P.EngineFriction); One("engine_friction_per_rpm", P.EngineFrictionPerRpm);
			One("idle_rpm", P.IdleRpm); One("governor_rpm", P.GovernorRpm); One("max_rpm", P.MaxRpm);
			Many("fan_power", P.FanPower, 2); One("fan_ref_rpm", P.FanRefRpm);
			One("engine_inertia", P.EngineInertia); One("input_inertia", P.InputInertia); One("side_inertia", P.SideInertia);
			One("main_inertia", P.MainInertia); One("delta_inertia", P.DeltaInertia);
			One("clutch_capacity", P.ClutchCapacity); One("bite_rpm", P.BiteRpm); One("full_rpm", P.FullRpm);
			One("steer_capacity", P.SteerCapacity); One("steer_time", P.SteerTime); One("brake_capacity", P.BrakeCapacity);
			One("gun_impulse", P.GunImpulse);
			One("turret_mass", P.TurretMass); One("turret_inertia", P.TurretInertia); One("turret_axis_x", P.TurretAxisX);
			Many("turret_offset", P.TurretOffset, 2); One("turret_friction", P.TurretFriction);
			One("pump_ratio", P.PumpRatio); One("pump_volume", P.PumpVolume); One("motor_volume", P.MotorVolume);
			One("oil_leak", P.OilLeak); One("relief_pressure", P.ReliefPressure); One("relief_gain", P.ReliefGain);
			One("oil_efficiency", P.OilEfficiency); One("pedal_time", P.PedalTime); One("stroke_rate", P.StrokeRate);
			One("traverse_ratio", P.TraverseRatio); One("worm_tan", P.WormTan); Many("worm_mu", P.WormMu, 3);
			One("worm_radius", P.WormRadius); One("worm_inertia", P.WormInertia);
			One("worm_friction", P.WormFriction); One("worm_viscous", P.WormViscous);
			One("turret_clutch_time", P.TurretClutchTime); One("turret_run_down", P.TurretRunDown);
			Many("gun_floor", P.GunFloor, FloorPoints); One("gun_stop", P.GunStop);
			Many("antenna_foot", P.AntennaFoot, 3); One("antenna_length", P.AntennaLength); One("antenna_radius", P.AntennaRadius);
			One("antenna_rate", P.AntennaRate); One("antenna_damping", P.AntennaDamping); One("antenna_arm", P.AntennaArm);
			Many("gun_trunnion", P.GunTrunnion, 2);
			One("barrel_from", P.BarrelFrom, true); One("barrel_step", P.BarrelStep); Many("barrel", P.Barrel, BarrelPoints);
			Many("body_normals", P.BodyNormals, 3 * BodyPlanes); Many("body_reach", P.BodyReach, Bodies * BodyPlanes);
			Many("hull_spots", P.HullSpot, 5 * HullSpots); Many("track_spots", P.TrackSpot, 5 * TrackSpots); Many("turret_spots", P.TurretSpot, 5 * TurretSpots);
			One("spot_stiffness", P.SpotStiffness, true); One("spot_slide", P.SpotSlide, true); One("spot_return", P.SpotReturn, true); One("spot_slow", P.SpotSlow, true);
			Many("spot_friction", P.SpotFriction, Soils); One("lean_from", P.LeanFrom, true); One("lean_to", P.LeanTo, true);
			Many("main_per_side", P.MainPerSide, 2); One("out_per_sprocket", P.OutPerSprocket); Many("support_per_side", P.SupportPerSide, 2);
			Many("gear_ratio", P.GearRatio, 13); Many("steer_ratio", P.SteerRatio, 5);
			return N;
		}
	}

	bool FParams::Set(const char* Name, const double* Values, int Count)
	{
		FField F[160];
		const int N = Fields(*this, F);
		for (int K = 0; K < N; ++K)
		{
			if (std::strcmp(F[K].Name, Name) == 0)
			{
				const bool bCurve = F[K].Count == CurvePoints;
				if (Count != F[K].Count && !(bCurve && Count >= 2 && Count < CurvePoints))
				{
					return false;
				}
				for (int I = 0; I < Count; ++I)
				{
					F[K].To[I] = Values[I];
				}
				if (bCurve)
				{
					CurveCount = Count;
				}
				return true;
			}
		}
		return false;
	}

	double FParams::WallForce(int Soil, double Depth, double Heap) const
	{
		const double Mu = FrictionLong[Soil], Kp = 1 + 2 * Mu * Mu + 2 * Mu * std::sqrt(1 + Mu * Mu), High = Depth + Heap;
		return Depth > 0 ? High * (0.5 * SoilWeight * High * Kp + 2 * Cohesion[Soil] * std::sqrt(Kp)) : 0;
	}

	double FParams::FloorAt(double Traverse) const
	{
		const double Turns = Traverse / (2 * Pi), At = (Turns - std::floor(Turns)) * FloorPoints;
		const int I = static_cast<int>(At) % FloorPoints;
		return GunFloor[I] + (GunFloor[(I + 1) % FloorPoints] - GunFloor[I]) * (At - std::floor(At));
	}

	double FParams::WayOut(double Traverse, double Elevation) const
	{
		const double Low = Elevation + 1e-6;     // a gun that lies on something is not in it
		const double Here = FloorAt(Traverse);
		if (Low >= Here) { return 0; }
		// the floor is straight between the whole degrees: the first crossing on either side
		const double Part = 2 * Pi / FloorPoints, At = Traverse / Part;
		double Best = 0;
		for (const double S : {1.0, -1.0})
		{
			double From = At, High = Here;
			for (int K = 0; K < FloorPoints; ++K)
			{
				const double To = S > 0 ? std::floor(At) + 1 + K : std::ceil(At) - 1 - K, Next = FloorAt((To + S * 1e-9) * Part);
				if (Next <= Low)
				{
					const double Way = (From + (To - From) * (High - Low) / (High - Next) - At) * Part;
					Best = Best == 0 || std::fabs(Way) < std::fabs(Best) ? Way : Best;
					break;
				}
				From = To;
				High = Next;
			}
		}
		return Best;
	}

	const char* FParams::Missing() const
	{
		FParams Copy = *this;
		FField F[160];
		const int N = Fields(Copy, F);
		for (int K = 0; K < N; ++K)
		{
			if (!F[K].bZeroAllowed && *F[K].To == 0.0)
			{
				return F[K].Name;
			}
		}
		return CurveCount < 2 ? "curve_rpm" : BarRate[0] == 0.0 ? "bar_rate" : GearRatio[5] == 0.0 ? "gear_ratio"
			: FrictionLong[0] == 0.0 ? "friction_long" : ShearLength[0] == 0.0 ? "shear_length" : MainPerSide[0] == 0.0 ? "main_per_side" : SupportPerSide[0] == 0.0 ? "support_per_side" : nullptr;
	}

	// --------------------------------------------------------------- ruts ----

	namespace
	{
		int FloorDiv(int A, int B) { return A >= 0 ? A / B : -((B - 1 - A) / B); }
		int FloorInt(double X) { const int I = static_cast<int>(X); return X < I ? I - 1 : I; }
	}

	void FRuts::Clear()
	{
		Count = 0;
		std::memset(Slot, 0, sizeof(Slot));
	}

	int FRuts::Find(int I, int J) const
	{
		if (Count == 0) { return -1; }
		for (unsigned K = (static_cast<unsigned>(I) * 73856093u ^ static_cast<unsigned>(J) * 19349663u) & (Slots - 1);; K = (K + 1) & (Slots - 1))
		{
			if (Slot[K] == 0) { return -1; }
			const FTile& T = Tiles[Slot[K] - 1];
			if (T.I == I && T.J == J) { return Slot[K] - 1; }
		}
	}

	void FRuts::Index()
	{
		std::memset(Slot, 0, sizeof(Slot));
		for (int N = 0; N < Num(); ++N)
		{
			unsigned K = (static_cast<unsigned>(Tiles[N].I) * 73856093u ^ static_cast<unsigned>(Tiles[N].J) * 19349663u) & (Slots - 1);
			while (Slot[K] != 0) { K = (K + 1) & (Slots - 1); }
			Slot[K] = static_cast<short>(N + 1);
		}
	}

	int FRuts::Make(int I, int J)
	{
		if (!Tiles) { Tiles = new FTile[Most]; }
		const int N = Count % Most;
		Tiles[N] = FTile();
		Tiles[N].I = I;
		Tiles[N].J = J;
		++Count;
		if (Count >= 2 * Most) { Count -= Most; }     // stays above Most, the same place comes next
		Index();
		return N;
	}

	double FRuts::PointDepth(int I, int J) const
	{
		const int A = FloorDiv(I, Cells), B = FloorDiv(J, Cells), N = Find(A, B);
		return N < 0 ? 0.0 : static_cast<double>(Tiles[N].Depth[I - A * Cells][J - B * Cells]);
	}

	double FRuts::Depth(double X, double Y) const
	{
		if (Count == 0) { return 0; }
		const double U = X / Grid, V = Y / Grid;
		const int I = FloorInt(U), J = FloorInt(V);
		const double A = U - I, B = V - J;
		return (1 - A) * ((1 - B) * PointDepth(I, J) + B * PointDepth(I, J + 1)) + A * ((1 - B) * PointDepth(I + 1, J) + B * PointDepth(I + 1, J + 1));
	}

	const unsigned char* FRuts::PointPrint(int I, int J) const
	{
		const int A = FloorDiv(I, Cells), B = FloorDiv(J, Cells), N = Find(A, B);
		return N < 0 ? nullptr : Tiles[N].Print[I - A * Cells][J - B * Cells];
	}

	void FRuts::Mark(double X, double Y, double Ax, double Ay, double Half, double Phase, double Period, double Slip, bool bScraped, int Sd)
	{
		const int N = static_cast<int>(std::ceil(2 * Half / (0.5 * Grid)));
		for (int K = 0; K <= N; ++K)
		{
			const double L = Half * (2.0 * K / N - 1);
			const int I = FloorInt((X - Ay * L) / Grid + 0.5), J = FloorInt((Y + Ax * L) / Grid + 0.5);
			const int A = FloorDiv(I, Cells), B = FloorDiv(J, Cells), T = Find(A, B);
			if (T < 0 || Tiles[T].Depth[I - A * Cells][J - B * Cells] <= 0) { continue; }
			const double Dx = I * Grid - X, Dy = J * Grid - Y, Out = (Dy * Ax - Dx * Ay) * (Sd == 0 ? 1 : -1);
			unsigned char New[4];
			TigerPrint::Pack(New, std::atan2(Ay, Ax), Phase + (Dx * Ax + Dy * Ay) / Period, Out, Slip, bScraped, Sd);
			unsigned char* Old = Tiles[T].Print[I - A * Cells][J - B * Cells];
			if (std::memcmp(Old, New, 4) != 0)
			{
				std::memcpy(Old, New, 4);
				Tiles[T].Touch(I - A * Cells, J - B * Cells);
			}
		}
	}

	double FRuts::PointHeap(int I, int J) const
	{
		const int A = FloorDiv(I, Cells), B = FloorDiv(J, Cells), N = Find(A, B);
		return N < 0 ? 0.0 : static_cast<double>(Tiles[N].Heap[I - A * Cells][J - B * Cells]);
	}

	double FRuts::SeenHeap(int I, int J) const
	{
		double Sum = 0, Of = 0;
		for (int A = -1; A <= 1; ++A)
		{
			for (int B = -1; B <= 1; ++B)
			{
				const double Part = (A ? 1 : 2) * (B ? 1 : 2);
				if (PointDepth(I + A, J + B) > 0.002) { continue; }
				Sum += Part * PointHeap(I + A, J + B);
				Of += Part;
			}
		}
		return Of > 0 ? Sum / Of : 0;
	}

	double FRuts::Ahead(double X, double Y, double Ax, double Ay, double Half, double Long, int Out) const
	{
		const int Lines = static_cast<int>(std::ceil(Long / Grid));
		const double Lx = -Ay * Out, Ly = Ax * Out;
		double Sum = 0;
		int Of = 0;
		for (int K = 0; K < Lines; ++K)
		{
			const double U = ((K + 0.5) / Lines - 0.5) * Long, L = Half + 1.01 * Grid;
			const int I = FloorInt((X + Ax * U + Lx * L) / Grid + 0.5), J = FloorInt((Y + Ay * U + Ly * L) / Grid + 0.5);
			const double Off = (I * Grid - X) * Lx + (J * Grid - Y) * Ly - Half;
			if (Off <= 0.5 * Grid) { continue; }
			Sum += PointDepth(I, J);
			++Of;
		}
		return Of ? Sum / Of : 0;
	}

	double FRuts::Bank(double X, double Y, double Ax, double Ay, double Half, double Long, int Out) const
	{
		if (Count == 0) { return 0; }
		const int Lines = static_cast<int>(std::ceil(Long / Grid));
		const double Lx = -Ay * Out, Ly = Ax * Out;
		double Sum = 0;
		for (int K = 0; K < Lines; ++K)
		{
			const double U = ((K + 0.5) / Lines - 0.5) * Long;
			double Crest = 0;
			for (int N = 0; N < 3; ++N)            // the point next to the track may be pressed with it
			{
				const double L = Half + (N + 0.75) * Grid;
				const double Lies = PointHeap(FloorInt((X + Ax * U + Lx * L) / Grid + 0.5), FloorInt((Y + Ay * U + Ly * L) / Grid + 0.5));
				Crest = Lies > Crest ? Lies : Crest;
			}
			Sum += Crest;
		}
		return Sum / Lines;
	}

	void FRuts::Shove(double X, double Y, double Ax, double Ay, double Half, double Long, int Out, double Volume, double Slope)
	{
		constexpr int Far = 12;                       // points outwards
		const int Lines = static_cast<int>(std::ceil(Long / Grid));
		const double Step = Long / Lines, Lx = -Ay * Out, Ly = Ax * Out;
		for (int K = 0; K < Lines; ++K)
		{
			const double U = ((K + 0.5) / Lines - 0.5) * Long;
			auto Point = [&](int N, double& Px, double& Py)
			{
				const double L = Half + (N + 0.75) * Grid;      // the points up to half a square beside the track are pressed with it
				Px = (X + Ax * U + Lx * L) / Grid;
				Py = (Y + Ay * U + Ly * L) / Grid;
			};
			// what lies there and what comes, as one pile that is highest at the track
			double Lies[Far], Area = Volume / Long;
			for (int N = 0; N < Far; ++N)
			{
				double Px, Py;
				Point(N, Px, Py);
				const int I = FloorInt(Px), J = FloorInt(Py);
				const double Fx = Px - I, Fy = Py - J;
				Lies[N] = (PointHeap(I, J) * (1 - Fy) + PointHeap(I, J + 1) * Fy) * (1 - Fx) + (PointHeap(I + 1, J) * (1 - Fy) + PointHeap(I + 1, J + 1) * Fy) * Fx;
				Area += Lies[N] * Grid;
			}
			const double Top = std::sqrt(2 * Slope * Area);
			// it only grows: the new soil goes where that pile stands over what lies there
			double Rise[Far], Sum = 0;
			for (int N = 0; N < Far; ++N) { Rise[N] = Top - Slope * (N + 0.5) * Grid - Lies[N]; Rise[N] = Rise[N] > 0 ? Rise[N] : 0; Sum += Rise[N] * Grid; }
			if (Sum <= 1e-9) { Rise[0] = 1; Sum = Grid; }       // less than one point holds
			for (int N = 0; N < Far; ++N)
			{
				const double More = Rise[N] * Volume / Long / Sum * Step / Grid;
				if (More < 1e-7) { continue; }
				double Px, Py;
				Point(N, Px, Py);
				const int I = FloorInt(Px), J = FloorInt(Py);
				const double Fx = Px - I, Fy = Py - J;
				double Part[4] = {(1 - Fx) * (1 - Fy), (1 - Fx) * Fy, Fx * (1 - Fy), Fx * Fy}, Free = 0;
				for (int C = 0; C < 4; ++C)
				{
					Part[C] = PointDepth(I + C / 2, J + C % 2) > 0.002 ? 0 : Part[C];      // what falls back into a rut is pressed again
					Free += Part[C];
				}
				for (int C = 0; C < 4 && Free > 0.05; ++C)
				{
					if (Part[C] <= 0) { continue; }
					const int Ci = I + C / 2, Cj = J + C % 2, A = FloorDiv(Ci, Cells), B = FloorDiv(Cj, Cells);
					int T = Find(A, B);
					if (T < 0) { T = Make(A, B); }
					float& H = Tiles[T].Heap[Ci - A * Cells][Cj - B * Cells];
					// beside a hole little room is left: no point grows over the top of the pile, the rest falls in
					const double New = H + More * Part[C] / Free;
					H = New < Top ? static_cast<float>(New) : H > Top ? H : static_cast<float>(Top);
					Tiles[T].Touch(Ci - A * Cells, Cj - B * Cells);
				}
			}
		}
	}

	double FRuts::Press(double X, double Y, double Lx, double Ly, double Half, double Down, int Track)
	{
		double Picked = 0;
		const int N = static_cast<int>(std::ceil(2 * Half / (0.5 * Grid)));
		for (int K = 0; K <= N; ++K)
		{
			const double L = Half * (2.0 * K / N - 1);
			const int I = FloorInt((X + Lx * L) / Grid + 0.5), J = FloorInt((Y + Ly * L) / Grid + 0.5);
			const int A = FloorDiv(I, Cells), B = FloorDiv(J, Cells);
			int T = Find(A, B);
			if (T < 0) { T = Make(A, B); }
			float& D = Tiles[T].Depth[I - A * Cells][J - B * Cells];
			float& Loose = Tiles[T].Heap[I - A * Cells][J - B * Cells];
			// a point at the edge stands for a square that the track covers in part: without this the edge of a rut that runs aslant has steps of 0.1 m
			const double Cover = (Half + 0.5 * Grid - std::fabs((I * Grid - X) * Lx + (J * Grid - Y) * Ly)) / Grid;
			const double To = Half < Grid || Cover >= 1 ? Down : Down * (Cover > 0.3 ? Cover : 0.3);
			if (Loose > 0 && To > 0)
			{
				Picked += Loose * Grid * Grid;
				Loose = 0;
				Tiles[T].Touch(I - A * Cells, J - B * Cells);
			}
			if (To > D + 1e-5)
			{
				D = static_cast<float>(To);
				Tiles[T].Touch(I - A * Cells, J - B * Cells);
				// the last wheel that rolls over it sets the print anew
				unsigned char* Print = Tiles[T].Print[I - A * Cells][J - B * Cells];
				Print[3] = Track < 0 ? TigerPrint::None : static_cast<unsigned char>(TigerPrint::Scraped + (Track == 0 ? 0 : TigerPrint::RightSide));
			}
		}
		return Picked;
	}

	// --------------------------------------------------------------- hull ----

	const char* FDrive::Init(const FParams& InParams)
	{
		P = InParams;
		if (const char* Name = P.Missing())
		{
			return Name;
		}
		Centre = {P.CentreX, 0.0, P.CentreZ};
		SprungMass = P.Mass - 2 * Stations * P.Unsprung;
		Inertia = FVec(P.Ixx, P.Iyy, P.Izz) * (SprungMass / P.Mass);
		// load of the wheels in the CAD position: falls evenly from one end to the other, with the
		// weight and the moment of the hull; the preload of each bar follows from it
		double Mean = 0, Square = 0;
		for (double X : P.StationX) { Mean += X / Stations; }
		for (double X : P.StationX) { Square += (X - Mean) * (X - Mean); }
		const double Lever = P.ArmLength * std::cos(P.ArmAngle);
		for (int I = 0; I < Stations; ++I)
		{
			const double Spring = SprungMass * G / 2 * (1.0 / Stations + (P.CentreX - Mean) * (P.StationX[I] - Mean) / Square);
			Preload[I] = Spring * Lever;
			RestLoad[I] = Spring + P.Unsprung * G;
			RestSag[I] = RestLoad[I] / P.WheelStiffness;
		}
		// the links lie on sprocket and idler (half a turn each) as chords
		TrackLength = Links * P.Pitch + Pi * P.Pitch * P.Pitch / 24 * (1 / P.SprocketRadius + 1 / P.IdlerRadius);
		return nullptr;
	}

	void FDrive::Place(double X, double Y, double Yaw, IGround& Ground)
	{
		// plane through the ground under the four corner wheels
		const double C = std::cos(Yaw), S = std::sin(Yaw);
		const double Front = P.StationX[0], Rear = P.StationX[Stations - 1];
		auto H = [&](double Along, double Left) { return Ground.Height(X + C * Along - S * Left, Y + S * Along + C * Left); };
		const double FL = H(Front, P.TrackY), FR = H(Front, -P.TrackY), RL = H(Rear, P.TrackY), RR = H(Rear, -P.TrackY);
		const double SlopeX = (FL + FR - RL - RR) / 2 / (Front - Rear), SlopeY = (FL + RL - FR - RR) / 2 / (2 * P.TrackY);
		const double Pitch = -std::atan(SlopeX), Roll = std::atan(SlopeY);
		const double Cy = std::cos(Yaw / 2), Sy = std::sin(Yaw / 2), Cp = std::cos(Pitch / 2), Sp = std::sin(Pitch / 2),
			Cr = std::cos(Roll / 2), Sr = std::sin(Roll / 2);
		Turn = {Cy * Cp * Cr + Sy * Sp * Sr, Cy * Cp * Sr - Sy * Sp * Cr, Cy * Sp * Cr + Sy * Cp * Sr, Sy * Cp * Cr - Cy * Sp * Sr};
		const double Level = (FL + FR) / 2 - SlopeX * Front;
		Position = FVec(X, Y, Level) + Turn.Rotate(Centre);
		Velocity = Spin = Acceleration = SpinRate = Shake = MeanAcceleration = MeanSpinRate = FVec();
		Crank = P.IdleRpm / ToRpm;
		Side[0] = Side[1] = EngineTorque = 0;
		Clutch = -1;                         // the first step puts it where the gear wants it
		Turret = FTurret();
		Turret.Shaft = Crank;
		TurretTorque = 0;
		CrankAngle = SideAngle[0] = SideAngle[1] = 0;
		SteerNow = 0;
		SteerGrip = 1;
		SlowBrake = 0;
		Slope = Turn.Rotate({1, 0, 0}).Z;
		for (double& L : Lambda) { L = 0; }
		for (int Sd = 0; Sd < 2; ++Sd)
		{
			Traction[Sd] = 0;
			for (int I = 0; I < Stations; ++I)
			{
				FWheel& W = Wheels[Sd][I];
				W = FWheel();
				W.Load = RestLoad[I];
				W.Deep = 1;                   // whatever the first step finds
				W.AxleX = P.StationX[I];
				W.AxleZ = P.WheelZ;
			}
			for (int K = 0; K < 6; ++K) { NoseSink[Sd][K] = NoseLoad[Sd][K] = 0; NoseDeep[Sd][K] = 1; }
			for (FHit& Blow : Hits[Sd]) { Blow = FHit(); }
			for (bool& B : bMeets[Sd]) { B = true; }       // it stands there already
		}
		for (FSpot& Each : Touching) { Each = FSpot(); }
		Clock = NextLook = 0;
		Ruts.Clear();
		Compaction = SoilDrag = 0;
		// on soil it stands in its own ruts from the start
		double Mean = 0;
		const FVec L = Turn.Rotate({0, 1, 0});
		for (int Sd = 0; Sd < 2; ++Sd)
		{
			for (int I = 0; I < Stations; ++I)
			{
				FWheel& W = Wheels[Sd][I];
				const FVec R = Origin() + Turn.Rotate({W.AxleX, Sd == 0 ? P.TrackY : -P.TrackY, 0});
				W.Soil = static_cast<int>(Clamp(Ground.Soil(R.X, R.Y), 0, Soils - 1));
				W.Sink = P.SoilModulus[W.Soil] > 0 ? std::pow(W.Load / (P.TrackWidth * P.PatchLength * P.SoilModulus[W.Soil]), 1 / P.SoilExponent[W.Soil]) : 0;
				Mean += W.Sink / (2 * Stations);
			}
			for (double U = Rear - P.PatchLength / 2; U <= Front + P.PatchLength / 2; U += FRuts::Grid / 2)
			{
				const FWheel* Near = &Wheels[Sd][0];
				for (const FWheel& W : Wheels[Sd]) { Near = std::fabs(W.AxleX - U) < std::fabs(Near->AxleX - U) ? &W : Near; }
				const FVec R = Origin() + Turn.Rotate({U, Sd == 0 ? P.TrackY : -P.TrackY, 0});
				if (Near->Sink > 0)
				{
					Ruts.Press(R.X, R.Y, L.X, L.Y, P.TrackWidth / 2, Near->Sink, Sd);
					Ruts.Mark(R.X, R.Y, L.Y, -L.X, P.TrackWidth / 2, LinkPhase(Sd, U), P.Pitch, 0, false, Sd);
				}
			}
		}
		Position.Z -= Mean;
	}

	FVec FDrive::Origin() const
	{
		return Position - Turn.Rotate(Centre);
	}

	double FDrive::ForwardSpeed() const
	{
		return Turn.Unrotate(Velocity).X;
	}

	double FDrive::EndLoad(int Sd, bool bFront) const
	{
		const double* L = NoseLoad[Sd] + (bFront ? 0 : 3);
		return L[0] + L[1] + L[2];
	}

	/**
	 * Speed: of the track towards the ground at one spot. A blow is the moment at which it begins to move in;
	 * it is over when it no longer does.
	 */
	void FDrive::Meet(int Sd, int Place, int Spot, double Speed)
	{
		constexpr double Least = 0.1;              // m/s, slower is only a change of the load
		bool& bIn = bMeets[Sd][Spot];
		if (bIn)
		{
			bIn = Speed > 0.3 * Least;
		}
		else if (Speed > Least)
		{
			bIn = true;
			if (Speed > Hits[Sd][Place].Speed) { Hits[Sd][Place] = {Speed, 0}; }
		}
	}

	/**
	 * A track that has become too short, because wheels hang down or are pushed up, pulls on all it runs round.
	 * Fx, Fz: force on sprocket, wheels 1 to 8 and idler. Slack (sagging) tracks give nothing.
	 *
	 * The pull of the ground runs through the track as well: when driving from the wheels back round the idler
	 * and along the upper run to the sprocket, when braking from the first wheel straight to it. Lift is what
	 * this does to each wheel, upward; the hull takes the opposite, because the force on the vehicle as a
	 * whole is already the one at the ground.
	 */
	void FDrive::TightTrack(const FWheel* Row, double* Fx, double* Fz, double* Lift) const
	{
		constexpr int N = Stations + 2;
		double C[N][2], R[N];
		C[0][0] = P.SprocketX; C[0][1] = P.SprocketZ; R[0] = P.SprocketRadius;
		C[N - 1][0] = P.IdlerX; C[N - 1][1] = P.IdlerZ; R[N - 1] = P.IdlerRadius;
		for (int I = 0; I < Stations; ++I) { C[I + 1][0] = Row[I].AxleX; C[I + 1][1] = Row[I].AxleZ; R[I + 1] = P.WheelRadius + P.PinOffset; }

		// lower run from the sprocket back to the idler, then the upper run over the wheels that reach it;
		// a round of circles with the track on the outside, so the turns add up to one revolution
		int Round[2 * N], M = 0;
		for (int I = 0; I < N; ++I) { Round[M++] = I; }
		const int Lower = M;
		for (int I = N - 2; I >= 0; --I)
		{
			while (M > Lower)
			{
				const int A = Round[M - 2], B = Round[M - 1];
				const double Za = C[A][1] + R[A], Zb = C[B][1] + R[B], Zi = C[I][1] + R[I];
				if ((Zb - Za) * (C[I][0] - C[A][0]) > (Zi - Za) * (C[B][0] - C[A][0])) { break; }
				--M;
			}
			Round[M++] = I;
		}
		double Dir[2 * N][2], Sum = 0;
		for (int K = 0; K + 1 < M; ++K)
		{
			const int A = Round[K], B = Round[K + 1];
			const double Dx = C[B][0] - C[A][0], Dz = C[B][1] - C[A][1], D2 = Dx * Dx + Dz * Dz, Dr = R[A] - R[B];
			const double Line = std::sqrt(D2 - Dr * Dr);
			// direction of the tangent with both circles on its right
			Dir[K][0] = (Dx * Line + Dz * Dr) / D2;
			Dir[K][1] = (Dz * Line - Dx * Dr) / D2;
			Sum += Line;
		}
		for (int K = 0; K + 1 < M; ++K)
		{
			const int J = K == 0 ? M - 2 : K - 1;        // the round closes on the sprocket
			const double Turned = std::atan2(Dir[J][1] * Dir[K][0] - Dir[J][0] * Dir[K][1], Dir[J][0] * Dir[K][0] + Dir[J][1] * Dir[K][1]);
			Sum += R[Round[K]] * Turned;
		}
		{
			double Tension[2 * N], Run = 0, Least = 0;
			for (int K = 0; K + 1 < M; ++K)
			{
				if (K > 0 && K <= Stations) { Run += Row[K - 1].Pull; }
				Tension[K] = Run;
				Least = Run < Least ? Run : Least;
			}
			for (int I = 0; I < Stations; ++I) { Lift[I] = 0; }
			for (int K = 1; K + 1 < M; ++K)
			{
				if (Round[K] > 0 && Round[K] < N - 1)
				{
					Lift[Round[K] - 1] += Dir[K][1] * (Tension[K] - Least) - Dir[K - 1][1] * (Tension[K - 1] - Least);
				}
			}
		}
		for (int I = 0; I < N; ++I) { Fx[I] = Fz[I] = 0; }
		const double Over = Sum - TrackLength;
		if (Over <= 0)
		{
			return;
		}
		double Rate = 0;
		for (int K = 0; K + 1 < M; ++K)
		{
			const int J = K == 0 ? M - 2 : K - 1, I = Round[K];
			const double X = Dir[K][0] - Dir[J][0], Z = Dir[K][1] - Dir[J][1];
			Fx[I] += X;
			Fz[I] += Z;
			if (I > 0 && I < N - 1) { Rate -= Z * Row[I - 1].Rate; }
		}
		double Pull = P.TrackStiffness * Over + P.TrackDamping * Rate;
		Pull = Pull > 0 ? Pull : 0;
		for (int I = 0; I < N; ++I) { Fx[I] *= Pull; Fz[I] *= Pull; }
	}

	/** A force on the hull, both in the vehicle frame. */
	void FDrive::Push(const FVec& InForce, const FVec& Point)
	{
		Force = Force + InForce;
		Moment = Moment + Cross(Point - Centre, InForce);
	}

	// ----------------------------------------------- where the energy goes ----

	const char* FEnergy::Name(int Part)
	{
		static const char* const Names[Parts] = {"wheel", "end", "body", "ground", "soil", "bar", "damper", "stop", "track", "other"};
		return Names[Part];
	}

	double FEnergy::Sum() const
	{
		double All = Motion + Turning - Fallen;
		for (double E : Stored) { All += E; }
		return All;
	}

	/** Enter a force on the hull in the Book, and one that acts on a wheel upward. */
	void FDrive::Note(int Part, const FVec& InForce, const FVec& Point)
	{
		if (Book)
		{
			FEnergy::FWrench& D = Book->Did[Part];
			D.Force = D.Force + InForce;
			D.Moment = D.Moment + Cross(Point - Centre, InForce);
		}
	}

	void FDrive::Note(int Part, int Sd, int I, double Up)
	{
		if (Book) { Book->Did[Part].Up[Sd][I] += Up; }
	}

	/**
	 * Work of the step: each force times the mean of the speeds before and after it, which is what it changes the
	 * energy of the motion by. Was: speeds before the step, in the vehicle frame of then.
	 */
	void FDrive::Enter(double Dt, const FVec& WasSpeed, const FVec& WasSpin, const double WasRate[2][Stations], const double WasSide[2], const FVec& Weight)
	{
		FEnergy& B = *Book;
		const FVec V = WasSpeed + Acceleration * (0.5 * Dt), W = (WasSpin + Spin) * 0.5, Now = Turn.Unrotate(Velocity);
		double Up[2][Stations], Lifted = 0;
		for (int Sd = 0; Sd < 2; ++Sd)
		{
			for (int I = 0; I < Stations; ++I)
			{
				const double Rx = Wheels[Sd][I].AxleX - Centre.X, Ry = Sd == 0 ? P.TrackY : -P.TrackY;
				Up[Sd][I] = V.Z + W.X * Ry - W.Y * Rx + 0.5 * (WasRate[Sd][I] + Wheels[Sd][I].Rate);
				const double U = Now.Z + Spin.X * Ry - Spin.Y * Rx + Wheels[Sd][I].Rate;
				Lifted += P.Unsprung * U * U;
				B.Fallen += P.Unsprung * Weight.Z * Up[Sd][I] * Dt;
			}
		}
		B.Motion = 0.5 * (P.Mass * (Now.X * Now.X + Now.Y * Now.Y) + SprungMass * Now.Z * Now.Z + Lifted
			+ Inertia.X * Spin.X * Spin.X + Inertia.Y * Spin.Y * Spin.Y + Inertia.Z * Spin.Z * Spin.Z);
		B.Fallen += (P.Mass * (Weight.X * V.X + Weight.Y * V.Y) + SprungMass * Weight.Z * V.Z) * Dt;
		const double BeltRadius = P.Pitch * P.SprocketTeeth / (2 * Pi);
		for (int Part = 0; Part < FEnergy::Parts; ++Part)
		{
			FEnergy::FWrench& D = B.Did[Part];
			double Work = Dot(D.Force, V) + Dot(D.Moment, W);
			for (int Sd = 0; Sd < 2; ++Sd)
			{
				for (int I = 0; I < Stations; ++I) { Work += D.Up[Sd][I] * Up[Sd][I]; }
				// the ground also pushes the track back
				if (Part == FEnergy::Ground) { Work -= Traction[Sd] * BeltRadius * 0.5 * (WasSide[Sd] + Side[Sd]); }
			}
			B.Lost[Part] -= Work * Dt + B.Held[Part] - B.Stored[Part];
			B.Stored[Part] = B.Held[Part];
			B.Held[Part] = 0;
			D = FEnergy::FWrench();
		}
	}

	/**
	 * How deep a circle in the plane of travel (world) stands in the ground, mean of three lines across the
	 * track. Reach: how far before and behind the axle the ground is looked at.
	 *
	 * Rough: where the ground is a wall or an edge, heights alone do not say how deep the track stands in it. There only the part
	 * of the circle that can meet it counts: an edge below the axle pushes away from itself, a wall before or behind the axle
	 * pushes back; Far: the same way for these, for between the wheels it is the next one or the track that meets them. A third of the track that stands beside a wall, or over an edge, carries nothing.
	 * Tilt: slope of the ground across the track, + = up to the left.
	 */
	double FDrive::Contact(IGround& Ground, const FVec& C, double Radius, double Reach, double Far, FVec& Normal, FVec& Point, double& Tilt, bool& bRough) const
	{
		FVec F = Turn.Rotate({1, 0, 0});
		F.Z = 0;
		F = Unit(F);
		const FVec L(-F.Y, F.X, 0);
		constexpr int N = 4;                     // steps to each side
		constexpr double Across = 0.24;
		constexpr double Steep = 1.5;            // rise over run of what counts as an edge
		double Sum = 0;
		FVec Mean;
		double Middle[3];
		bRough = false;
		for (int R = -1; R <= 1; ++R)
		{
			double Depth[2 * N + 1], Drop[2 * N + 1], Least = 1e9, Most = -1e9;
			int Best = 0;
			for (int K = -N; K <= N; ++K)
			{
				const double U = Reach * K / N;
				const double Down = C.Z - Ground.Height(C.X + F.X * U + L.X * R * Across, C.Y + F.Y * U + L.Y * R * Across);
				Drop[K + N] = Down;
				Depth[K + N] = Down > 0 ? Radius - std::sqrt(U * U + Down * Down) : Radius - Down;
				if (Depth[K + N] > Depth[Best]) { Best = K + N; }
				Least = Down < Least ? Down : Least;
				Most = Down > Most ? Down : Most;
			}
			bRough |= Least < 0.02;
			if (Most - Least > Steep * Reach / N)
			{
				for (int K = 1; K <= 2 * N; ++K) { bRough |= std::fabs(Drop[K] - Drop[K - 1]) > Steep * Reach / N; }
			}
			Middle[R + 1] = Drop[N];
			bRough |= R > -1 && std::fabs(Drop[N] - Middle[R]) > Steep * Across;
			double At = Best, Deep = Depth[Best], Down = Drop[Best];
			if (Best > 0 && Best < 2 * N)
			{
				const double A = Depth[Best - 1], B = Depth[Best], D = Depth[Best + 1], Bend = A - 2 * B + D;
				if (Bend < -1e-12)
				{
					const double T = Clamp(0.5 * (A - D) / Bend, -0.5, 0.5);
					At += T;
					Deep = B - 0.25 * (A - D) * T;
					Down += T >= 0 ? T * (Drop[Best + 1] - Down) : -T * (Drop[Best - 1] - Down);
				}
			}
			const double U = Reach * (At - N) / N;
			const double W = Deep > 0 ? Deep : 0;
			Sum += Deep / 3;
			Mean = Mean + (Down > 0.02 ? Unit(FVec(-F.X * U, -F.Y * U, Down)) : FVec(0, 0, 1)) * (W + 1e-9);
		}
		Tilt = (Middle[0] - Middle[2]) / (2 * Across);
		if (!bRough)
		{
			Normal = Unit(Mean);
			Point = C - Normal * Radius;
			return Sum;
		}

		double All = 0, Off = 0, Near = -1e9;
		Mean = FVec();
		for (int R = -1; R <= 1; ++R)
		{
			if (Middle[R + 1] < 0) { continue; }     // the wall is beside it
			double U = 0, Down = Middle[R + 1], Deep = Radius - Down;
			auto Try = [&](double To)
			{
				const double D = C.Z - Ground.Height(C.X + F.X * To + L.X * R * Across, C.Y + F.Y * To + L.Y * R * Across), Low = D > 0 ? D : 0;
				const double New = Radius - std::sqrt(To * To + Low * Low);
				if (New > Deep) { U = To; Down = Low; Deep = New; }
			};
			for (int K = 1; K <= 6; ++K) { Try(Far * K / 6.0); Try(-Far * K / 6.0); }
			for (double Half = Far / 12; Half > 0.004; Half /= 2) { const double At = U; Try(Clamp(At + Half, -Far, Far)); Try(Clamp(At - Half, -Far, Far)); }
			Near = Deep > Near ? Deep : Near;
			if (Deep > 0)
			{
				All += Deep / 3;
				Off += Deep / 3 * R * Across;
				Mean = Mean + (Down > 1e-6 || U != 0 ? Unit(FVec(-F.X * U, -F.Y * U, Down)) : FVec(0, 0, 1)) * Deep;
			}
		}
		Normal = All > 0 ? Unit(Mean) : FVec(0, 0, 1);
		Point = C - Normal * Radius + (All > 0 ? L * (Off / All) : FVec());
		return All > 0 ? All : Near;
	}

	/**
	 * How far two bodies are pressed together now. Deep: how far they overlap; Away: speed at which they part. The springs between them
	 * can only take up what the motion puts into them: where the overlap grows faster than that, because an edge came under the
	 * track or a wall beside it, the rest follows slowly (Follow, m/s). Otherwise each such jump would be energy from nowhere.
	 */
	double FDrive::Pressed(double Was, double Deep, double Away, double Dt, double Follow)
	{
		const double Most = (Was > 0 ? Was : 0) + (Follow - Away) * Dt;
		return Deep < Most ? Deep : Most;
	}

	double FDrive::BodyDepth() const
	{
		double Most = 0;
		for (const FSpot& S : Touching) { Most = S.Under > Most ? S.Under : Most; }
		return Most;
	}

	/**
	 * Hull, turret and the sides of the tracks on the ground. Each spot has a spring into the ground that gives back only a part of the
	 * energy of a blow (SpotReturn squared), one along the ground that holds up to the limit of the friction, and soil under it that yields.
	 */
	void FDrive::Touch(double Dt, const FInput& In, IGround& Ground, const FVec& Speed)
	{
		if (!(P.SpotStiffness > 0)) { return; }
		Clock += Dt;
		if (Clock < NextLook) { return; }
		NextLook = 1e30;
		constexpr double Rest = 0.01;            // s, the longest time without a look
		const double Az = Turret.Angle + In.HandAngle, Ca = std::cos(Az), Sa = std::sin(Az);
		const double Fast = 1 + Length(Speed) + 4 * Length(Spin), Keep = P.SpotReturn * P.SpotReturn, Leant = std::sin(P.LeanFrom);
		const FVec Level = Turn.Unrotate({0, 0, 1});
		const bool bStands = Level.Z > 0.5 && std::fabs(Level.Y) < Leant;
		for (int K = 0; K < Spots; ++K)
		{
			FSpot& S = Touching[K];
			if (S.Next > Clock)
			{
				NextLook = S.Next < NextLook ? S.Next : NextLook;
				continue;
			}
			const bool bTrack = K >= HullSpots && K < HullSpots + TrackSpots, bTurret = K >= HullSpots + TrackSpots;
			const double* Of = bTurret ? P.TurretSpot + 5 * (K - HullSpots - TrackSpots) : bTrack ? P.TrackSpot + 5 * (K - HullSpots) : P.HullSpot + 5 * K;
			const FVec At = bTurret ? FVec(P.TurretAxisX + Ca * Of[0] - Sa * Of[1], Sa * Of[0] + Ca * Of[1], Of[2]) : FVec(Of[0], Of[1], Of[2]);
			const FVec R = Position + Turn.Rotate(At - Centre);
			double Gap = R.Z - Ground.Height(R.X, R.Y);
			const int Soil = Gap < 0.5 ? static_cast<int>(Clamp(Ground.Soil(R.X, R.Y), 0, Soils - 1)) : 0;
			if (Soil > 0) { Gap += Ruts.Depth(R.X, R.Y); }
			if (Gap > 0)
			{
				S = FSpot();
				S.Next = Clock + Clamp((Gap - 0.02) / Fast, 0, Rest);
				NextLook = S.Next < NextLook ? S.Next : NextLook;
				continue;
			}
			// the plane of the ground here; over a wall it stands upright, and the way out is to the side
			constexpr double H = 0.1;
			const double Sx = (Ground.Height(R.X + H, R.Y) - Ground.Height(R.X - H, R.Y)) / (2 * H), Sy = (Ground.Height(R.X, R.Y + H) - Ground.Height(R.X, R.Y - H)) / (2 * H);
			FVec N = Unit(FVec(-Sx, -Sy, 1));
			const FVec V = Speed + Cross(Spin, At - Centre), Vw = Turn.Rotate(V);
			double Deep = -Gap * (N.Z > 0.05 ? N.Z : 0.05);
			if (Gap < -0.4 && N.Z > 0.7)
			{
				// further inside a wall than one sees from here: out on the side on which it came in, or the shortest way
				const bool bKnown = S.Deep > 0;
				const int Ways = bKnown ? 1 : 8;
				for (double Way = H; Way < Deep; Way += H)
				{
					for (int W = 0; W < Ways && Way < Deep; ++W)
					{
						const FVec To = bKnown ? S.Normal : FVec(std::cos(W * Pi / 4), std::sin(W * Pi / 4), 0);
						if (R.Z + To.Z * Way > Ground.Height(R.X + To.X * Way, R.Y + To.Y * Way)) { Deep = Way; N = To; }
					}
				}
			}
			const FVec Out = Turn.Unrotate(N);
			if (bTrack && bStands && std::fabs(Out.Y) < Leant && Out.Z > -0.5)
			{
				S = FSpot();                     // it stands on its wheels
				S.Next = Clock + Rest;
				NextLook = S.Next < NextLook ? S.Next : NextLook;
				continue;
			}
			NextLook = 0;
			const double Away = Dot(Vw, N);
			S.Normal = N;
			S.Under = Deep;
			S.Deep = Pressed(S.Deep, Deep - S.Sink, Away, Dt, (P.SoilModulus[Soil] > 0 && N.Z > 0.7) || P.SpotStiffness * S.Deep > 0.2 * P.Mass * G ? 0 : 0.005);
			if (S.Deep <= 0) { S.Deep = 0; S.Slip = FVec(); continue; }
			double Yield = 0;
			if (P.SoilModulus[Soil] > 0)
			{
				if (N.Z > 0.7 && Deep - S.Deep > S.Sink) { S.Sink = Deep - S.Deep; }     // where it came down deeper than it was pressed, there is a hole
				const double Down = S.Sink > 0.002 ? S.Sink : 0.002, E = P.SoilExponent[Soil], Press = P.SoilModulus[Soil] * std::pow(Down, E), Area = Of[3] + Of[4] * Down;
				const double Over = P.SpotStiffness * S.Deep - Area * Press;
				if (Over > 0)
				{
					const double Rise = (Area * E / Down + Of[4]) * Press, More = Over / (P.SpotStiffness + Rise);
					Yield = P.SpotStiffness * (S.Deep - 0.5 * More) * More;
					S.Sink += More;
					S.Deep -= More;
				}
			}
			const double Load = P.SpotStiffness * S.Deep * 0.5 * (1 + Keep - (1 - Keep) * std::tanh(Away / P.SpotSlow));
			S.Slip = S.Slip - N * Dot(S.Slip, N) + (Vw - N * Away) * Dt;
			const double Most = P.SpotFriction[Soil] * Load / P.SpotSlide, Far = Length(S.Slip);
			if (Far > Most) { S.Slip = S.Slip * (Most / Far); }
			FVec Along = (S.Slip * P.SpotSlide + (Vw - N * Away) * (0.02 * P.SpotSlide)) * -1.0;
			const double Size = Length(Along), Hold = P.SpotFriction[Soil] * Load;
			if (Size > Hold) { Along = Along * (Hold / Size); }
			const FVec Up = Turn.Unrotate(N * Load), Drag = Turn.Unrotate(Along);
			Push(Up + Drag, At);
			if (Book)
			{
				Note(FEnergy::Body, Up, At);
				Note(FEnergy::Ground, Drag, At);
				Book->Held[FEnergy::Body] += 0.5 * P.SpotStiffness * S.Deep * S.Deep;
				Book->Held[FEnergy::Ground] += 0.5 * P.SpotSlide * Dot(S.Slip, S.Slip);
				Book->Lost[FEnergy::Body] -= Yield;
				Book->Lost[FEnergy::Soil] += Yield;
			}
		}
	}

	/**
	 * The ground under one wheel. Foot: where it stands, Ahead: unit vector along the track, both world.
	 * Sink follows the deeper one of the rut that is there and what this load presses, over the length of the
	 * loaded patch. Hold: the force that pressing costs, against the motion. Returns how far the ground has
	 * gone down.
	 */
	double FDrive::Settle(IGround& Ground, int Sd, const FVec& Foot, const FVec& Ahead, double Load, double Dt, double& Sink, int& Soil, FVec& Hold, double& Picked)
	{
		constexpr double Across = 0.24;
		Soil = static_cast<int>(Clamp(Ground.Soil(Foot.X, Foot.Y), 0, Soils - 1));
		const double K = P.SoilModulus[Soil], N = P.SoilExponent[Soil];
		const FVec L(-Ahead.Y, Ahead.X, 0);
		const double V = Velocity.X * Ahead.X + Velocity.Y * Ahead.Y;
		const double Way = V >= 0 ? P.PatchLength : -P.PatchLength;
		double Here = 0, There = 0, Behind = 0;
		for (int R = -1; R <= 1; ++R)
		{
			const double X = Foot.X + L.X * R * Across, Y = Foot.Y + L.Y * R * Across;
			Here += Ruts.Depth(X, Y) / 3;
			There += Ruts.Depth(X + Ahead.X * Way, Y + Ahead.Y * Way) / 3;
			Behind += Ruts.Depth(X - Ahead.X * Way, Y - Ahead.Y * Way) / 3;
		}
		const double Area = P.TrackWidth * P.PatchLength;
		constexpr double Deepest = 0.45;          // from there on the hull lies on the ground and carries (clearance 0.47 m): only in a fall
		double Own = K > 0 && Load > 0 ? std::pow(Load / (Area * K), 1 / N) : 0;
		Own = Own < Deepest ? Own : Deepest;
		const double Goal = Own > Here ? Own : Here;
		Sink += (Goal - Sink) * Clamp(Dt * (std::fabs(V) / (0.5 * P.PatchLength) + 10), 0, 1);
		Hold = FVec();
		if (K > 0 && Load > 0 && Sink > 0)
		{
			// a rut deeper than this load presses is only driven through, not pressed on along the way
			const double Pressed = Sink < Own ? Sink : Own;
			Picked += Ruts.Press(Foot.X, Foot.Y, L.X, L.Y, P.TrackWidth / 2, Pressed, Sd);
			if (Pressed > There)
			{
				// work of pressing a strip of the width of the track, per metre of way
				const double F = P.TrackWidth * K / (N + 1) * (std::pow(Pressed, N + 1) - std::pow(There, N + 1));
				Hold = Ahead * (-F * std::tanh(V / 0.1));
				Compaction += F;
			}
			// up and down in such a rut: the weight on its slope
			const double Rise = (There > Own ? There : Own) - (Behind > Own ? Behind : Own);
			Hold = Hold + Ahead * (Load * Rise / (2 * Way));
		}
		return Sink;
	}

	double FDrive::LinkPhase(int Sd, double X) const
	{
		// in the CAD position a pin lies under the first wheel (X = 0); the lower run goes back when the sprocket turns forward
		return X / P.Pitch + SideAngle[Sd] * P.SprocketTeeth / (2 * Pi);
	}

	void FDrive::Step(double Seconds, const FInput& In, IGround& Ground)
	{
		if (!(Seconds > 0))
		{
			return;
		}
		const int N = static_cast<int>(std::ceil(Clamp(Seconds, 0.0, 0.25) / LongestStep - 1e-9));
		const double Dt = Clamp(Seconds, 0.0, 0.25) / N;
		FInput Now = In;
		MeanAcceleration = MeanSpinRate = FVec();
		for (auto& Row : Hits) { for (FHit& H : Row) { H = FHit(); } }
		for (int K = 0; K < N; ++K)
		{
			for (auto& Row : Hits) { for (FHit& H : Row) { H.Age += Dt; } }
			SubStep(Dt, Now, Ground);
			MeanAcceleration = MeanAcceleration + Acceleration * (1.0 / N);
			MeanSpinRate = MeanSpinRate + SpinRate * (1.0 / N);
			Now.StartTime += Now.StartTime < 0 ? 0 : Dt;
		}
	}

	FVec FDrive::PullAt(const FVec& Point) const
	{
		const FVec R = Point - Centre;
		return Turn.Unrotate({0, 0, -G}) - MeanAcceleration - Cross(MeanSpinRate, R) - Cross(Spin, Cross(Spin, R));
	}

	void FDrive::SubStep(double Dt, const FInput& In, IGround& Ground)
	{
		const double WasSide[2] = {Side[0], Side[1]};
		const FVec WasSpin = Spin;
		double WasRate[2][Stations];
		for (int I = 0; Book && I < 2 * Stations; ++I) { WasRate[I / Stations][I % Stations] = Wheels[I / Stations][I % Stations].Rate; }
		const FVec Speed = Turn.Unrotate(Velocity);
		const FVec Down = Turn.Unrotate({0, 0, -G});
		const double BeltRadius = P.Pitch * P.SprocketTeeth / (2 * Pi);
		const double Pitch = (P.StationX[0] - P.StationX[Stations - 1]) / (Stations - 1);       // of the wheels
		Force = FVec();
		Moment = FVec();
		double Carried[2] = {};
		Traction[0] = Traction[1] = 0;
		Compaction = 0;
		FVec Heading = Turn.Rotate({1, 0, 0});
		Heading.Z = 0;
		Heading = Unit(Heading);

		auto At = [&](const FVec& R) { return Speed + Cross(Spin, R - Centre); };
		// a track that leans far over no longer stands on its wheels but on its edge, see Touch: 0 .. 1
		const FVec Level = Turn.Unrotate({0, 0, 1});       // world Z in the vehicle
		constexpr double Slow = 0.005, Free = 2.0;          // m/s, see Pressed
		const bool bLeans = P.SpotStiffness > 0 && Level.Z < 0.98;
		const double Roll = bLeans ? std::atan2(Level.Y, Level.Z) : 0;
		const bool bLies = bLeans && (Level.Z < 0.17 || std::fabs(Roll) > P.LeanFrom + P.LeanTo);
		auto Lean = [&](double Tilt, bool& bRough)
		{
			const double Off = std::fabs(Roll - Clamp(std::atan(Tilt), -P.LeanFrom, P.LeanFrom));
			const double Nod = Clamp((0.5 - Level.Z) / 0.33, 0, 1), Tips = Clamp((Off - P.LeanFrom) / (P.LeanTo - P.LeanFrom), 0, 1);
			bRough |= Off > 0.2 || Nod > 0;
			return Nod > Tips ? Nod : Tips;
		};

		for (int Sd = 0; Sd < 2; ++Sd)
		{
			const double Y = Sd == 0 ? P.TrackY : -P.TrackY;
			const double Belt = Side[Sd] * BeltRadius;
			double PullX[Stations + 2], PullZ[Stations + 2], Lift[Stations];
			TightTrack(Wheels[Sd], PullX, PullZ, Lift);
			// the track lies still on the ground while the wheels roll over it, so its shear moves on from
			// wheel to wheel, and begins anew at the end that comes down
			double Before[Stations][2];
			for (int I = 0; I < Stations; ++I) { Before[I][0] = Wheels[Sd][I].Slip[0]; Before[I][1] = Wheels[Sd][I].Slip[1]; }
			const double Pass = std::fabs(Belt) / Pitch;
			Push({PullX[0], 0, PullZ[0]}, {P.SprocketX, Y, P.SprocketZ});
			Push({PullX[Stations + 1], 0, PullZ[Stations + 1]}, {P.IdlerX, Y, P.IdlerZ});
			Note(FEnergy::Track, {PullX[0], 0, PullZ[0]}, {P.SprocketX, Y, P.SprocketZ});
			Note(FEnergy::Track, {PullX[Stations + 1], 0, PullZ[Stations + 1]}, {P.IdlerX, Y, P.IdlerZ});
			for (int I = 0; I < Stations; ++I)
			{
				FWheel& W = Wheels[Sd][I];
				const FVec Axle(W.AxleX, Y, W.AxleZ);
				FVec Normal, Point;
				double Tilt = 0, Deep = -1;
				bool bRough = false;
				FVec Hold;
				const double Sunk = W.Sink;
				if (!bLies)
				{
					Deep = Contact(Ground, Position + Turn.Rotate(Axle - Centre), P.WheelZ, 0.3, 0.3, Normal, Point, Tilt, bRough) + RestSag[I];
					Deep -= bLeans ? Lean(Tilt, bRough) * P.WheelZ : 0;
					Settle(Ground, Sd, Point, Heading, W.Load, Dt, W.Sink, W.Soil, Hold, W.Picked);
				}
				W.Sink = bRough && W.Deep > 0 && W.Sink < Sunk ? Sunk : W.Sink;
				Deep -= W.Sink;
				const FVec N = Turn.Unrotate(Normal);
				const FVec Foot = Axle - N * P.WheelZ;
				FVec V = At(Foot);
				V.Z += W.Rate;
				// what the force moves, for its vertical part acts on the axle
				const FVec Va = At(Axle);
				Deep = Pressed(W.Deep, Deep, N.X * V.X + N.Y * V.Y + N.Z * (Va.Z + W.Rate) + (W.Sink - Sunk) / Dt, Dt, !bRough ? Free : W.Load < 0.1 * P.Mass * G ? Slow : 0);
				W.Deep = Deep;

				double Load = 0, Loosely = 0;
				FVec Grip;
				Meet(Sd, I, I, Deep > 0 ? -Dot(V, N) : 0);
				if (Deep > 0)
				{
					Load = P.WheelStiffness * Deep - P.WheelDamping * Dot(V, N);
					Load = Load > 0 ? Load : 0;
				}
				if (Load > 0)
				{
					// grip: a spring along and across the track that starts to slide at the friction limit
					const FVec Along = Unit(FVec(1, 0, 0) - N * N.X);
					const FVec Across = Cross(N, Along);
					const double Slide[2] = {Dot(V, Along) - Belt, Dot(V, Across)};
					const double Skew = P.FrictionLat[W.Soil] / P.FrictionLong[W.Soil];
					const double Stuck = P.Cohesion[W.Soil] * P.TrackWidth * P.PatchLength;
					// the soil that lies on the side to which it is pushed; while it is not pushed there is no force either, so this comes and goes smoothly
					const double Pushed = Clamp(W.Slip[1] / P.ShearLength[W.Soil], -1, 1);
					const double Heap = Pushed > 0 ? Pushed * W.Bank[0] : -Pushed * W.Bank[1];
					const double Wall = P.WallForce(W.Soil, W.Sink, Heap) * Pitch;
					const double Limit[2] = {P.FrictionLong[W.Soil] * Load + Stuck, P.FrictionLat[W.Soil] * Load + Skew * Stuck + Wall};
					const int From = Belt >= 0 ? I - 1 : I + 1;
					for (int K = 0; K < 2; ++K)
					{
						const double Came = From >= 0 && From < Stations ? Before[From][K] : 0;
						W.Slip[K] += (Slide[K] - Pass * (Before[I][K] - Came)) * Dt;
					}
					const double Reach = P.ShearLength[W.Soil];
					double J = std::sqrt(W.Slip[0] * W.Slip[0] + W.Slip[1] * W.Slip[1]);
					if (J > 5 * Reach)
					{
						W.Slip[0] *= 5 * Reach / J;
						W.Slip[1] *= 5 * Reach / J;
						J = 5 * Reach;
					}
					const double Loose = std::exp(-J / Reach), Share = J > 1e-9 ? (1 - Loose) / J : 1 / Reach;
					double F[2], Over = 0;
					for (int K = 0; K < 2; ++K)
					{
						F[K] = -Limit[K] * Share * W.Slip[K] - P.ShearDamping * Loose * Slide[K];
						Over += (F[K] / Limit[K]) * (F[K] / Limit[K]);
					}
					if (Over > 1)
					{
						F[0] /= std::sqrt(Over);
						F[1] /= std::sqrt(Over);
					}
					// sideways it pushes the soil before it, each wheel for the length of track that it holds down
					W.Side += Slide[1] * Dt;
					W.Way += std::fabs(Slide[0] + Belt) * Dt;
					if (std::fabs(W.Side) > 0.01 || W.Way > 0.25)
					{
						const int Out = W.Side > 0 ? 1 : -1;
						// where the wheels before it have been already there is nothing to push but what this one stands deeper: the front of the
						// track goes inwards in a turn, the rear comes back and pushes only from the old edge on
						const double Fresh = W.Sink - Ruts.Ahead(Point.X, Point.Y, Heading.X, Heading.Y, P.TrackWidth / 2, Pitch, Out);
						const double Aside = std::fabs(W.Side), New = Fresh > 0 ? Aside * Fresh * Pitch * TigerPrint::UpShare(W.Soil, W.Sink) : 0;
						// loose soil that it meets goes along; only the first wheel rolls onto a pile, and packs most of it
						const bool bFirst = I == (Belt < 0 ? Stations - 1 : 0);
						const double Old = W.Picked * (bFirst ? Aside / (Aside + W.Way + 1e-9) : 1);
						if (New + Old > 1e-5)      // a hundredth of a litre
						{
							Ruts.Shove(Point.X, Point.Y, Heading.X, Heading.Y, P.TrackWidth / 2, Pitch, Out, New + Old, TigerPrint::HeapSlope);
						}
						W.Side = W.Way = W.Picked = 0;
						for (int To = 0; To < 2; ++To) { W.Beside[To] = Ruts.Bank(Point.X, Point.Y, Heading.X, Heading.Y, P.TrackWidth / 2, Pitch, To == 0 ? 1 : -1); }
					}
					if (W.Sink > 0)
					{
						// over half a wheel's length of way
						const double New = Clamp((std::fabs(Slide[0] + Belt) + std::fabs(Slide[1])) * Dt / (0.5 * Pitch), 0, 1);
						for (int To = 0; To < 2; ++To) { W.Bank[To] += (W.Beside[To] - W.Bank[To]) * New; }
					}
					Loosely = std::sqrt(Slide[0] * Slide[0] + Slide[1] * Slide[1]) * (1 - Loose);
					// behind the last wheel the links leave the ground: what they leave is what one sees
					const bool bTurns = std::fabs(Belt) > 0.02;
					if (I == (Belt >= 0 ? Stations - 1 : 0) && W.Sink > 0 && (bTurns || std::fabs(Slide[0]) + std::fabs(Slide[1]) > 0.05))
					{
						const double Behind = bTurns ? TigerPrint::KeepSlip(-Slide[0] / Belt) : 0;
						Ruts.Mark(Point.X, Point.Y, Heading.X, Heading.Y, P.TrackWidth / 2, LinkPhase(Sd, Foot.X), P.Pitch * (1 - Behind), Behind,
							!bTurns || std::fabs(Slide[1]) > 0.5 * std::fabs(Belt), Sd);
					}
					Traction[Sd] += F[0];
					W.Grip = F[0];
					W.Across = F[1];
					Grip = Along * F[0] + Across * F[1];
				}
				else
				{
					W.Grip = W.Across = 0;
					if (Deep < -0.02) { W.Slip[0] = W.Slip[1] = 0; }       // not when it only bounces
				}
				W.Pull += (W.Grip - W.Pull) * Dt / (Dt + 0.03);
				W.Slide += (Loosely - W.Slide) * Dt / (Dt + 0.02);
				W.Load = Load;
				Carried[Sd] += Load;
				const FVec Total = N * Load + Grip;
				const FVec Held = Turn.Unrotate(Hold);
				Push({Total.X + Held.X, Total.Y + Held.Y, 0}, Foot);       // the arm carries it over; the vertical part goes through the bar
				if (Book)
				{
					Note(FEnergy::Wheel, {N.X * Load, N.Y * Load, 0}, Foot);
					Note(FEnergy::Wheel, Sd, I, N.Z * Load);
					Note(FEnergy::Ground, {Grip.X, Grip.Y, 0}, Foot);
					Note(FEnergy::Ground, Sd, I, Grip.Z);
					Note(FEnergy::Soil, {Held.X, Held.Y, 0}, Foot);
					Book->Held[FEnergy::Wheel] += Deep > 0 ? 0.5 * P.WheelStiffness * Deep * Deep : 0;
				}

				// torsion bar, stop, shock absorber
				const double Angle = P.ArmAngle + (P.PivotX[Sd][I] < P.StationX[I] ? W.Arm : -W.Arm);
				const double Lever = P.ArmLength * std::cos(Angle);
				double Spring = (Preload[I] + P.BarRate[I] * (P.ArmAngle - Angle)) / Lever;
				Spring += P.ArmFriction * std::tanh(W.Rate / 0.02);
				if (I == 0 || I == Stations - 1)
				{
					Spring += W.Rate < 0 ? P.DamperRebound * W.Rate : 0;
					Spring += W.Rise > P.BumpTravel ? P.BumpStiffness * (W.Rise - P.BumpTravel) : 0;
				}
				Spring += W.Rise > P.MaxTravel[I] ? P.MaxStiffness * (W.Rise - P.MaxTravel[I]) : 0;
				Push({PullX[I + 1], 0, Spring - Lift[I]}, Axle);
				if (Book)
				{
					const double Turned = P.ArmAngle - Angle, Bar = (Preload[I] + P.BarRate[I] * Turned) / Lever;
					const double Rub = P.ArmFriction * std::tanh(W.Rate / 0.02) + ((I == 0 || I == Stations - 1) && W.Rate < 0 ? P.DamperRebound * W.Rate : 0);
					const double Parts[3] = {Bar, Rub, Spring - Bar - Rub};
					const int To[3] = {FEnergy::Bar, FEnergy::Damper, FEnergy::Stop};
					for (int K = 0; K < 3; ++K) { Note(To[K], {0, 0, Parts[K]}, Axle); Note(To[K], Sd, I, -Parts[K]); }
					Note(FEnergy::Track, {PullX[I + 1], 0, -Lift[I]}, Axle);
					Note(FEnergy::Track, Sd, I, PullZ[I + 1] + Lift[I]);
					const double Bump = (I == 0 || I == Stations - 1) && W.Rise > P.BumpTravel ? W.Rise - P.BumpTravel : 0, Most = W.Rise > P.MaxTravel[I] ? W.Rise - P.MaxTravel[I] : 0;
					Book->Held[FEnergy::Bar] += Preload[I] * Turned + 0.5 * P.BarRate[I] * Turned * Turned;
					Book->Held[FEnergy::Stop] += 0.5 * P.BumpStiffness * Bump * Bump + 0.5 * P.MaxStiffness * Most * Most;
				}

				const FVec R = Axle - Centre;
				const double Carrier = Acceleration.Z + SpinRate.X * R.Y - SpinRate.Y * R.X;
				W.Rate += ((Total.Z + PullZ[I + 1] + Lift[I] - Spring) / P.Unsprung + Down.Z - Carrier) * Dt;
				W.Rate = Clamp(W.Rate, -15, 15);
				const double Low = P.ArmLength * (std::sin(P.ArmAngle) - 0.95), High = P.ArmLength * (std::sin(P.ArmAngle) + 0.8);
				W.Rise = Clamp(W.Rise + W.Rate * Dt, Low, High);
				if ((W.Rise <= Low && W.Rate < 0) || (W.Rise >= High && W.Rate > 0)) { W.Rate = 0; }
				const double Now = std::asin(Clamp(std::sin(P.ArmAngle) - W.Rise / P.ArmLength, -0.99, 0.99));
				const double Lead = P.PivotX[Sd][I] < P.StationX[I] ? 1.0 : -1.0;
				W.Arm = Lead * (Now - P.ArmAngle);
				W.AxleX = P.PivotX[Sd][I] + Lead * P.ArmLength * std::cos(Now);
				W.AxleZ = P.WheelZ + W.Rise;
			}

			// the track in front of the first and behind the last wheel: sprocket, idler and two places between
			const FWheel& First = Wheels[Sd][0];
			const FWheel& Last = Wheels[Sd][Stations - 1];
			const double Outer = P.SprocketRadius + P.Grouser, OuterIdler = P.IdlerRadius + P.Grouser;
			for (int K = 0; K < 6; ++K)
			{
				const bool bFront = K < 3;
				const double T = (K % 3) / 3.0;          // 0: at the end wheel of the hull, else on the way to the road wheel
				const double Ex = bFront ? P.SprocketX : P.IdlerX, Ez = bFront ? P.SprocketZ : P.IdlerZ, Er = bFront ? Outer : OuterIdler;
				const FWheel& Road = bFront ? First : Last;
				// a circle that rolls between the two along their common tangent
				const FVec Mid(Ex + (Road.AxleX - Ex) * T, Y, Ez + (Road.AxleZ - Ez) * T);
				const double Radius = Er + (P.WheelZ - Er) * T;
				FVec Normal, Point;
				double Tilt = 0, Deep = -1;
				bool bRough = false;
				if (!bLies)
				{
					Deep = Contact(Ground, Position + Turn.Rotate(Mid - Centre), Radius, 0.36, K % 3 == 0 ? Radius : 0.36, Normal, Point, Tilt, bRough);
					Deep -= bLeans ? Lean(Tilt, bRough) * Radius : 0;
				}
				int Soil = 0;
				FVec Hold;
				if (Deep <= 0)
				{
					NoseDeep[Sd][K] = 0;
					NoseSink[Sd][K] = Ruts.Depth(Point.X, Point.Y);
					NoseLoad[Sd][K] = 0;
					Meet(Sd, 0, Stations + K, 0);
					continue;
				}
				const double Sunk = NoseSink[Sd][K];
				Deep -= Settle(Ground, Sd, Point, Heading, NoseLoad[Sd][K], Dt, NoseSink[Sd][K], Soil, Hold, Wheels[Sd][bFront ? 0 : Stations - 1].Picked);
				const FVec N = Turn.Unrotate(Normal);
				const FVec Foot = Mid - N * Radius;
				const FVec V = At(Foot);
				Deep = Pressed(NoseDeep[Sd][K], Deep, Dot(V, N) + (NoseSink[Sd][K] - Sunk) / Dt, Dt, !bRough ? Free : NoseLoad[Sd][K] < 0.1 * P.Mass * G ? Slow : 0);
				NoseDeep[Sd][K] = Deep;
				if (Deep <= 0)
				{
					NoseLoad[Sd][K] = 0;
					Meet(Sd, 0, Stations + K, 0);
					continue;
				}
				Meet(Sd, bFront ? Stations : Stations + 1, Stations + K, -Dot(V, N));
				double Load = P.BeltStiffness * Deep - P.BeltDamping * Dot(V, N);
				Load = Load > 0 ? Load : 0;
				NoseLoad[Sd][K] = Load;
				const FVec Along = Unit(FVec(1, 0, 0) - N * N.X);
				const FVec Across = Cross(N, Along);
				const double A = Dot(V, Along) - Belt, B = Dot(V, Across);
				const double Size = std::sqrt(A * A + B * B + 0.04);
				const double Fa = -P.FrictionLong[Soil] * Load * A / Size, Fb = -P.FrictionLat[Soil] * Load * B / Size;
				Traction[Sd] += Fa;
				Carried[Sd] += Load;
				Push(N * Load + Along * Fa + Across * Fb + Turn.Unrotate(Hold), Foot);
				if (Book)
				{
					Note(FEnergy::End, N * Load, Foot);
					Note(FEnergy::Ground, Along * Fa + Across * Fb, Foot);
					Note(FEnergy::Soil, Turn.Unrotate(Hold), Foot);
					Book->Held[FEnergy::End] += 0.5 * P.BeltStiffness * Deep * Deep;
				}
			}
		}

		Touch(Dt, In, Ground, Speed);

		if (Length(In.GunForce) > 0)
		{
			Push(In.GunForce, In.GunPoint);
			Note(FEnergy::Other, In.GunForce, In.GunPoint);
		}

		// The turret: what gravity and the motion of the hull do to a centre of gravity beside the axis. The
		// mass is part of the vehicle at 0 deg, so the hull feels only the shift from there.
		{
			const double Az = Turret.Angle + In.HandAngle, C = std::cos(Az), S = std::sin(Az);
			const FVec Now(C * P.TurretOffset[0] - S * P.TurretOffset[1], S * P.TurretOffset[0] + C * P.TurretOffset[1], 0);
			const FVec Pull = (Down - Acceleration) * P.TurretMass;
			const double Load = Now.X * Pull.Y - Now.Y * Pull.X - P.TurretInertia * SpinRate.Z;
			const double Was = Turret.Rate;
			TurretTorque = Turret.Step(P, Dt, Crank, In, Load);
			Moment = Moment + Cross(Now - FVec(P.TurretOffset[0], P.TurretOffset[1], 0), Pull);
			Moment.Z -= P.TurretInertia * (Turret.Rate - Was) / Dt;
			if (Book)
			{
				Book->Did[FEnergy::Other].Moment = Book->Did[FEnergy::Other].Moment + Cross(Now - FVec(P.TurretOffset[0], P.TurretOffset[1], 0), Pull)
					- FVec(0, 0, P.TurretInertia * (Turret.Rate - Was) / Dt);
			}
		}

		Drivetrain(Dt, In, Carried);

		// the wheels hang on the hull sideways and lengthwise but not vertically
		Acceleration = {Force.X / P.Mass + Down.X, Force.Y / P.Mass + Down.Y, Force.Z / SprungMass + Down.Z};
		const FVec H(Inertia.X * Spin.X, Inertia.Y * Spin.Y, Inertia.Z * Spin.Z);
		const FVec Gyro = Cross(Spin, H);
		SpinRate = {(Moment.X - Gyro.X) / Inertia.X, (Moment.Y - Gyro.Y) / Inertia.Y, (Moment.Z - Gyro.Z) / Inertia.Z};
		Velocity = Velocity + Turn.Rotate(Acceleration) * Dt;
		Spin = Spin + SpinRate * Dt;
		Position = Position + Velocity * Dt;
		const FQuatD Q = Turn;
		const double Hx = Spin.X * Dt / 2, Hy = Spin.Y * Dt / 2, Hz = Spin.Z * Dt / 2;
		Turn = {Q.W - Q.X * Hx - Q.Y * Hy - Q.Z * Hz, Q.X + Q.W * Hx + Q.Y * Hz - Q.Z * Hy,
			Q.Y + Q.W * Hy + Q.Z * Hx - Q.X * Hz, Q.Z + Q.W * Hz + Q.X * Hy - Q.Y * Hx};
		const double L = std::sqrt(Turn.W * Turn.W + Turn.X * Turn.X + Turn.Y * Turn.Y + Turn.Z * Turn.Z);
		Turn = {Turn.W / L, Turn.X / L, Turn.Y / L, Turn.Z / L};

		if (Book) { Enter(Dt, Speed, WasSpin, WasRate, WasSide, Down); }

		Shake = Shake + (Acceleration - Shake) * (Dt / (Dt + 0.003));
		Slope += (Turn.Rotate({1, 0, 0}).Z - Slope) * Dt / 0.4;
		SoilDrag += (Compaction * std::fabs(std::tanh(ForwardSpeed() / 0.1)) - SoilDrag) * Dt / 0.8;
		CrankAngle += Crank * Dt;
		SideAngle[0] += Side[0] * Dt;
		SideAngle[1] += Side[1] * Dt;
	}

	// --------------------------------------------------------- drivetrain ----

	double FDrive::Curve(double Rpm) const
	{
		const int N = static_cast<int>(P.CurveCount);
		if (Rpm <= P.CurveRpm[0])
		{
			return P.CurveNm[0] * Clamp(Rpm / P.CurveRpm[0], 0, 1);
		}
		for (int K = 1; K < N; ++K)
		{
			if (Rpm <= P.CurveRpm[K])
			{
				const double T = (Rpm - P.CurveRpm[K - 1]) / (P.CurveRpm[K] - P.CurveRpm[K - 1]);
				return P.CurveNm[K - 1] + (P.CurveNm[K] - P.CurveNm[K - 1]) * T;
			}
		}
		return P.CurveNm[N - 1];
	}

	static int HandLevel(int Level) { return Level < EngineStartHand::Levels ? Level : EngineStartHand::Levels - 1; }

	bool StartCatches(int Level) { return Level < 0 || EngineStartHand::Release[HandLevel(Level)] >= 0; }

	double StartSeconds(int Level)
	{
		namespace H = EngineStartHand;
		if (Level < 0)
		{
			return (EngineStart::Count - 1) * EngineStart::Step;
		}
		if (StartCatches(Level))
		{
			return H::Release[HandLevel(Level)] + 2;      // it idles
		}
		int Last = H::Count - 1;
		while (Last > 0 && H::Rpm[HandLevel(Level)][Last] <= 0)
		{
			--Last;
		}
		const double Stands = (Last + 1) * H::Step;
		return Stands > 1.1 ? Stands : 1.1;               // the men see that it does not run
	}

	/** When the starter is let go, the engine turns by itself; never for a start that fails. */
	static double StartRelease(int Level)
	{
		return Level < 0 ? EngineStart::Release : StartCatches(Level) ? static_cast<double>(EngineStartHand::Release[HandLevel(Level)]) : 1e9;
	}

	static double StartRpm(double Time, int Level)
	{
		const float* Rpm = Level < 0 ? EngineStart::Rpm : EngineStartHand::Rpm[HandLevel(Level)];
		const int Count = Level < 0 ? EngineStart::Count : EngineStartHand::Count;
		const double At = Clamp(Time / (Level < 0 ? EngineStart::Step : EngineStartHand::Step), 0, Count - 1);
		const int K = At < Count - 2 ? static_cast<int>(At) : Count - 2;
		return Rpm[K] + (Rpm[K + 1] - Rpm[K]) * (At - K);
	}

	double FDrive::FanTorque(double Rpm, int FanStage) const
	{
		const double Turns = Rpm / P.FanRefRpm;
		return Rpm > 10 && FanStage > 0 ? P.FanPower[FanStage == 2 ? 1 : 0] * Turns * Turns * Turns / (Rpm / ToRpm) : 0;
	}

	double FDrive::FuelToTurn(double Rpm, int FanStage, double ColdDrag) const
	{
		const double Loss = P.EngineFriction + P.EngineFrictionPerRpm * Rpm;
		return (Loss + FanTorque(Rpm, FanStage) + ColdDrag) / (Curve(Rpm) + Loss);
	}

	void FDrive::Drivetrain(double Dt, const FInput& In, const double Roll[2])
	{
		const int Gear = In.Gear < -4 ? -4 : In.Gear > 8 ? 8 : In.Gear;
		const int Steer = In.Steer < 0 || In.Steer > 4 ? 0 : In.Steer;
		const double Gears = P.GearRatio[Gear + 4];
		const double Ratio[2] = {Gears * P.MainPerSide[0], Gears * P.MainPerSide[1]};      // input shaft over each sprocket
		const double Rpm = Crank * ToRpm;
		const double InputRpm = (Ratio[0] * Side[0] + Ratio[1] * Side[1]) * ToRpm;

		// the driver's foot on the clutch
		// in neutral the foot comes off gently: the clutch only has to turn the shafts of the gearbox up to the engine
		double Want = Gear == 0 && !In.bShifting ? 1 : 0;
		if (Gear != 0 && !In.bShifting && In.bIgnition && In.StartTime < 0)
		{
			const double Bite = Clamp((Rpm - P.BiteRpm) / (P.FullRpm - P.BiteRpm), 0, 1);
			Want = In.Throttle > 0.02 ? Bite * Bite : 0;
			// with the foot off the throttle the clutch opens before the engine has to pull at idling speed
			const double Rolling = Clamp((InputRpm - (In.Throttle > 0.02 ? P.BiteRpm - 50 : P.IdleRpm + 100)) / 100, 0, 1);
			Want = Want > Rolling ? Want : Rolling;
		}
		Clutch = Clutch < 0 ? Want : Clutch + Clamp(Want - Clutch, -Dt / 0.1, Dt / (Gear == 0 ? 1.5 : 0.4));

		// engine: throttle, governor, idling; while shifting the driver matches the speed of the next gear
		const double Loss = P.EngineFriction + P.EngineFrictionPerRpm * Rpm;
		// besides the friction in the torque curve; Fuel stays the part of the full curve, so the heat of the engine counts these once
		const double Aux = FanTorque(Rpm, In.FanStage) + In.ColdDrag;
		const double Full = Curve(Rpm);
		const double Hold = (Loss + Aux) / (Full + Loss);
		double Throttle = Clamp(In.Throttle, 0, 1);
		if (In.bShifting)
		{
			const double Target = Gear != 0 ? Clamp(InputRpm, P.IdleRpm, P.GovernorRpm) : P.IdleRpm;
			Throttle = Clamp(Hold + (Target - Rpm) / 200, 0, 1);
		}
		const double Idle = Clamp(Hold + (P.IdleRpm - Rpm) / 150, 0, 1);
		Throttle = Throttle > Idle ? Throttle : Idle;
		Throttle *= Clamp((P.GovernorRpm + 100 - Rpm) / 100, 0, 1);
		if (!In.bIgnition)
		{
			Throttle = 0;
		}
		if (In.StartTime >= 0)
		{
			// the crank follows the calculated start; what the starter does not turn, the fuel does
			const double Then = StartRpm(In.StartTime + Dt, In.StartLevel) / ToRpm;
			Throttle = In.StartTime < StartRelease(In.StartLevel) ? 0 : Clamp((P.EngineInertia * (Then - Crank) / Dt + Loss + Aux) / (Full + Loss), 0, 1);
			EngineTorque = P.EngineInertia * (Then - Crank) / Dt;
		}
		else
		{
			EngineTorque = Throttle * (Full + Loss) - Loss - Aux;
		}
		Fuel = Throttle;

		// steering clutches: the old pair opens at once, the new one fills
		if (Steer != SteerNow)
		{
			SteerNow = Steer;
			SteerGrip = 0;
			Lambda[1] = 0;
		}
		// a pull at an emergency lever takes the oil pressure from all clutches of the steering gear (D 656/23 p. 28), and
		// without the engine there is none: the halves of the gear then turn as in a differential
		if (In.SideBrake[0] > 0.05 || In.SideBrake[1] > 0.05 || Rpm < 300)
		{
			SteerGrip = 0;
			Lambda[1] = 0;
		}
		else
		{
			SteerGrip = Clamp(SteerGrip + Dt / P.SteerTime, 0, 1);
		}

		// inertia of crank, left and right side, coupled by the differential parts
		const double Jd = P.DeltaInertia * P.OutPerSprocket * P.OutPerSprocket / 4, Ji = P.InputInertia, Jm = P.MainInertia;
		auto J = [&](int K, int L)
		{
			return Jm * P.MainPerSide[K] * P.MainPerSide[L] + Ji * Ratio[K] * Ratio[L] + (K == L ? P.SideInertia + Jd : -Jd);
		};
		const double Det = J(0, 0) * J(1, 1) - J(0, 1) * J(0, 1);
		const double Ie = 1 / P.EngineInertia, Il = J(1, 1) / Det, Ir = J(0, 0) / Det, Ib = -J(0, 1) / Det;
		const double BeltRadius = P.Pitch * P.SprocketTeeth / (2 * Pi);
		const double T[3] = {(EngineTorque - TurretTorque) * Dt, -Traction[0] * BeltRadius * Dt, -Traction[1] * BeltRadius * Dt};
		double W[3] = {Crank + Ie * T[0], Side[0] + Il * T[1] + Ib * T[2], Side[1] + Ib * T[1] + Ir * T[2]};

		// clutches and brakes as limited constraints between the three speeds
		const double* S = P.SupportPerSide;
		const double Rows[4][3] = {{1, -Ratio[0], -Ratio[1]}, {-P.SteerRatio[Steer], S[0], S[1]}, {0, 1, 0}, {0, 0, 1}};
		const double SteerMost = P.SteerCapacity * SteerGrip * std::fabs(P.OutPerSprocket / (S[0] - S[1]));
		double Fast = 0;
		Braking = Clamp(In.Brake, 0, 1);
		if (In.bHold && Gear != 0)
		{
			const double Way = Gear > 0 ? 1 : -1;
			const double Uphill = P.Mass * G * Slope * Way, Pull = P.ClutchCapacity * Clutch * std::fabs(Ratio[0] + Ratio[1]) / BeltRadius;
			if (Uphill > 0.01 * P.Mass * G && Pull < Uphill && ForwardSpeed() * Way < 0.02)
			{
				Braking = 1;                       // the foot is ready before the vehicle stands
			}
			// too fast for the gear; during a shift the speed goes with the new gear, which is not in yet
			Fast = In.bShifting ? 0 : Clamp((std::fabs(InputRpm) - P.GovernorRpm - 80) / 250, 0, 1);
		}
		SlowBrake += Clamp(Fast - SlowBrake, -Dt / 0.2, Dt / 0.4);       // a foot, as fast as the one of the brake key
		Braking = Braking > SlowBrake ? Braking : SlowBrake;
		for (int K = 0; K < 2; ++K)
		{
			BrakeOn[K] = Clamp(Braking + In.HandBrake + In.SideBrake[K], 0, 1);      // they pull at the same lever of the brake
		}
		const double Most[4] = {Gear != 0 && !In.bShifting ? P.ClutchCapacity * Clutch * Dt : 0, SteerMost * Dt,
			(P.BrakeCapacity * BrakeOn[0] + P.Rolling * Roll[0] * BeltRadius) * Dt + P.GearLoss * std::fabs(Lambda[0] * Ratio[0]),
			(P.BrakeCapacity * BrakeOn[1] + P.Rolling * Roll[1] * BeltRadius) * Dt + P.GearLoss * std::fabs(Lambda[0] * Ratio[1])};
		double Back[4][3], Mass[4];
		for (int K = 0; K < 4; ++K)
		{
			const double* R = Rows[K];
			Back[K][0] = Ie * R[0];
			Back[K][1] = Il * R[1] + Ib * R[2];
			Back[K][2] = Ib * R[1] + Ir * R[2];
			Mass[K] = 1 / (R[0] * Back[K][0] + R[1] * Back[K][1] + R[2] * Back[K][2]);
			Lambda[K] = Clamp(Lambda[K], -Most[K], Most[K]);
			for (int L = 0; L < 3; ++L) { W[L] += Back[K][L] * Lambda[K]; }
		}
		for (int Pass = 0; Pass < 20; ++Pass)
		{
			for (int K = 0; K < 4; ++K)
			{
				const double* R = Rows[K];
				const double Old = Lambda[K];
				Lambda[K] = Clamp(Old - Mass[K] * (R[0] * W[0] + R[1] * W[1] + R[2] * W[2]), -Most[K], Most[K]);
				for (int L = 0; L < 3; ++L) { W[L] += Back[K][L] * (Lambda[K] - Old); }
			}
		}
		const double WasTurning = 0.5 * (P.EngineInertia * Crank * Crank + J(0, 0) * Side[0] * Side[0] + 2 * J(0, 1) * Side[0] * Side[1] + J(1, 1) * Side[1] * Side[1]);
		const double Mid[3] = {0.5 * (Crank + (W[0] > 0 ? W[0] : 0)), 0.5 * (Side[0] + W[1]), 0.5 * (Side[1] + W[2])};
		Crank = W[0] > 0 ? W[0] : 0;
		Side[0] = W[1];
		Side[1] = W[2];
		if (Book)
		{
			Book->Turning = 0.5 * (P.EngineInertia * Crank * Crank + J(0, 0) * Side[0] * Side[0] + 2 * J(0, 1) * Side[0] * Side[1] + J(1, 1) * Side[1] * Side[1]);
			Book->Engine += EngineTorque * Mid[0] * Dt;
			Book->Drive += WasTurning - Book->Turning + (EngineTorque * Mid[0] - BeltRadius * (Traction[0] * Mid[1] + Traction[1] * Mid[2])) * Dt;
		}
	}

	int FDrive::ChooseGear(int Gear, const FInput& In) const
	{
		if (Gear < 1 || Gear > 8 || In.bShifting)
		{
			return Gear;
		}
		const double Radius = P.Pitch * P.SprocketTeeth / (2 * Pi);
		const double Resist = P.Mass * G * (Slope + P.Rolling) + SoilDrag, Speed = ForwardSpeed();
		const double Later = Speed - Resist / P.Mass * 0.9;       // after a shift without drive; downhill it gets faster
		const bool bPulling = In.Throttle > 0.3 && In.Brake < 0.05;
		const double Foot = bPulling ? Clamp(In.Throttle, 0, 1) : 1;      // what the engine gives now, or could give when moving off
		auto Ratio = [&](int K) { return P.GearRatio[K + 4] * (P.MainPerSide[0] + P.MainPerSide[1]); };
		auto RpmAt = [&](int K, double V) { return V / Radius * Ratio(K) * ToRpm; };
		auto Pull = [&](int K, double Rpm)
		{
			const double Loss = P.EngineFriction + P.EngineFrictionPerRpm * Rpm;
			const double Torque = Foot * (Curve(Rpm) + Loss) - Loss - FanTorque(Rpm, In.FanStage) - In.ColdDrag;
			return Torque * Ratio(K) / Radius;
		};
		// can move off in this gear, the clutch slipping up to about 1300 rpm
		auto Starts = [&](int K) { return K <= 3 && Pull(K, 1300) > 1.3 * Resist + 2.0 * P.Mass; };
		const double Rpm = RpmAt(Gear, Speed);
		if (bPulling && Gear < 8 && Rpm > 2400 && Clutch > 0.9 && Slope > -0.12)       // steep down: keep the engine braking
		{
			const double Next = RpmAt(Gear + 1, Later);
			// below 500 the vehicle has almost stopped during the shift
			return Starts(Gear + 1) || (Next > 500 && Pull(Gear + 1, Next > 1300 ? Next : 1300) > 1.2 * Resist) ? Gear + 1 : Gear;
		}
		const bool bWeak = bPulling && Rpm < 2200 && Pull(Gear, Rpm > 1000 ? Rpm : 1000) < 1.05 * Resist;
		if (Gear > 1 && !Starts(Gear) && (Rpm < 1200 || bWeak))
		{
			int Best = Gear;
			for (int K = Gear - 1; K >= 1; --K)
			{
				const double Next = RpmAt(K, Later);
				if (Next > 2400) { break; }
				Best = K;
				if (Starts(K) || (Next > 1300 && Pull(K, Next) > 1.3 * Resist)) { break; }
			}
			return Best;
		}
		return Gear;
	}

	// ------------------------------------------------------------- turret ----

	double FTurret::Step(const FParams& P, double Dt, double Crank, const FInput& In, double Load)
	{
		// the barrel against the air cleaners, the exhausts and so on when it is too low to pass over them
		Load += P.GunStop * P.WayOut(Angle + In.HandAngle, In.Elevation);

		// the cone clutch takes the shafts along, or they run down
		if (In.bTurretDrive)
		{
			const double Most = P.IdleRpm / ToRpm / P.TurretClutchTime * Dt;
			Shaft += Clamp(Crank - Shaft, -Most, Most);
		}
		else
		{
			Shaft -= Shaft * Dt / P.TurretRunDown;
		}
		ShaftAngle += Shaft * Dt;

		// the foot plate moves the ring of the pump
		Stroke += Clamp((Clamp(In.Traverse, -1, 1) - Stroke) / P.PedalTime, -P.StrokeRate, P.StrokeRate) * Dt;

		// Seen from the oil motor: its flow and that of the leakage and the safety valve are what the pump gives.
		const double N = P.TraverseRatio, Vm = P.MotorVolume / (2 * Pi), Vp = P.PumpVolume / (2 * Pi) * Stroke;
		const double Flow = Vp * Shaft * P.PumpRatio, W0 = Rate * N;
		const double Rub = std::fabs(W0) * P.WormRadius * std::sqrt(1 + P.WormTan * P.WormTan);
		const double Mu = P.WormMu[0] + (P.WormMu[1] - P.WormMu[0]) * std::exp(-Rub / P.WormMu[2]);
		// worm driving the wheel, and driven by it: motor torque over that without friction
		const double Drives = (1 + Mu / P.WormTan) / (1 - Mu * P.WormTan), Driven = (1 - Mu / P.WormTan) / (1 + Mu * P.WormTan);

		// speed after this step if it turns towards S, with the pressure of that speed
		auto Turning = [&](double S, double& OutPressure, double& OutRelief)
		{
			double W = W0;
			for (const double Factor : {Drives, Driven})
			{
				const double J = P.WormInertia + Factor * P.TurretInertia / (N * N);
				const double Drag = S * P.WormFriction + Factor * (S * P.TurretFriction - Load) / N;
				for (const double Set : {0.0, 1.0, -1.0})            // valves shut, open to one side, to the other
				{
					const double Leak = P.OilLeak + (Set != 0 ? P.ReliefGain : 0), Q = Flow + Set * P.ReliefGain * P.ReliefPressure;
					// the motor loses torque when it drives; as a pump it holds back more than the pressure alone
					const double Eta = (Flow - Vm * W0) * S >= 0 ? P.OilEfficiency : 1 / P.OilEfficiency;
					W = (J * W0 + Dt * (Eta * Vm * Q / Leak - Drag)) / (J + Dt * (Eta * Vm * Vm / Leak + P.WormViscous));
					OutPressure = (Q - Vm * W) / Leak;
					OutRelief = Set != 0 ? P.ReliefGain * (OutPressure - Set * P.ReliefPressure) : 0;
					if (Set == 0 ? std::fabs(OutPressure) <= P.ReliefPressure : OutPressure * Set > P.ReliefPressure) { break; }
				}
				const double OnPinion = P.TurretInertia * (W - W0) / (N * Dt) + S * P.TurretFriction - Load;
				if (Factor == Drives && OnPinion * S >= 0) { break; }
			}
			return W;
		};

		double W = 0;
		if (W0 != 0)
		{
			W = Turning(W0 > 0 ? 1 : -1, Pressure, Relief);
		}
		else
		{
			for (const double S : {1.0, -1.0})
			{
				W = Turning(S, Pressure, Relief);
				if (W * S > 0) { break; }
				W = 0;
			}
		}
		if (W * W0 < 0 || W == 0)                      // it comes to rest; the friction holds it or not in the next step
		{
			W = 0;
			Relief = 0;
			Pressure = Flow / P.OilLeak;
			if (std::fabs(Pressure) > P.ReliefPressure)
			{
				const double S = Pressure > 0 ? 1 : -1;
				Pressure = (Flow + S * P.ReliefGain * P.ReliefPressure) / (P.OilLeak + P.ReliefGain);
				Relief = P.ReliefGain * (Pressure - S * P.ReliefPressure);
			}
		}
		Rate = W / N;
		Angle += Rate * Dt;
		// the turret can also drive the pump, but that hardly turns the engine
		const double Torque = Pressure * Vp * P.PumpRatio;
		return In.bTurretDrive ? (Torque > 0 ? Torque / P.OilEfficiency : Torque * P.OilEfficiency) : 0;
	}

	// -------------------------------------------------------- track shape ----

	void FDrive::GroundUnder(int InSide, IGround& Ground, FProfile& Out) const
	{
		const FVec O = Origin();
		const double Front = P.SprocketX + 0.7, Rear = P.IdlerX - 0.7, Y = InSide == 0 ? P.TrackY : -P.TrackY;
		for (int K = 0; K < FProfile::Count; ++K)
		{
			const FVec R(Front + (Rear - Front) * K / (FProfile::Count - 1), Y, 0);
			FVec Sum;
			for (int J = -1; J <= 1; ++J)
			{
				FVec W = O + Turn.Rotate(R + FVec(0, 0.24 * J, 0));
				W.Z = Ground.Height(W.X, W.Y) - Ruts.Depth(W.X, W.Y);
				Sum = Sum + Turn.Unrotate(W - O) * (1.0 / 3);
			}
			Out.X[K] = Sum.X;
			Out.Z[K] = Sum.Z;
		}
	}

	double FProfile::Read(double AtX) const
	{
		const double U = Clamp((AtX - X[0]) / (X[Count - 1] - X[0]) * (Count - 1), 0, Count - 1);
		int K = static_cast<int>(U);
		// a tilted vehicle sees the samples a little out of their even steps
		while (K > 0 && X[K] < AtX) { --K; }
		while (K < Count - 2 && X[K + 1] > AtX) { ++K; }
		K = K > Count - 2 ? Count - 2 : K;
		const double D = X[K + 1] - X[K];
		return Z[K] + (Z[K + 1] - Z[K]) * (D < -1e-9 ? Clamp((AtX - X[K]) / D, 0, 1) : 0);
	}

	void FTrackShape::Add(double X, double Z)
	{
		if (Count > 0)
		{
			const double Dx = X - Poly[Count - 1][0], Dz = Z - Poly[Count - 1][1];
			if (Dx * Dx + Dz * Dz < 1e-14) { return; }
		}
		if (Count < MaxPoints)
		{
			Poly[Count][0] = X;
			Poly[Count][1] = Z;
			++Count;
		}
	}

	/** Counter-clockwise from one point of a circle to another. */
	void FTrackShape::Arc(const double C[2], double R, const double From[2], const double To[2])
	{
		const double A0 = std::atan2(From[1] - C[1], From[0] - C[0]);
		double A1 = std::atan2(To[1] - C[1], To[0] - C[0]);
		while (A1 < A0 - 1e-9) { A1 += 2 * Pi; }
		const int N = static_cast<int>((A1 - A0) / (0.25 * Pi / 180));
		for (int K = 0; K <= N; ++K)
		{
			const double A = N > 0 ? A0 + (A1 - A0) * K / N : A0;
			Add(C[0] + R * std::cos(A), C[1] + R * std::sin(A));
		}
		Add(To[0], To[1]);
	}

	namespace
	{
		struct FCircle { double C[2]; double R; };

		/** Line from circle A to circle B with both on its left (a radius of 0 makes that end a point). */
		void Tangent(const FCircle& A, const FCircle& B, double Pa[2], double Pb[2])
		{
			const double D[2] = {B.C[0] - A.C[0], B.C[1] - A.C[1]};
			const double Dist = std::sqrt(D[0] * D[0] + D[1] * D[1]);
			const double U[2] = {D[0] / Dist, D[1] / Dist}, Right[2] = {U[1], -U[0]};
			const double S = Clamp((A.R - B.R) / Dist, -1, 1), Q = std::sqrt(1 - S * S);
			for (int K = 0; K < 2; ++K)
			{
				const double N = S * U[K] + Q * Right[K];
				Pa[K] = A.C[K] + A.R * N;
				Pb[K] = B.C[K] + B.R * N;
			}
		}
	}

	void FTrackShape::Polygon(const FParams& P, const FWheel* Wheels, const FProfile* Ground)
	{
		Count = 0;
		const double Rw = P.WheelRadius + P.PinOffset;
		// lower run: idler, wheels from the last to the first, sprocket
		FCircle Run[Stations + 2];
		Run[0] = {{P.IdlerX, P.IdlerZ}, P.IdlerRadius};
		Run[Stations + 1] = {{P.SprocketX, P.SprocketZ}, P.SprocketRadius};
		for (int I = 0; I < Stations; ++I)
		{
			const FWheel& W = Wheels[Stations - 1 - I];
			Run[I + 1] = {{W.AxleX, W.AxleZ}, Rw};
		}
		double Leave[Stations + 2][2], Reach[Stations + 2][2];
		for (int Pass = 0; Pass < 2; ++Pass)
		{
			for (int I = 0; I <= Stations; ++I) { Tangent(Run[I], Run[I + 1], Leave[I], Reach[I + 1]); }
			if (Pass == 1) { break; }
			for (int I = 1; I <= Stations; ++I)
			{
				// a wheel that stands higher than its neighbours: the ground presses the track against it in one point
				FCircle& C = Run[I];
				const double A = std::atan2(Reach[I][1] - C.C[1], Reach[I][0] - C.C[0]), B = std::atan2(Leave[I][1] - C.C[1], Leave[I][0] - C.C[0]);
				const double Turned = std::remainder(B - A, 2 * Pi);
				if (Turned < 0)
				{
					const double M = A + Turned / 2;
					C = {{C.C[0] + C.R * std::cos(M), C.C[1] + C.R * std::sin(M)}, 0.0};
				}
			}
		}
		auto Straight = [&](const double* A, const double* B)
		{
			const int N = Ground ? 1 + static_cast<int>(std::hypot(B[0] - A[0], B[1] - A[1]) / 0.04) : 1;
			for (int K = 0; K <= N; ++K) { Add(A[0] + (B[0] - A[0]) * K / N, A[1] + (B[1] - A[1]) * K / N); }
		};
		Straight(Leave[0], Reach[1]);
		for (int I = 1; I <= Stations; ++I)
		{
			if (Run[I].R > 0) { Arc(Run[I].C, Run[I].R, Reach[I], Leave[I]); }
			else { Add(Run[I].C[0], Run[I].C[1]); }
			Straight(Leave[I], Reach[I + 1]);
		}
		if (Ground)
		{
			PushUp(P, Wheels, *Ground);
		}

		// upper run, see _upper_run in cad/tiger_cad/layout.py: a chain with the curvature SagNow that lies on the wheels
		const FCircle Ends[2] = {Run[Stations + 1], Run[0]};
		double Slope[2] = {0, 0}, Hull[Stations + 2][2] = {}, Lines[Stations + 2] = {}, E[2][2] = {};
		int N = 0;
		for (int Pass = 0; Pass < 12; ++Pass)
		{
			for (int K = 0; K < 2; ++K)
			{
				const double L = std::sqrt(1 + Slope[K] * Slope[K]);
				E[K][0] = Ends[K].C[0] - Ends[K].R * Slope[K] / L;
				E[K][1] = Ends[K].C[1] + Ends[K].R / L;
			}
			N = 0;
			for (int I = -1; I <= Stations; ++I)
			{
				double X, Z;
				if (I < 0) { X = E[0][0]; Z = E[0][1]; }
				else if (I == Stations) { X = E[1][0]; Z = E[1][1]; }
				else
				{
					X = Wheels[I].AxleX;
					Z = Wheels[I].AxleZ + Rw;
					if (X >= E[0][0] || X <= E[1][0]) { continue; }
				}
				const double U = Z - SagNow * X * X / 2;
				while (N > 1 && (Hull[N - 1][1] - Hull[N - 2][1]) * (X - Hull[N - 2][0]) >= (U - Hull[N - 2][1]) * (Hull[N - 1][0] - Hull[N - 2][0]))
				{
					--N;
				}
				Hull[N][0] = X;
				Hull[N][1] = U;
				++N;
			}
			for (int K = 0; K + 1 < N; ++K) { Lines[K] = (Hull[K + 1][1] - Hull[K][1]) / (Hull[K + 1][0] - Hull[K][0]); }
			Slope[0] = Lines[0] + SagNow * E[0][0];
			Slope[1] = Lines[N - 2] + SagNow * E[1][0];
		}
		Arc(Ends[0].C, Ends[0].R, Reach[Stations + 1], E[0]);
		for (int K = 0; K + 1 < N; ++K)
		{
			constexpr int Parts = 32;
			for (int J = 0; J < Parts; ++J)
			{
				const double X = Hull[K][0] + (Hull[K + 1][0] - Hull[K][0]) * J / Parts;
				Add(X, Hull[K][1] + Lines[K] * (X - Hull[K][0]) + SagNow * X * X / 2);
			}
		}
		Arc(Ends[1].C, Ends[1].R, E[1], Leave[0]);
	}

	/**
	 * Where links of the lower run would stand in the ground, moves them square to the run until they lie on it, but not
	 * into a wheel. A link does not bend, so the points beside them move as well.
	 */
	void FTrackShape::PushUp(const FParams& P, const FWheel* Wheels, const FProfile& Ground)
	{
		constexpr double Allowed = 0.01, Most = 0.2, Step = 0.005, Steepest = 0.6;
		const double Out = P.Grouser - Allowed, Rw = P.WheelRadius + P.PinOffset - 0.003;
		const int N = Count;
		double Last[2] = {Poly[0][0], Poly[0][1]};
		bool bAny = false;
		for (int K = 0; K < N; ++K)
		{
			const double* Here = Poly[K];
			const double* Next = Poly[K + 1 < N ? K + 1 : K];
			const double Dx = Next[0] - Last[0], Dz = Next[1] - Last[1], L = std::sqrt(Dx * Dx + Dz * Dz);
			Last[0] = Here[0];
			Last[1] = Here[1];
			FMove& M = Moves[K];
			M.X = -Dz / L;                                   // to the inside of the track
			M.Z = Dx / L;
			// how far to the nearest wheel
			M.Room = Most;
			auto Keep = [&](double Cx, double Cz, double R)
			{
				const double Ax = Cx - Here[0], Az = Cz - Here[1], Along = Ax * M.X + Az * M.Z, Off = Ax * Ax + Az * Az - Along * Along;
				if (Along > 0 && Off < R * R)
				{
					const double Free = Along - std::sqrt(R * R - Off);
					M.Room = Free < M.Room ? (Free > 0 ? Free : 0) : M.Room;
				}
			};
			for (int I = 0; I < Stations; ++I) { Keep(Wheels[I].AxleX, Wheels[I].AxleZ, Rw); }
			Keep(P.SprocketX, P.SprocketZ, P.SprocketRadius - 0.003);
			Keep(P.IdlerX, P.IdlerZ, P.IdlerRadius - 0.003);

			auto Gap = [&](double T) { return Here[1] + M.Z * (T - Out) - Ground.Read(Here[0] + M.X * (T - Out)); };
			M.By = 0;
			double Before = Gap(0);
			for (double T = Step; Before < 0 && T < Most + Step; T += Step)
			{
				const double Now = Gap(T);
				M.By = Now >= 0 ? T - Step * Now / (Now - Before) : T;
				Before = Now;
			}
			M.By = M.By < M.Room ? M.By : M.Room;
			bAny |= M.By > 0;
		}
		if (!bAny)
		{
			return;
		}
		auto Pull = [&](int K, int From)
		{
			const double Least = Moves[From].By - Steepest * std::hypot(Poly[K][0] - Poly[From][0], Poly[K][1] - Poly[From][1]);
			FMove& M = Moves[K];
			if (M.By < Least) { M.By = Least < M.Room ? Least : M.Room; }
		};
		for (int K = 1; K < N; ++K) { Pull(K, K - 1); }
		for (int K = N - 2; K >= 0; --K) { Pull(K, K + 1); }
		for (int K = 0; K < N; ++K)
		{
			Poly[K][0] += Moves[K].X * Moves[K].By;
			Poly[K][1] += Moves[K].Z * Moves[K].By;
		}
	}

	/** Pins from Start on, each PitchNow (straight) from the one before; how far the last one falls short of Start (m, + = beyond). */
	double FTrackShape::Walk(const FParams& P, double PitchNow, const double Start[2])
	{
		int K = 0;
		double Best = 1e30;
		for (int I = 0; I < Count; ++I)
		{
			const int J = (I + 1) % Count;
			const double Mx = (Poly[I][0] + Poly[J][0]) / 2 - Start[0], Mz = (Poly[I][1] + Poly[J][1]) / 2 - Start[1];
			if (Mx * Mx + Mz * Mz < Best) { Best = Mx * Mx + Mz * Mz; K = I; }
		}
		double Cur[2] = {Start[0], Start[1]};
		Raw[0][0] = Cur[0];
		Raw[0][1] = Cur[1];
		for (int L = 1; L <= Links; ++L)
		{
			for (int Guard = 0; Guard < 2 * MaxPoints; ++Guard)
			{
				const double* A = Poly[K % Count];
				const double* B = Poly[(K + 1) % Count];
				const double Bx = B[0] - Cur[0], Bz = B[1] - Cur[1];
				if (Bx * Bx + Bz * Bz >= PitchNow * PitchNow)
				{
					const double D[2] = {B[0] - A[0], B[1] - A[1]}, F[2] = {A[0] - Cur[0], A[1] - Cur[1]};
					const double Aa = D[0] * D[0] + D[1] * D[1], Bb = 2 * (F[0] * D[0] + F[1] * D[1]), Cc = F[0] * F[0] + F[1] * F[1] - PitchNow * PitchNow;
					const double Q = Bb * Bb - 4 * Aa * Cc;
					const double S = (-Bb + std::sqrt(Q > 0 ? Q : 0)) / (2 * Aa);
					Cur[0] = A[0] + S * D[0];
					Cur[1] = A[1] + S * D[1];
					break;
				}
				++K;
			}
			Raw[L][0] = Cur[0];
			Raw[L][1] = Cur[1];
		}
		const double Rx = Start[0] - P.SprocketX, Rz = Start[1] - P.SprocketZ, R = std::sqrt(Rx * Rx + Rz * Rz);
		return ((Cur[0] - Start[0]) * -Rz + (Cur[1] - Start[1]) * Rx) / R;
	}

	bool FTrackShape::Update(const FParams& P, const FWheel* Wheels, double SprocketAngle, const FProfile* Ground)
	{
		// links run against their numbers when the tank goes forward
		const double Travel = -SprocketAngle * P.SprocketTeeth / (2 * Pi);       // pitches
		const double Whole = std::floor(Travel);
		const double A = (Travel - Whole) * 2 * Pi / P.SprocketTeeth;
		const double Dx = P.RestPin[0] - P.SprocketX, Dz = P.RestPin[1] - P.SprocketZ;
		const double Start[2] = {P.SprocketX + std::cos(A) * Dx - std::sin(A) * Dz, P.SprocketZ + std::sin(A) * Dx + std::cos(A) * Dz};

		// the sag that closes the loop; more sag = longer line = the last pin falls short (negative)
		auto Try = [&](double SagIn) { SagNow = SagIn; Polygon(P, Wheels, Ground); return Walk(P, P.Pitch, Start); };
		if (SagNow <= 0) { SagNow = P.RestSag; }
		double Low = 0, High = MostSag;
		double X = SagNow, F = Try(X), Slope = 0;
		bool bClosed = std::fabs(F) < 2e-6, bTight = false;
		for (int K = 0; K < 40 && !bClosed; ++K)
		{
			(F > 0 ? Low : High) = X;
			double Next = Slope < 0 ? X - F / Slope : X * (F > 0 ? 1.1 : 0.9);
			if (!(Next > Low && Next < High)) { Next = (Low + High) / 2; }
			const double Fn = Try(Next);
			Slope = Next != X ? (Fn - F) / (Next - X) : 0;
			X = Next;
			F = Fn;
			bClosed = std::fabs(F) < 2e-6;
			if (High < 1e-4) { bTight = true; break; }
		}
		PitchUsed = P.Pitch;
		if (!bClosed)
		{
			// pulled straight (or no room left for more sag): the rest is taken up by the pins
			double Pitch = P.Pitch;
			if (bTight) { F = Try(1e-6); }
			double Gain = 1.0 / Links;
			for (int K = 0; K < 12 && std::fabs(F) > 2e-6; ++K)
			{
				const double Next = Pitch - F * Gain, Fn = Walk(P, Next, Start);
				if (std::fabs(Fn - F) > 1e-12) { Gain = Clamp((Next - Pitch) / (Fn - F), 0.2 / Links, 2.0 / Links); }
				Pitch = Next;
				F = Fn;
			}
			if (std::fabs(F) > 1e-3)
			{
				SagNow = P.RestSag;
				return Ground ? Update(P, Wheels, SprocketAngle) : false;
			}
			PitchUsed = Pitch;
			if (bTight) { SagNow = 1e-3; }
		}
		// link k has gone Whole pins further
		const int Shift = static_cast<int>(std::fmod(Whole, Links)) - static_cast<int>(P.RestPinIndex);
		for (int K = 0; K <= Links; ++K)
		{
			const int From = ((K + Shift) % Links + Links) % Links;
			Pins[K][0] = Raw[From][0];
			Pins[K][1] = Raw[From][1];
		}
		return true;
	}
}
