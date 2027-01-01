// Motion of the Tiger over the ground: engine, clutch, gears, both tracks, sixteen sprung road
// wheels and the hull, and the shape of the tracks that follows from the wheels.
//
// Engine independent C++ (no UE types, no std containers), so that it can be checked
// outside Unreal: sim/drive_check. All numbers come from cad/build_rig.py ("drive" in the rig file).
//
// Frame: right-handed, X forward, Y left, Z up, SI units, angles in radians. The vehicle frame is the
// one of the CAD: origin at the axis of the first road wheels, on the ground, in the centre plane.
//
// What is modelled
//   hull       rigid body with six degrees of freedom
//   wheels     each arm moves against its torsion bar (bar rate from diameter and length, preload from
//              the load in the CAD position); shock absorbers on the first and last arms act on rebound
//              only, rubber stops there; tyres and ground are one spring
//   tracks     the lower run lies still on the ground and is sheared against it from the front to the rear
//              (Janosi and Hanamoto), so the tank drives, slips, skids round in turns and holds on slopes;
//              the parts in front of the first and behind the last wheel also touch obstacles. A track that
//              has become tight because wheels hang down holds them back, and so does the pull of the ground,
//              which runs over idler and upper run to the sprocket (when braking straight to it)
//   ground     hard, or soil that yields under the wheels (pressure over sinkage after Bekker) and stays
//              pressed: the wheels behind run in the rut of the first ones. Making the rut costs force, and
//              its walls hold the tracks sideways
//   drive      engine with its torque curve, main clutch, gear, the steering unit and brakes as clutches
//              between three speeds: crankshaft, left and right sprocket. The ratios are those of the CAD
//   turret     the oil gear: a pump with adjustable stroke that the engine turns, an oil motor, leakage and
//              safety valves, the worm with its friction, the turret on its bearing. Its centre of gravity
//              is off the axis, so it weighs on the drive on slopes and shifts the weight of the vehicle
// Not modelled: a rut that gets deeper with every pass, soil that is thrown up or sticks to the track.

#pragma once

namespace TigerDrive
{
	constexpr int Stations = 8;
	constexpr int Links = 96;
	constexpr int MaxPoints = 3200;          // polygon of one track
	constexpr int CurvePoints = 16;
	constexpr int FloorPoints = 360;         // of the traverse, one per degree
	constexpr int BarrelPoints = 48, Bodies = 5, BodyPlanes = 50;    // shapes that can push the antenna
	constexpr int Soils = 3;                 // hard, firm field, soft
	constexpr int HullSpots = 46, TrackSpots = 24, TurretSpots = 19, Spots = HullSpots + TrackSpots + TurretSpots;   // where hull, tracks and turret can touch the ground

	struct FVec
	{
		double X = 0, Y = 0, Z = 0;
		FVec() = default;
		FVec(double InX, double InY, double InZ) : X(InX), Y(InY), Z(InZ) {}
		FVec operator+(const FVec& B) const { return {X + B.X, Y + B.Y, Z + B.Z}; }
		FVec operator-(const FVec& B) const { return {X - B.X, Y - B.Y, Z - B.Z}; }
		FVec operator*(double S) const { return {X * S, Y * S, Z * S}; }
	};

	struct FQuatD
	{
		double W = 1, X = 0, Y = 0, Z = 0;
		FVec Rotate(const FVec& V) const;
		FVec Unrotate(const FVec& V) const;
	};

	/** Height of the ground (m); called some hundred times per step. */
	class IGround
	{
	public:
		virtual ~IGround() = default;
		virtual double Height(double X, double Y) = 0;
		/** 0 hard, 1 firm field, 2 soft. */
		virtual int Soil(double /*X*/, double /*Y*/) { return 0; }
	};

	/** How deep the ground has been pressed (m), in square tiles that are kept where a track has been. */
	class FRuts
	{
	public:
		static constexpr int Cells = 40;             // points of a tile each way
		static constexpr int Most = 512;             // tiles; then the oldest ones go
		static constexpr double Grid = 0.1;          // m, points at whole multiples
		struct FTile
		{
			int I = 0, J = 0;                        // covers the points I * Cells .. I * Cells + Cells - 1
			bool bChanged = false;                   // for whoever draws it, who also sets it back with Drawn
			int From[2] = {Cells, Cells}, To[2] = {-1, -1};   // the points that changed since then lie between these
			void Touch(int A, int B)
			{
				bChanged = true;
				From[0] = A < From[0] ? A : From[0]; From[1] = B < From[1] ? B : From[1];
				To[0] = A > To[0] ? A : To[0]; To[1] = B > To[1] ? B : To[1];
			}
			void Drawn() { bChanged = false; From[0] = From[1] = Cells; To[0] = To[1] = -1; }
			float Depth[Cells][Cells] = {};
			unsigned char Print[Cells][Cells][4] = {};   // of the links there, see TigerPrint.h
			float Heap[Cells][Cells] = {};               // loose soil that a sliding track pushed there, m; only to be seen, nothing drives over it
		};

		FRuts() = default;
		~FRuts() { delete[] Tiles; }
		FRuts(const FRuts&) = delete;
		FRuts& operator=(const FRuts&) = delete;

		void Clear();
		double Depth(double X, double Y) const;
		double PointDepth(int I, int J) const;
		/** The print at a point; null where no tile is. */
		const unsigned char* PointPrint(int I, int J) const;
		bool Has(int TileI, int TileJ) const { return Find(TileI, TileJ) >= 0; }
		/** Press a line across the track down to this depth: Half to each side of (X, Y) along the unit (Lx, Ly). Track: 0 left, 1 right, -1 something else.
		 *  Returns the loose soil that lay there (m3) and is gone now. */
		double Press(double X, double Y, double Lx, double Ly, double Half, double Down, int Track = -1);
		/**
		 * The links that leave the ground on this line keep their print: (Ax, Ay) forward, Phase the place of the line
		 * in a link (0 rear pin .. 1 front pin), Period the length of a print (m), Slip as in TigerPrint.h. Only where it is pressed.
		 */
		void Mark(double X, double Y, double Ax, double Ay, double Half, double Phase, double Period, double Slip, bool bScraped, int Sd);
		double PointHeap(int I, int J) const;
		/** The same as it is drawn: level with the points round it that no track has pressed, for the soil slides off its own steps. */
		double SeenHeap(int I, int J) const;
		/** Mean depth of the points just outside the side of a track (as for Shove), those that it does not press itself. */
		double Ahead(double X, double Y, double Ax, double Ay, double Half, double Long, int Out) const;
		/** Height of the soil that lies beside a track (as for Shove): of its crest near the edge, mean along the way Long. */
		double Bank(double X, double Y, double Ax, double Ay, double Half, double Long, int Out) const;
		/** Push so much soil (m3) into a pile with this slope along the way Long (m), from the side Half of a track at (X, Y) outwards; (Ax, Ay) forward, Out 1 to the left, -1 to the right. */
		void Shove(double X, double Y, double Ax, double Ay, double Half, double Long, int Out, double Volume, double Slope);
		int Num() const { return Count < Most ? Count : Most; }
		FTile& Tile(int K) { return Tiles[K]; }

	private:
		static constexpr int Slots = 2048;           // power of two
		int Find(int I, int J) const;
		int Make(int I, int J);
		void Index();
		FTile* Tiles = nullptr;
		int Count = 0;                               // ever made; the next one goes to Count % Most
		short Slot[Slots] = {};                      // tile + 1
	};

	/** All values by name, see Set. Lengths in m, angles in rad, forces in N. */
	struct FParams
	{
		double Mass = 0, CentreX = 0, CentreZ = 0, Ixx = 0, Iyy = 0, Izz = 0, Unsprung = 0;
		double StationX[Stations] = {}, PivotX[2][Stations] = {}, PivotZ = 0, ArmLength = 0, ArmAngle = 0;
		double BarRate[Stations] = {};       // N m/rad
		double TrackY = 0, WheelRadius = 0, WheelZ = 0;
		double PinOffset = 0, Pitch = 0;     // pin line above the wheel side of a link
		double SprocketX = 0, SprocketZ = 0, SprocketRadius = 0, SprocketTeeth = 0;
		double IdlerX = 0, IdlerZ = 0, IdlerRadius = 0, Grouser = 0;   // Grouser: pin line to the ground side
		double RestPin[2] = {};              // a pin on the sprocket in the CAD position (x, z)
		double RestPinIndex = 0;
		double RestSag = 0;                  // curvature of the hanging upper run, 1/m
		double BumpTravel = 0, BumpStiffness = 0, DamperRebound = 0, ArmFriction = 0;
		double MaxTravel[Stations] = {}, MaxStiffness = 0;      // the track on the wheel meets the floor of the sponson
		double WheelStiffness = 0, WheelDamping = 0, BeltStiffness = 0, BeltDamping = 0;
		double TrackStiffness = 0;           // N/m, whole round of one track once it is tight
		double TrackDamping = 0;             // N s/m
		double ShearDamping = 0, Rolling = 0;
		// ground, by soil: friction, cohesion (Pa), slip that brings 63 % of the grip (m), pressure = k z^n (0: hard)
		double FrictionLong[Soils] = {}, FrictionLat[Soils] = {}, Cohesion[Soils] = {}, ShearLength[Soils] = {};
		double SoilModulus[Soils] = {}, SoilExponent[Soils] = {}, SoilWeight = 0;      // N/m3
		double TrackWidth = 0, PatchLength = 0;                        // ground that carries one wheel
		double GearLoss = 0;                 // part of the torque that the gears between clutch and sprockets lose
		double CurveRpm[CurvePoints] = {}, CurveNm[CurvePoints] = {}, CurveCount = 0;
		double EngineFriction = 0, EngineFrictionPerRpm = 0, IdleRpm = 0, GovernorRpm = 0, MaxRpm = 0;
		double FanPower[2] = {}, FanRefRpm = 3000;                     // all fans at the reference speed, by stage
		double EngineInertia = 0, InputInertia = 0, SideInertia = 0, MainInertia = 0, DeltaInertia = 0;
		double ClutchCapacity = 0, BiteRpm = 0, FullRpm = 0, SteerCapacity = 0, SteerTime = 0, BrakeCapacity = 0;
		double GunImpulse = 0;
		// turret; angles + = left. The oil gear is one speed from the motor to the turret
		double TurretMass = 0, TurretInertia = 0;                      // inertia about the axis of the turret
		double TurretAxisX = 0, TurretOffset[2] = {};                  // centre of gravity from the axis, forward and left, at 0 deg
		double TurretFriction = 0;           // N m, bearing and seals
		double PumpRatio = 0, PumpVolume = 0, MotorVolume = 0;         // pump over crank; m3 per turn at full stroke
		double OilLeak = 0, ReliefPressure = 0, ReliefGain = 0, OilEfficiency = 0;
		double PedalTime = 0, StrokeRate = 0;                          // s; full strokes per second
		double TraverseRatio = 0;            // oil motor over turret
		double WormTan = 0, WormMu[3] = {}, WormRadius = 0, WormInertia = 0, WormFriction = 0, WormViscous = 0;
		double TurretClutchTime = 0, TurretRunDown = 0;                // s
		double GunFloor[FloorPoints] = {};   // rad: the gun can not go lower there, + = up; from 0 deg to the left
		double GunStop = 0;                  // N m/rad, of the barrel against what is in its way
		// antenna (Antenna.cpp): the middle of the rubber foot, vehicle frame; rod from there
		double AntennaFoot[3] = {}, AntennaLength = 0, AntennaRadius = 0;
		double AntennaRate = 0, AntennaDamping = 0;                    // rad/s and share of the critical damping, small swings
		double AntennaArm = 0;               // 1/m: mass times centre of gravity over moment of inertia, about the foot
		double GunTrunnion[2] = {};          // from the axis of the turret forward, and height
		double BarrelFrom = 0, BarrelStep = 0, Barrel[BarrelPoints] = {};      // radius along the bore from the trunnions
		// planes round the mantlet (from the trunnions), the turret and what it carries (from its axis; Z from the ground)
		double BodyNormals[3 * BodyPlanes] = {}, BodyReach[Bodies * BodyPlanes] = {};
		// corners and edges of hull, outer sides of the tracks and turret that touch the ground when the vehicle falls or lies: X, Y, Z (m; those of the
		// turret from its axis, at 0 deg, Z from the ground), the area that each stands for (m2) and how much it grows with the depth in soil (m2/m). Without a stiffness none of them does
		double HullSpot[5 * HullSpots] = {}, TrackSpot[5 * TrackSpots] = {}, TurretSpot[5 * TurretSpots] = {};
		double SpotStiffness = 0, SpotSlide = 0;                       // N/m of one of them, into the ground and along it
		double SpotReturn = 0, SpotSlow = 0; // speed after a blow over the one before it; m/s at which a spot counts as at rest
		double SpotFriction[Soils] = {};
		double LeanFrom = 0, LeanTo = 0;     // rad: a track that leans this far against the ground stands on its edge, no more on the wheels
		// ratios per engine or per sprocket, all angles about axes that make forward positive
		double MainPerSide[2] = {};          // gearbox output over the left and the right sprocket
		double OutPerSprocket = 0;           // steering output over sprocket
		double SupportPerSide[2] = {};       // support shaft over the left and the right sprocket
		double GearRatio[13] = {};           // input shaft over gearbox output, gears -4 .. 8 (0: neutral)
		double SteerRatio[5] = {};           // support shaft over crank, by steering position

		/** False when the name is unknown or the count is wrong. */
		bool Set(const char* Name, const double* Values, int Count);
		/** Name of a value that is still missing (0 where it must not be), or null. */
		const char* Missing() const;

		/** Force of the soil on the side of a track that is pushed against it (N per m of its length): the passive earth pressure on the wall of a rut of this depth with this much soil heaped up on its edge (m). */
		double WallForce(int Soil, double Depth, double Heap) const;
		/** Lowest elevation (rad) at this traverse (rad, + = left) over what stands on the hull. */
		double FloorAt(double Traverse) const;
		/** How far the turret must turn (rad, + = left) until a gun at this elevation is free; 0 when it is. */
		double WayOut(double Traverse, double Elevation) const;
	};

	struct FInput
	{
		double Throttle = 0;                 // 0..1
		double Brake = 0;                    // 0..1, the pedal: both brakes
		double HandBrake = 0;                // 0..1, both brakes
		double SideBrake[2] = {};            // 0..1, the emergency steering lever of the left and the right brake
		int Gear = 0;                        // -4..8
		int Steer = 0;                       // 0 straight, 1 left large, 2 left small, 3 right large, 4 right small
		bool bShifting = false;              // rings are out: no drive
		bool bHold = false;                  // the driver brakes when the vehicle would roll back or the engine would turn too fast
		int FanStage = 1;                    // of the cooling fans; 0: their clutches are out
		double ColdDrag = 0;                 // N m more friction of the engine while its oil is cold (EngineHeat.h)
		bool bIgnition = true;               // off: the engine runs out and the driver opens the clutch
		double StartTime = -1;               // s since the starter's button while the engine starts (EngineStart.h), else < 0
		int StartLevel = -1;                 // that start is by hand, with the flywheel this fast (FHandCrank::Level); < 0: the electric starter
		bool bHandCranks = false;            // the men spin the flywheel, while the engine stands
		double HandCrankRpm = 0;             // for the sound
		FVec GunForce;                       // on the trunnions, vehicle frame
		FVec GunPoint;
		double Traverse = 0;                 // gunner's foot plate, -1..1, + = left
		double HandAngle = 0;                // of the turret by the hand wheels, rad, + = left
		double Elevation = 0;                // of the gun, rad
		bool bTurretDrive = true;            // cone clutch between gearbox and turret is in
	};

	struct FWheel
	{
		double Rise = 0, Rate = 0;           // of the axle over the CAD position, along the vehicle's Z (m, m/s)
		double Arm = 0;                      // turn of the arm about +Y from the CAD position (rad)
		double Load = 0;                     // from the ground (N)
		double Slip[2] = {};                 // how far the track has been sheared against the ground, along and across (m)
		double Slide = 0;                    // speed at which it slides over the ground, for the sound (m/s, over 20 ms)
		double Grip = 0;                     // force of the ground along the track (N)
		double Across = 0;                   // the same across it, + = to the left (N)
		double Pull = 0;                     // the one along it in the stretching track, a little later
		double Sink = 0;                     // depth of the pressed ground under the wheel (m)
		int Soil = 0;
		double AxleX = 0, AxleZ = 0;         // vehicle frame
		double Deep = 0;                     // how far tyre and ground are pressed together (m)
		double Bank[2] = {}, Beside[2] = {};       // soil heaped up beside the track there, left and right: as it works, and as last looked at (m)
		double Side = 0, Way = 0, Picked = 0;      // since soil was last pushed aside: slid to the left (m), rolled (m), loose soil met (m3)
	};

	/** The ground along one track in the vehicle frame, from the front to the rear. */
	struct FProfile
	{
		static constexpr int Count = 72;
		double X[Count] = {}, Z[Count] = {};
		double Read(double AtX) const;
	};

	/** The turret on its oil gear. Steps shorter than a few milliseconds. */
	struct FTurret
	{
		double Shaft = 0, ShaftAngle = 0;    // behind the cone clutch, as crank speed and angle: rad/s, rad
		double Stroke = 0;                   // of the pump, -1..1
		double Pressure = 0;                 // Pa, + drives to the left
		double Relief = 0;                   // m3/s through the safety valve
		double Rate = 0, Angle = 0;          // by the oil motor, against the hull: rad/s, rad

		/** Load: moment on the turret about its axis (N m). Returns the torque it takes from the crankshaft. */
		double Step(const FParams& P, double Dt, double Crank, const FInput& In, double Load);
	};

	/**
	 * Where the energy goes (J), for checks; only kept when FDrive::Book points to one. What is stored is measured, the rest
	 * is added up from forces and speeds. Lost is what a part has taken out of the motion: below zero it has made energy.
	 */
	struct FEnergy
	{
		enum { Wheel, End, Body, Ground, Soil, Bar, Damper, Stop, Track, Other, Parts };
		static const char* Name(int Part);
		/** What one part does in a step: on the hull, and on the wheels upward (N, N m, vehicle frame). */
		struct FWrench { FVec Force, Moment; double Up[2][Stations] = {}; };
		double Motion = 0;                   // of hull and wheels
		double Turning = 0;                  // of crank, gears and tracks
		double Fallen = 0;                   // work of the weight since the start
		double Stored[Parts] = {};           // in the springs of this part
		double Lost[Parts] = {};
		double Engine = 0;                   // work of the engine, less its own friction
		double Drive = 0;                    // lost in clutches, gears and brakes
		double Sum() const;                  // what there is now: motion, springs, less the work of the weight
		FWrench Did[Parts];                  // in this step
		double Held[Parts] = {};
	};

	/** How long a start takes (s); StartTime runs up to it. Level as in FInput. */
	double StartSeconds(int Level = -1);
	/** The engine runs then; else it stands again, the flywheel was too slow. */
	bool StartCatches(int Level);

	class FDrive
	{
	public:
		/** Null when ready, else what is wrong. */
		const char* Init(const FParams& InParams);
		/** Put the vehicle down at rest: origin of the vehicle frame above (X, Y), heading Yaw. */
		void Place(double X, double Y, double Yaw, IGround& Ground);
		void Step(double Seconds, const FInput& In, IGround& Ground);

		/**
		 * The gear a driver would choose now (1..8, from forward gears only): up at high engine speed when
		 * the next gear can still pull the slope, down when the engine is slow or too weak, over several
		 * gears at once if need be (the OLVAR can preselect any).
		 */
		int ChooseGear(int Gear, const FInput& In) const;

		/** The ground under one track (0 left, 1 right), for the shape of the track. */
		void GroundUnder(int InSide, IGround& Ground, FProfile& Out) const;

		/** Origin of the vehicle frame in the world. */
		FVec Origin() const;
		FQuatD Rotation() const { return Turn; }
		double ForwardSpeed() const;         // m/s
		double RestLoadOf(int Station) const { return RestLoad[Station]; }   // N

		/** The track meets the ground: under wheel 0 to 7, in front of the first (8) or behind the last one (9). */
		struct FHit
		{
			double Speed = 0;                // towards the ground (m/s), the hardest one of the last Step; 0: none
			double Age = 0;                  // s before the end of the Step
		};
		const FHit& Hit(int Sd, int Place) const { return Hits[Sd][Place]; }
		/** Force of the ground on the track in front of the first (true) or behind the last wheel (N). */
		double EndLoad(int Sd, bool bFront) const;
		/** The deepest that a corner of hull, turret or the side of a track stands in the ground now (m; 0: none touches it). */
		double BodyDepth() const;
		/** Acceleration of the hull, vehicle frame (m/s2, over 3 ms; 0 when it stands), for the sound. */
		const FVec& Shaken() const { return Shake; }
		/** Gravity less the mean acceleration over the last Step at a point of the vehicle (vehicle frame, m/s2). */
		FVec PullAt(const FVec& Point) const;
		/** The part of the full torque curve that keeps the engine at this speed without load. */
		double FuelToTurn(double Rpm, int FanStage, double ColdDrag = 0) const;
		/** What the cooling fans take from the engine, N m. */
		double FanTorque(double Rpm, int FanStage) const;
		double YawRate() const { return Spin.Z; }

		double Crank = 0;                    // rad/s
		double Side[2] = {};                 // sprockets, left and right, + = forward
		double CrankAngle = 0, SideAngle[2] = {};
		double Clutch = 0;                   // 0..1, how far the main clutch is closed
		double EngineTorque = 0;             // N m
		double Fuel = 0;                     // 0..1 of the full torque curve, with governor and idling
		double Braking = 0;                  // 0..1, the pedal, with what the driver does by himself
		double BrakeOn[2] = {};              // 0..1, each brake, by the pedal, the hand brake and its lever together
		double Traction[2] = {};             // forward force of the ground on each track (N)
		FWheel Wheels[2][Stations];
		double Compaction = 0;               // force that making the ruts costs (N)
		FRuts Ruts;
		FTurret Turret;
		const FParams& Params() const { return P; }
		double LongestStep = 0.0005;         // s; Step is cut into pieces no longer than this
		FEnergy* Book = nullptr;             // when set, each step is entered there; a new one after Place

	private:
		void SubStep(double Dt, const FInput& In, IGround& Ground);
		void Drivetrain(double Dt, const FInput& In, const double Roll[2]);
		double Curve(double Rpm) const;
		double Contact(IGround& Ground, const FVec& Centre, double Radius, double Reach, double Far, FVec& Normal, FVec& Point, double& Tilt, bool& bRough) const;
		static double Pressed(double Was, double Deep, double Away, double Dt, double Follow);
		void Touch(double Dt, const FInput& In, IGround& Ground, const FVec& Speed);
		void TightTrack(const FWheel* Row, double* Fx, double* Fz, double* Lift) const;
		double Settle(IGround& Ground, int Sd, const FVec& Foot, const FVec& Ahead, double Load, double Dt, double& Sink, int& Soil, FVec& Hold, double& Picked);
		void Push(const FVec& Force, const FVec& Point);
		void Note(int Part, const FVec& Force, const FVec& Point);
		void Note(int Part, int Sd, int I, double Up);
		void Enter(double Dt, const FVec& WasSpeed, const FVec& WasSpin, const double WasRate[2][Stations], const double WasSide[2], const FVec& Weight);
		double LinkPhase(int Sd, double X) const;       // place of a point of the lower run in its link, in pitches, X in the vehicle frame

		FParams P;
		FVec Position, Velocity;             // centre of gravity, world
		FQuatD Turn;
		FVec Spin;                           // vehicle frame
		FVec Centre;                         // centre of gravity in the vehicle frame
		FVec Inertia;
		double SprungMass = 0;
		double Preload[Stations] = {}, RestLoad[Stations] = {}, RestSag[Stations] = {};
		double TrackLength = 0;
		double NoseSink[2][6] = {}, NoseLoad[2][6] = {}, NoseDeep[2][6] = {};
		struct FSpot
		{
			double Next = 0;                 // when it is looked at again, by Clock
			double Under = 0;                // how deep it is in the ground (m)
			double Deep = 0, Sink = 0;       // pressed together, and the soil under it for good (m)
			FVec Normal, Slip;               // of the ground there; how far it has been dragged along it against its spring (m), world
		};
		FSpot Touching[Spots];
		double Clock = 0, NextLook = 0;      // s; the first of their times
		FHit Hits[2][Stations + 2];
		bool bMeets[2][Stations + 6] = {};   // the track moves into the ground there
		void Meet(int Sd, int Place, int Spot, double Speed);
		FVec Shake;
		FVec Force, Moment;                  // of the step, vehicle frame
		FVec Acceleration, SpinRate;         // of the last step, vehicle frame (without gravity)
		FVec MeanAcceleration, MeanSpinRate; // the same over the last Step
		double Slope = 0;                    // sine, + = uphill, smoothed
		double SoilDrag = 0;                 // N, smoothed
		double SteerGrip = 1;
		int SteerNow = 0;
		double TurretTorque = 0;             // of the last step, on the crankshaft (N m)
		double SlowBrake = 0;                // 0..1, the brake against an engine that would turn too fast
		double Lambda[4] = {};
	};

	/** The pins of one track in the vehicle's X-Z plane. */
	class FTrackShape
	{
	public:
		/**
		 * Rises of the road wheel axles (their X from the arm angle) and the turn of the sprocket since the
		 * CAD position (rad, + = forward) -> Pins[k], the first pin of link k (from 0), and Pins[Links]=Pins[0].
		 * Where Ground stands higher than the lower run, it pushes the links up between the wheels.
		 * False when the track cannot be closed (it then keeps the last shape).
		 */
		bool Update(const FParams& P, const FWheel* Wheels, double SprocketAngle, const FProfile* Ground = nullptr);
		double Pins[Links + 1][2] = {};
		double PitchUsed = 0;                // m; the difference to the real pitch is the stretch
		double SagNow = 0;                   // curvature of the hanging part, weight over tension (1/m)

	private:
		static constexpr double MostSag = 8.0;
		void Polygon(const FParams& P, const FWheel* Wheels, const FProfile* Ground);
		void PushUp(const FParams& P, const FWheel* Wheels, const FProfile& Ground);
		void Add(double X, double Z);
		void Arc(const double C[2], double R, const double From[2], const double To[2]);
		double Walk(const FParams& P, double Pitch, const double Start[2]);
		double Poly[MaxPoints][2] = {};
		double Raw[Links + 1][2] = {};
		struct FMove { double X, Z, By, Room; };
		FMove Moves[MaxPoints] = {};
		int Count = 0;
	};
}
