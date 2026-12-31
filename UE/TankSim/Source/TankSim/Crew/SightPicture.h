// What the gunner of the Tiger sees in the sight TZF 9b, and how he lays the gun with it; and the sight KZF 2 of the machine gun in the front plate.
//
// Engine independent C++ (no UE types), checked outside Unreal by sim/sight_check. The values come from
// cad/params/crew.yaml by way of cad/build_crew.py (Content/TankSim/Crew/crew.txt), with their sources there.
//
// The picture has two glass plates, as in the sight. The range plate turns: the figure under the pointer at the top is the
// range, 8.8 cm to the right of the zero and machine gun to the left. A cam takes the other plate, with the spikes, down
// by the angle that the gun has to be raised for this range. So the gunner turns the knob to the range and lays the top of
// the middle spike on the target. The cam is not known from any source; here it follows from the flight of the projectile
// (Ballistics.h): Pzgr. 39 for the scale of the gun, s.S. for the machine gun. Where the marks stand on the plate is
// measured on the sight of Tiger 131. The line of sight at zero is parallel to both bores (adjustment sheet of the turret).
//
// Angles of the picture in mil (6400 to the turn), x to the right, y up, 0 in the middle of the field.

#pragma once

#include "../Shots/Ballistics.h"

#include <map>
#include <string>
#include <vector>

namespace Sight
{
	constexpr double MilPerRad = 6400.0 / (2.0 * Shot::Pi);
	constexpr double MilPerDeg = 6400.0 / 360.0;

	/** Values by their names in crew.txt. */
	class FValues
	{
	public:
		void Set(const std::string& Name, const std::vector<double>& Values) { All[Name] = Values; }
		/** Whether the value is there with this many numbers. The name of the first that is not goes into Missing. */
		bool Has(const std::string& Name, size_t Count);
		double One(const std::string& Name) const { return All.at(Name)[0]; }
		const std::vector<double>& List(const std::string& Name) const { return All.at(Name); }
		std::string Missing;
	private:
		std::map<std::string, std::vector<double>> All;
	};

	struct FPoint { double X = 0, Y = 0; };

	/** A line through these points, or a filled polygon. */
	struct FStroke
	{
		std::vector<FPoint> Points;
		bool bFilled = false;
	};

	enum EScale { Gun, MachineGun };

	/** The field of a sight and what is drawn in it. */
	class FPicture
	{
	public:
		/** Half of the field: true, mil; and the factor by which things look larger. */
		double Radius() const { return Field; }
		double Power() const { return Enlarge; }
		/** Part of the light that gets through, at this angle from the middle. */
		double Light(double Mil) const;
		std::vector<FStroke> Spikes;                      // where the spike lies on the line of sight that has not been moved
		double Stroke = 0;                                // width of the lines, mil
	protected:
		std::vector<double> Lit;                          // for each mil
		double Field = 0, Enlarge = 1;
	};

	class FSight : public FPicture
	{
	public:
		/** False when a value is missing (V.Missing). */
		bool Init(FValues& V, const Shot::FParams& Shots);

		/** Angle by which the bore has to point above a target at this distance (m) and at the height of the gun, mil. */
		double Raise(int Shell, double Range) const;
		/** Distance (m) at which a shell comes down to the line of sight when the gun is raised by this angle (mil). */
		double Reach(int Shell, double Mil) const;

		// ---- the knob: Turn is the angle of the range plate, deg, 0 .. End()
		double End() const { return Marks[MachineGun].back(); }
		double TurnFor(EScale Scale, double Range) const;
		/** Which scale stands under the pointer; between the two and before the first mark: the nearer one. */
		EScale ScaleAt(double Turn) const;
		/** Range (m) under the pointer. */
		double RangeAt(double Turn) const;
		/** How far the spikes have gone down, mil. */
		double Drop(double Turn) const;
		double LastRange(EScale Scale) const { return 100.0 * static_cast<double>(Marks[Scale].size() - 1); }

		// ---- the picture
		// the light is what the stepped hole of the mantlet lets through
		std::vector<FStroke> Plate, Pointer;              // Plate: turned by Turn against the clock; Spikes: moved down by Drop

	private:
		void Draw(const FValues& V);
		std::vector<double> Marks[2];                     // deg of the plate for each 100 m
		std::vector<double> Raised[Shot::ShellKinds];     // mil for each 50 m
	};

	/** KZF 2, fixed beside the barrel in the ball of the front plate. It has no scale: the spike is adjusted to meet the bullet at one distance. */
	class FBallSight : public FPicture
	{
	public:
		/** Tables: for the fall of the bullet. */
		bool Init(FValues& V, const FSight& Tables);
		double Zero = 0;                                  // m
		double Down = 0, Right = 0;                       // mil, of the spike from the line through the front lens that is parallel to the bore
	};

	/** The two hand wheels of the gunner: he wants the line of sight to go by some angle and turns them as fast as he can.
	 *  With other limits also the machine gun of the radio operator, which he swings by hand and head. */
	class FWheels
	{
	public:
		bool Init(FValues& V);
		/** The fastest rates, deg/s. */
		void Limit(double Traverse, double Elevation);
		/** One more bit of the way, deg: + = left, up. */
		void Want(double Left, double Up);
		void Stop() { Left[0] = Left[1] = 0; }
		/** For the next Dt seconds; deg/s. */
		void Step(double Dt);
		double Rate[2] = {};                              // traverse, elevation
	private:
		double Left[2] = {}, Fastest[2] = {};
	};
}
