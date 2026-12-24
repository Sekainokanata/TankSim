// The 2 m rod of the radio on its rubber foot: it swings with the hull, the gun and the turret push it down
// (the foot bends to the horizontal), and it springs up again when they let it go.
// Vehicle frame of TigerDrive.h: m, X forward, Y left, Z up. No Unreal in here; sim/drive_check runs it alone.

#pragma once

#include "TigerDrive.h"

namespace TigerDrive
{
	class FAntenna
	{
	public:
		/** Upright and at rest, with the turret here (rad, + = left; elevation + = up). */
		void Place(const FParams& P, double Traverse, double Elevation);
		/**
		 * To the end of a frame, over which the turret turns from where it was last time.
		 * Pull: gravity less the acceleration of the hull at the foot (m/s2, vehicle frame).
		 */
		void Step(const FParams& P, double Seconds, double Traverse, double Elevation, const FVec& Pull);

		FVec Rod{0, 0, 1};                   // unit vector from the foot to the tip
		FVec Rate;                           // of Rod, 1/s
		/** Turns that take the upright rod to Rod: first Tilt about Y, then Roll about X (rad). */
		double Tilt() const;
		double Roll() const;
		/** How far the deepest place of the rod is inside the gun or the turret (m), + = inside. */
		double Depth(const FParams& P, double Traverse, double Elevation) const;

	private:
		struct FTouch { double Depth = -1e9, Along = 0; FVec Out; };
		static FTouch Deepest(const FParams& P, const FVec& Rod, double Traverse, double Elevation);
		void Clear(const FParams& P, double Traverse, double Elevation);
		double LastTraverse = 0, LastElevation = 0;
	};
}
