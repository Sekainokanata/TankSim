// The passes of the graphics card (Shots/CloudPlan.h, UE/TankSim/Shaders/ShotCloud.ush) on the processor, for the check.

#pragma once

#include "CloudPlan.h"

struct FFakeCard
{
	void Begin(const Shot::FCloudStart& Start);
	void Run(const std::vector<Shot::FCloudPass>& Passes);
	const float* Sums() const;
	/** Largest speed along x in the slice of the grid at this place, m/s. */
	float Along(const Shot::FVec& Place, const Shot::FVec& Corner, double Side) const;
	std::vector<Shot::FCloud::FLook> Picture() const;
};
