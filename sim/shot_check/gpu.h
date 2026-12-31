// The passes of the graphics card (Shots/CloudPlan.h, UE/TankSim/Shaders/ShotCloud.ush) on the processor, for the check.

#pragma once

#include "CloudPlan.h"

/** Part of the sun that arrives at a place, with the shadow of a cloud. Side: of a cube of the air; Low, High: what is filled, in these cubes. */
double SunThrough(const std::vector<Shot::FCloud::FLook>& Look, const Shot::FVec& Corner, double Side, const Shot::FVec& Low, const Shot::FVec& High,
	const Shot::FVec& Place, const Shot::FVec& Sun);

struct FFakeCard
{
	void Begin(const Shot::FCloudStart& Start);
	void Run(const std::vector<Shot::FCloudPass>& Passes);
	const float* Sums() const;
	/** Largest speed along x in the slice of the grid at this place, m/s. */
	float Along(const Shot::FVec& Place, const Shot::FVec& Corner, double Side) const;
	std::vector<Shot::FCloud::FLook> Picture() const;
	/** On the cubes of the air, right after a picture. */
	std::vector<Shot::FCloud::FLook> Rough() const;
};
