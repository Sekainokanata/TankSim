// The print that the links leave in a rut, and the soil beside it (sim/track_print, docs/duet_report_2026-12-31_履板の跡.md).
//
// FRuts keeps four bytes for each point: which way the track lay there, where the point is within a link and
// across the track, how much the track slipped. From these the material (terrain/ue/print.hlsl) finds the place in the
// pictures of sim/track_print. The nearest point counts; the values must not be blended between points.
//
// Engine independent C++, checked by sim/track_print/soil_check.

#pragma once

#include <cmath>

namespace TigerPrint
{
	constexpr double Widest = 0.45;                   // m from the middle of the track that a byte can hold: half the track (0.3625) and the points that lie next to it
	constexpr double LeastSlip = -0.25, SlipRange = 0.9;
	constexpr unsigned char None = 0, Scraped = 1;    // in the fourth byte: never a track here (a crater), a track without print
	constexpr unsigned char RightSide = 128;

	/** The slip that the bytes can hold: 1 - way of the vehicle / way of the track. */
	inline double KeepSlip(double Slip)
	{
		return Slip < LeastSlip ? LeastSlip : Slip > LeastSlip + SlipRange ? LeastSlip + SlipRange : Slip;
	}

	/** Heading: rad, X to Y; Phase: 0..1 from the rear to the front pin, any whole number more; Out: m from the middle of the track, + = away from the hull. */
	inline void Pack(unsigned char* To, double Heading, double Phase, double Out, double Slip, bool bScraped, int Side)
	{
		const double Turn = Heading / 6.283185307179586, Across = (Out / Widest + 1) / 2;
		To[0] = static_cast<unsigned char>(static_cast<int>(std::floor((Turn - std::floor(Turn)) * 256 + 0.5)) & 255);
		To[1] = static_cast<unsigned char>(static_cast<int>(std::floor((Phase - std::floor(Phase)) * 256)) & 255);
		To[2] = static_cast<unsigned char>((Across < 0 ? 0 : Across > 1 ? 1 : Across) * 255 + 0.5);
		To[3] = static_cast<unsigned char>((bScraped ? Scraped : 2 + static_cast<int>((KeepSlip(Slip) - LeastSlip) / SlipRange * 125 + 0.5)) + (Side == 0 ? 0 : RightSide));
	}

	/**
	 * What a track that slides sideways (in a turn) pushes out of its rut: UpShare of the volume depth x way lies beside it as
	 * loose soil, the rest is packed; the pile stands at HeapSlope. By kind of ground: hard, field, soft. Estimated: the shares are those of
	 * the soil beside a straight rut in the calculation of W9 (50-64 %, 31-60 %), the slopes loose dry and moist loam (40 and 31 deg).
	 */
	constexpr double UpShare[3] = {0, 0.55, 0.50}, HeapSlope[3] = {0, 0.84, 0.60};

	/** Points that lie further from the rut than this get no soil from it. */
	constexpr int Reach = 16;                         // points of the grid of 0.1 m
	/** Soil that a track of this depth (m) has pushed up at a point so far (m) from the nearest pressed point. Kind: 1 field, 2 soft. */
	double Beside(int Kind, double Depth, double Away);

	/**
	 * Height of the ground over the old one (m) in a square of Wide x Wide points, of which the outer Reach ones on each side
	 * are only looked at. What the left and the right track push up between them adds up. Depth: m; Code: the fourth bytes; Kind: of the ground. Out: (Wide - 2 Reach) squared values.
	 */
	void Shape(const double* Depth, const unsigned char* Code, const unsigned char* Kind, int Wide, double* Out);
}
