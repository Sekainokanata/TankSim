// Written by sound/gen_ue_params.py from cad/params/engine.yaml and engine_sound.yaml.
// Do not edit: change the YAML and run the script again.

#include "HL230ExhaustModel.h"
#include "HL230IntakeModel.h"

HL230Sound::FParams HL230Sound::DefaultParams()
{
	FParams P;
	P.Bore = 130.0;  // geom_engine.bore
	P.Stroke = 145.0;  // geom_engine.stroke
	P.CompressionRatio = 6.8;  // geom_engine.compression_ratio
	P.RodLength = 270.0;  // geom_rods.length
	P.ExhaustOpen = 135.0;  // valves.exhaust_open
	P.ExhaustClose = 375.0;  // valves.exhaust_close
	P.IntakeClose = -130.0;  // valves.intake_close
	P.ExhaustLiftMax = 14.0;  // valves.exhaust_lift_max
	P.ExhaustValveDiameter = 50.0;  // valves.exhaust_valve_diameter
	P.DischargeCoefficient = 0.65;  // valves.discharge_coefficient
	P.PortAreaLimit = 0.00165;  // valves.port_area_limit
	P.Gamma = 1.32;  // cycle.gamma
	P.GasConstant = 287.0;  // cycle.gas_constant
	P.IntakeTemperature = 340.0;  // cycle.intake_temperature
	P.FullLoadIntakePressure = 95000.0;  // cycle.full_load_intake_pressure
	P.AirFuelRatio = 12.5;  // cycle.air_fuel_ratio
	P.FuelLhv = 43000000.0;  // cycle.fuel_lhv
	P.HeatReleaseEfficiency = 0.75;  // cycle.heat_release_efficiency
	P.WiebeA = 5.0;  // cycle.wiebe_a
	P.WiebeM = 2.0;  // cycle.wiebe_m
	P.BurnDurationBase = 45.0;  // cycle.burn_duration_base
	P.BurnDurationPer1000Rpm = 6.0;  // cycle.burn_duration_per_1000rpm
	P.IgnitionDelay = 6.0;  // cycle.ignition_delay
	P.AdvanceMax = 30.0;  // cycle.advance_max
	P.AdvanceStartRpm = 400.0;  // cycle.advance_start_rpm
	P.AdvanceFullRpm = 2600.0;  // cycle.advance_full_rpm
	P.FmepA = 97000.0;  // cycle.fmep_a
	P.FmepB = 15000.0;  // cycle.fmep_b
	P.FmepC = 5000.0;  // cycle.fmep_c
	P.ExhaustBackPressure = 105000.0;  // cycle.exhaust_back_pressure
	P.NoloadIntakeFloor = 8000.0;  // cycle.noload_intake_floor
	P.HeatSigmaFullLoad = 0.03;  // variation.heat_sigma_full_load
	P.HeatSigmaNoLoad = 0.08;  // variation.heat_sigma_no_load
	P.PhaseSigma = 1.5;  // variation.phase_sigma
	P.FlowNoise = 0.04;  // variation.flow_noise
	P.AmbientPressure = 101325.0;  // gas.ambient_pressure
	P.AmbientTemperature = 288.0;  // gas.ambient_temperature
	P.ExhaustGamma = 1.34;  // gas.exhaust_gamma
	P.ManifoldTemperature = 1000.0;  // gas.manifold_temperature
	P.PipeTemperature = 900.0;  // gas.pipe_temperature
	P.MufflerTemperature = 750.0;  // gas.muffler_temperature
	P.WallLossScale = 8.0;  // gas.wall_loss_scale
	P.RunnerLength = 0.12;  // exhaust.runner_length
	P.RunnerDiameter = 0.046;  // exhaust.runner_diameter
	P.ManifoldDiameter = 0.08;  // exhaust.manifold_diameter
	P.ManifoldClosedEnd = 0.08;  // exhaust.manifold_closed_end
	P.CylinderPitch = 0.141;  // exhaust.cylinder_pitch
	P.ManifoldTail = 0.2;  // exhaust.manifold_tail
	P.PipeLength = 1.1;  // exhaust.pipe_length
	P.PipeDiameter = 0.08;  // exhaust.pipe_diameter
	P.MufflerLength = 0.85;  // muffler.length
	P.MufflerDiameter = 0.27;  // muffler.diameter
	P.BafflePosition = 0.45;  // muffler.baffle_position
	P.BaffleHoleArea = 0.004;  // muffler.baffle_hole_area
	P.BaffleThickness = 0.004;  // muffler.baffle_thickness
	P.BaffleLoss = 0.8;  // muffler.baffle_loss
	P.OutletLength = 0.15;  // muffler.outlet_length
	P.OutletDiameter = 0.09;  // muffler.outlet_diameter
	P.EndReflectionAtKa1 = 0.45;  // radiation.end_reflection_at_ka1
	P.EndCorrection = 0.61;  // radiation.end_correction
	P.OutletHeight = 1.88;  // radiation.outlet_height
	P.OutletOffset = 0.861;  // radiation.outlet_offset
	P.ListenerDistanceBehind = 7.0;  // listener.distance_behind
	P.ListenerHeight = 1.7;  // listener.height
	P.SampleRate = 48000.0;  // output.sample_rate
	P.FullScalePressure = 4.0;  // output.full_scale_pressure
	P.UeReferenceDistance = 1.0;  // output.ue_reference_distance
	P.UeFullScalePressure = 40.0;  // output.ue_full_scale_pressure
	P.FiringOrder[0] = 1;
	P.FiringOrder[1] = 8;
	P.FiringOrder[2] = 5;
	P.FiringOrder[3] = 10;
	P.FiringOrder[4] = 3;
	P.FiringOrder[5] = 7;
	P.FiringOrder[6] = 6;
	P.FiringOrder[7] = 11;
	P.FiringOrder[8] = 2;
	P.FiringOrder[9] = 9;
	P.FiringOrder[10] = 4;
	P.FiringOrder[11] = 12;
	P.Seed = 1311943u;  // variation.seed
	return P;
}

HL230Sound::FIntakeParams HL230Sound::DefaultIntakeParams()
{
	FIntakeParams I;
	I.ValveOpen = 350.0;  // intake.valve_open
	I.ValveDiameter = 0.055;  // intake.valve_diameter
	I.LiftMax = 0.014;  // intake.lift_max
	I.DischargeCoefficient = 0.65;  // intake.discharge_coefficient
	I.PortAreaLimit = 0.002;  // intake.port_area_limit
	I.ResidualTemperature = 900.0;  // intake.residual_temperature
	I.AirTemperature = 310.0;  // intake.air_temperature
	I.Gamma = 1.4;  // intake.gamma
	I.RunnerLength = 0.25;  // intake.runner_length
	I.RunnerDiameter = 0.05;  // intake.runner_diameter
	I.PlenumVolume = 0.004;  // intake.plenum_volume
	I.PlenumLength = 0.28;  // intake.plenum_length
	I.CarbArea = 0.0042;  // intake.carb_area
	I.CarbLength = 0.12;  // intake.carb_length
	I.ThrottleCd = 0.8;  // intake.throttle_cd
	I.DuctLengthFront = 0.55;  // intake.duct_length_front
	I.DuctLengthRear = 0.75;  // intake.duct_length_rear
	I.DuctDiameter = 0.08;  // intake.duct_diameter
	I.CleanerVolume = 0.012;  // intake.cleaner_volume
	I.CleanerDiameter = 0.25;  // intake.cleaner_diameter
	I.OutletLength = 0.45;  // intake.outlet_length
	I.OutletDiameter = 0.08;  // intake.outlet_diameter
	I.TrimTime = 0.1;  // intake.trim_time
	I.ThroatDiameter = 0.052;  // intake.throat_diameter
	I.ThroatsPerCarb = 2.0;  // intake.throats_per_carb
	I.HissLighthillK = 3e-05;  // intake.hiss_lighthill_k
	I.HissStrouhal = 0.2;  // intake.hiss_strouhal
	I.WallLossScale = 2.0;  // intake.wall_loss_scale
	I.FlowNoise = 0.04;  // intake.flow_noise
	I.HissUpdate = 64;  // intake.hiss_update
	I.Seed = 2718281u;  // intake.seed
	return I;
}
