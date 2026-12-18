"""Write the UE-side parameters of the exhaust sound model from the YAML files.

    python sound/gen_ue_params.py

reads cad/params/engine.yaml and cad/params/engine_sound.yaml and writes
UE/TankSim/Source/TankSim/EngineSound/HL230SoundParams.cpp (DefaultParams(), and
DefaultIntakeParams() for the intake model since 2026-12-18).
Run it after changing a value, then rebuild. Values are written with full
precision, so the C++ model sees exactly the numbers the Python model uses.
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import engine_sound as es  # noqa: E402

TARGET = es.ROOT / "UE" / "TankSim" / "Source" / "TankSim" / "EngineSound" / "HL230SoundParams.cpp"

# C++ field <- flat YAML key
FIELDS = [
    ("Bore", "geom_engine.bore"), ("Stroke", "geom_engine.stroke"),
    ("CompressionRatio", "geom_engine.compression_ratio"), ("RodLength", "geom_rods.length"),
    ("ExhaustOpen", "valves.exhaust_open"), ("ExhaustClose", "valves.exhaust_close"),
    ("IntakeClose", "valves.intake_close"), ("ExhaustLiftMax", "valves.exhaust_lift_max"),
    ("ExhaustValveDiameter", "valves.exhaust_valve_diameter"),
    ("DischargeCoefficient", "valves.discharge_coefficient"), ("PortAreaLimit", "valves.port_area_limit"),
    ("Gamma", "cycle.gamma"), ("GasConstant", "cycle.gas_constant"),
    ("IntakeTemperature", "cycle.intake_temperature"),
    ("FullLoadIntakePressure", "cycle.full_load_intake_pressure"), ("AirFuelRatio", "cycle.air_fuel_ratio"),
    ("FuelLhv", "cycle.fuel_lhv"), ("HeatReleaseEfficiency", "cycle.heat_release_efficiency"),
    ("WiebeA", "cycle.wiebe_a"), ("WiebeM", "cycle.wiebe_m"),
    ("BurnDurationBase", "cycle.burn_duration_base"),
    ("BurnDurationPer1000Rpm", "cycle.burn_duration_per_1000rpm"), ("IgnitionDelay", "cycle.ignition_delay"),
    ("AdvanceMax", "cycle.advance_max"), ("AdvanceStartRpm", "cycle.advance_start_rpm"),
    ("AdvanceFullRpm", "cycle.advance_full_rpm"), ("FmepA", "cycle.fmep_a"), ("FmepB", "cycle.fmep_b"),
    ("FmepC", "cycle.fmep_c"), ("ExhaustBackPressure", "cycle.exhaust_back_pressure"),
    ("NoloadIntakeFloor", "cycle.noload_intake_floor"),
    ("HeatSigmaFullLoad", "variation.heat_sigma_full_load"), ("HeatSigmaNoLoad", "variation.heat_sigma_no_load"),
    ("PhaseSigma", "variation.phase_sigma"), ("FlowNoise", "variation.flow_noise"),
    ("AmbientPressure", "gas.ambient_pressure"), ("AmbientTemperature", "gas.ambient_temperature"),
    ("ExhaustGamma", "gas.exhaust_gamma"), ("ManifoldTemperature", "gas.manifold_temperature"),
    ("PipeTemperature", "gas.pipe_temperature"), ("MufflerTemperature", "gas.muffler_temperature"),
    ("WallLossScale", "gas.wall_loss_scale"),
    ("RunnerLength", "exhaust.runner_length"), ("RunnerDiameter", "exhaust.runner_diameter"),
    ("ManifoldDiameter", "exhaust.manifold_diameter"), ("ManifoldClosedEnd", "exhaust.manifold_closed_end"),
    ("CylinderPitch", "exhaust.cylinder_pitch"), ("ManifoldTail", "exhaust.manifold_tail"),
    ("PipeLength", "exhaust.pipe_length"), ("PipeDiameter", "exhaust.pipe_diameter"),
    ("MufflerLength", "muffler.length"), ("MufflerDiameter", "muffler.diameter"),
    ("BafflePosition", "muffler.baffle_position"), ("BaffleHoleArea", "muffler.baffle_hole_area"),
    ("BaffleThickness", "muffler.baffle_thickness"), ("BaffleLoss", "muffler.baffle_loss"),
    ("OutletLength", "muffler.outlet_length"), ("OutletDiameter", "muffler.outlet_diameter"),
    ("EndReflectionAtKa1", "radiation.end_reflection_at_ka1"), ("EndCorrection", "radiation.end_correction"),
    ("OutletHeight", "radiation.outlet_height"), ("OutletOffset", "radiation.outlet_offset"),
    ("ListenerDistanceBehind", "listener.distance_behind"), ("ListenerHeight", "listener.height"),
    ("SampleRate", "output.sample_rate"), ("FullScalePressure", "output.full_scale_pressure"),
    ("UeReferenceDistance", "output.ue_reference_distance"),
    ("UeFullScalePressure", "output.ue_full_scale_pressure"),
]

# FIntakeParams field <- flat YAML key (intake model, sound/intake_sound.py; added 2026-12-18)
INTAKE_FIELDS = [
    ("ValveOpen", "intake.valve_open"), ("ValveDiameter", "intake.valve_diameter"),
    ("LiftMax", "intake.lift_max"), ("DischargeCoefficient", "intake.discharge_coefficient"),
    ("PortAreaLimit", "intake.port_area_limit"), ("ResidualTemperature", "intake.residual_temperature"),
    ("AirTemperature", "intake.air_temperature"), ("Gamma", "intake.gamma"),
    ("RunnerLength", "intake.runner_length"), ("RunnerDiameter", "intake.runner_diameter"),
    ("PlenumVolume", "intake.plenum_volume"), ("PlenumLength", "intake.plenum_length"),
    ("CarbArea", "intake.carb_area"), ("CarbLength", "intake.carb_length"), ("ThrottleCd", "intake.throttle_cd"),
    ("DuctLengthFront", "intake.duct_length_front"), ("DuctLengthRear", "intake.duct_length_rear"),
    ("DuctDiameter", "intake.duct_diameter"), ("CleanerVolume", "intake.cleaner_volume"),
    ("CleanerDiameter", "intake.cleaner_diameter"), ("OutletLength", "intake.outlet_length"),
    ("OutletDiameter", "intake.outlet_diameter"), ("TrimTime", "intake.trim_time"),
    ("ThroatDiameter", "intake.throat_diameter"), ("ThroatsPerCarb", "intake.throats_per_carb"),
    ("HissLighthillK", "intake.hiss_lighthill_k"), ("HissStrouhal", "intake.hiss_strouhal"),
    ("WallLossScale", "intake.wall_loss_scale"), ("FlowNoise", "intake.flow_noise"),
]


def main():
    p = es.load_params()
    order = [int(x) for x in str(p["geom_engine.firing_order"]).split("-")]
    lines = [
        "// Written by sound/gen_ue_params.py from cad/params/engine.yaml and engine_sound.yaml.",
        "// Do not edit: change the YAML and run the script again.",
        "",
        '#include "HL230ExhaustModel.h"',
        '#include "HL230IntakeModel.h"',
        "",
        "HL230Sound::FParams HL230Sound::DefaultParams()",
        "{",
        "\tFParams P;",
    ]
    for field, key in FIELDS:
        lines.append(f"\tP.{field} = {float(p[key])!r};  // {key}")
    for k, cyl in enumerate(order):
        lines.append(f"\tP.FiringOrder[{k}] = {cyl};")
    lines.append(f"\tP.Seed = {int(p['variation.seed'])}u;  // variation.seed")
    lines += ["\treturn P;", "}", ""]
    lines += ["HL230Sound::FIntakeParams HL230Sound::DefaultIntakeParams()", "{", "\tFIntakeParams I;"]
    for field, key in INTAKE_FIELDS:
        lines.append(f"\tI.{field} = {float(p[key])!r};  // {key}")
    lines.append(f"\tI.HissUpdate = {int(p['intake.hiss_update'])};  // intake.hiss_update")
    lines.append(f"\tI.Seed = {int(p['intake.seed'])}u;  // intake.seed")
    lines += ["\treturn I;", "}", ""]
    TARGET.write_bytes(("\r\n".join(lines)).encode("ascii"))  # CRLF like the other UE sources
    print(f"wrote {TARGET}")


if __name__ == "__main__":
    main()
