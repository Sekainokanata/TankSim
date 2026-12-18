"""HL 230 exhaust sound, first version: offline reference model.

From each firing notification to the pressure at a listener, with no recorded
material:

1. Firing notification of cylinder c (the crank passes its firing TDC):
   one-zone thermodynamics of the closed part of the cycle (intake valve
   closing -> exhaust valve opening) with a Wiebe heat release gives the
   cylinder state when the exhaust valve opens.
2. Exhaust valve open (135..375 deg after firing TDC, D 656/21): every sample
   the cylinder empties through the valve (compressible orifice flow, valve
   area from a sin^2 lift curve). The mass flow becomes a volume velocity
   source at the valve end of the cylinder's exhaust runner.
3. Each bank (cylinders 1-6 and 7-12, 120 deg apart within a bank) is a
   digital waveguide network: 6 runners, the manifold, the pipe through the
   rear plate, a two-chamber muffler and the outlet pipe. Junctions scatter by
   the admittance (area / (rho c)) of the pipes they join; walls lose energy
   through a one-pole filter per pipe.
4. The open outlet reflects through a one-pole filter fitted to the unflanged
   pipe; the volume velocity leaving it radiates as a monopole,
   p = rho0 / (4 pi r) dU/dt, in pascals at the listener.

The C++ version (UE/TankSim/Source/TankSim/EngineSound/HL230ExhaustModel.*)
follows the same steps in the same order and draws the same random numbers,
so the two can be compared sample by sample (sound/cpp_check).

Usage (from the repository root, with cad/.venv):
    python sound/engine_sound.py                # calibration table + the WAVs
    python sound/engine_sound.py --calibrate    # power check only
    python sound/engine_sound.py --rpm 1200 --load 0.3 --seconds 4 --out x.wav
"""
from __future__ import annotations

import argparse
import math
import struct
import sys
import wave
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
PARAMS = ROOT / "cad" / "params"
OUT = Path(__file__).resolve().parent / "out"

PS = 735.49875  # W per metric horsepower


# ---------------------------------------------------------------- parameters

def load_params() -> dict:
    """Flat dict 'section.name' -> value, from engine.yaml and engine_sound.yaml."""
    out = {}
    for name in ("engine", "engine_sound"):
        with open(PARAMS / f"{name}.yaml", encoding="utf-8") as f:
            raw = yaml.safe_load(f)
        prefix = "geom" if name == "engine" else ""
        for section, entries in raw.items():
            for key, entry in entries.items():
                sec = f"{prefix}_{section}" if prefix else section
                v = entry["value"]
                if isinstance(v, str):  # PyYAML (YAML 1.1) reads 1.0e5 without a sign as text
                    try:
                        v = float(v)
                    except ValueError:
                        pass
                out[f"{sec}.{key}"] = v
    return out


def firing_angles(p: dict) -> list[float]:
    """Firing TDC of cylinders 1..12 in the 0..720 cycle, as EngineCrankDriver."""
    order = [int(x) for x in str(p["geom_engine.firing_order"]).split("-")]
    ang = [0.0] * 12
    for k, cyl in enumerate(order):
        ang[cyl - 1] = 30.0 + 60.0 * k
    return ang


# --------------------------------------------------------------- random numbers

class XorShift32:
    """Same generator as the C++ side so both draw identical sequences."""

    def __init__(self, seed: int):
        self.x = (seed & 0xFFFFFFFF) or 1

    def uniform(self) -> float:
        x = self.x
        x ^= (x << 13) & 0xFFFFFFFF
        x ^= x >> 17
        x ^= (x << 5) & 0xFFFFFFFF
        self.x = x
        return x / 4294967296.0

    def gauss(self) -> float:
        # Irwin-Hall with 4 uniforms, scaled to unit variance
        s = self.uniform() + self.uniform() + self.uniform() + self.uniform()
        return (s - 2.0) * math.sqrt(3.0)


# ------------------------------------------------------------------ helpers

def one_pole_for_ratio(ratio: float, omega: float) -> float:
    """Pole b of H = (1-b)/(1 - b z^-1) with |H(e^jw)| = ratio (0 < ratio <= 1)."""
    if ratio >= 0.999999:
        return 0.0
    r2 = ratio * ratio
    k = 1.0 - r2 * math.cos(omega)
    q = 1.0 - r2
    return (k - math.sqrt(max(k * k - q * q, 0.0))) / q


PSI_N = 4096
NOLOAD_RPM0, NOLOAD_STEP, NOLOAD_N = 300.0, 50.0, 65   # 300..3500 rpm


class PsiTable:
    """psi() sampled on PSI_N points between the critical ratio and 1 (no pow per sample)."""

    def __init__(self, g: float):
        self.crit = (2.0 / (g + 1.0)) ** (g / (g - 1.0))
        self.choked = psi(0.0, g)
        self.scale = (PSI_N - 1) / (1.0 - self.crit)
        self.tab = [psi(self.crit + i / self.scale, g) for i in range(PSI_N)]
        self.tab[-1] = 0.0

    def __call__(self, pr: float) -> float:
        if pr <= self.crit:
            return self.choked
        if pr >= 1.0:
            return 0.0
        x = (pr - self.crit) * self.scale
        i = int(x)
        if i >= PSI_N - 1:
            return 0.0
        f = x - i
        return self.tab[i] * (1.0 - f) + self.tab[i + 1] * f


def psi(pr: float, g: float) -> float:
    """Compressible orifice flow function, mdot = Cd A p0 / sqrt(R T0) * psi(p/p0)."""
    crit = (2.0 / (g + 1.0)) ** (g / (g - 1.0))
    if pr <= crit:
        return math.sqrt(g) * (2.0 / (g + 1.0)) ** ((g + 1.0) / (2.0 * (g - 1.0)))
    if pr >= 1.0:
        return 0.0
    if pr > 0.999:  # linear near zero pressure difference (the exact curve has infinite slope)
        return psi(0.999, g) * (1.0 - pr) / 0.001
    return math.sqrt(2.0 * g / (g - 1.0) * (pr ** (2.0 / g) - pr ** ((g + 1.0) / g)))


# ------------------------------------------------------------- engine cycle

class Cycle:
    """Cylinder geometry and the closed-cycle thermodynamics."""

    def __init__(self, p: dict):
        self.bore = p["geom_engine.bore"] / 1000.0
        self.stroke = p["geom_engine.stroke"] / 1000.0
        self.cr = p["geom_engine.compression_ratio"]
        self.rod = p["geom_rods.length"] / 1000.0
        self.crank = self.stroke / 2.0
        self.area = math.pi / 4.0 * self.bore ** 2
        self.vd = self.area * self.stroke
        self.vc = self.vd / (self.cr - 1.0)
        self.n_cyl = int(p["geom_engine.cylinders"])
        self.g = p["cycle.gamma"]
        self.R = p["cycle.gas_constant"]
        self.t_ivc = p["cycle.intake_temperature"]
        self.p_full = p["cycle.full_load_intake_pressure"]
        self.afr = p["cycle.air_fuel_ratio"]
        self.lhv = p["cycle.fuel_lhv"]
        self.eta = p["cycle.heat_release_efficiency"]
        self.wa = p["cycle.wiebe_a"]
        self.wm = p["cycle.wiebe_m"]
        self.burn0 = p["cycle.burn_duration_base"]
        self.burn1 = p["cycle.burn_duration_per_1000rpm"]
        self.delay = p["cycle.ignition_delay"]
        self.adv_max = p["cycle.advance_max"]
        self.adv_lo = p["cycle.advance_start_rpm"]
        self.adv_hi = p["cycle.advance_full_rpm"]
        self.fa, self.fb, self.fc = p["cycle.fmep_a"], p["cycle.fmep_b"], p["cycle.fmep_c"]
        self.p_back = p["cycle.exhaust_back_pressure"]
        self.p_floor = p["cycle.noload_intake_floor"]
        self.ivc = p["valves.intake_close"]
        self.evo = p["valves.exhaust_open"]

    def volume(self, phi_deg: float) -> float:
        th = math.radians(phi_deg)
        s = math.sin(th)
        x = self.crank * (1.0 - math.cos(th)) + self.rod - math.sqrt(self.rod ** 2 - (self.crank * s) ** 2)
        return self.vc + self.area * x

    def dvolume(self, phi_deg: float) -> float:
        """dV/dphi in m3 per degree."""
        th = math.radians(phi_deg)
        s, c = math.sin(th), math.cos(th)
        lam = self.crank / self.rod
        dx = self.crank * (s + lam * s * c / math.sqrt(1.0 - (lam * s) ** 2))
        return self.area * dx * math.pi / 180.0

    def advance(self, rpm: float) -> float:
        f = (rpm - self.adv_lo) / (self.adv_hi - self.adv_lo)
        return self.adv_max * min(max(f, 0.0), 1.0)

    def fmep(self, rpm: float) -> float:
        n = rpm / 1000.0
        return self.fa + self.fb * n + self.fc * n * n

    def wiebe(self, phi: float, start: float, dur: float) -> float:
        if phi <= start:
            return 0.0
        y = (phi - start) / dur
        return 1.0 - math.exp(-self.wa * y ** (self.wm + 1.0))

    def closed_cycle(self, rpm: float, p_ivc: float, heat_scale: float = 1.0, phase: float = 0.0):
        """Integrate IVC -> EVO in 0.5 deg steps. Returns (p_evo, T_evo, mass, imep_closed)."""
        v = self.volume(self.ivc)
        m_air = p_ivc * v / (self.R * self.t_ivc)
        mass = m_air * (1.0 + 1.0 / self.afr)
        q_tot = self.eta * heat_scale * m_air / self.afr * self.lhv
        start = -self.advance(rpm) + self.delay + phase
        dur = self.burn0 + self.burn1 * rpm / 1000.0
        g = self.g
        p = p_ivc
        work = 0.0
        h = 0.5
        n = int(round((self.evo - self.ivc) / h))
        phi = self.ivc
        xb = self.wiebe(phi, start, dur)
        for _ in range(n):
            v0 = self.volume(phi)
            v1 = self.volume(phi + h)
            xb1 = self.wiebe(phi + h, start, dur)
            dq = q_tot * (xb1 - xb)
            dv = v1 - v0
            vm = 0.5 * (v0 + v1)
            dp = ((g - 1.0) * dq - g * p * dv) / vm
            work += (p + 0.5 * dp) * dv
            p += dp
            phi += h
            xb = xb1
        v = self.volume(self.evo)
        t = p * v / (mass * self.R)
        return p, t, mass, work / self.vd

    def bmep(self, rpm: float, p_ivc: float) -> float:
        _, _, _, imep = self.closed_cycle(rpm, p_ivc)
        return imep - (self.p_back - p_ivc) - self.fmep(rpm)

    def noload_intake(self, rpm: float) -> float:
        """Intake pressure at which brake torque is zero (free running / idle)."""
        lo, hi = self.p_floor, self.p_full
        for _ in range(30):
            mid = 0.5 * (lo + hi)
            if self.bmep(rpm, mid) > 0.0:
                hi = mid
            else:
                lo = mid
        return 0.5 * (lo + hi)

    def power(self, rpm: float, p_ivc: float) -> float:
        return self.bmep(rpm, p_ivc) * self.vd * self.n_cyl * rpm / 120.0


# ----------------------------------------------------------- waveguide network

class Delay:
    __slots__ = ("buf", "mask")

    def __init__(self, length: float):
        size = 1
        while size < length + 4:
            size *= 2
        self.buf = [0.0] * size
        self.mask = size - 1


class Section:
    """One uniform pipe: a delay line each way, a loss filter at each arrival."""

    def __init__(self, name, length, area, temp, gas, fs, loss_extra=1.0):
        g, R, p_amb, scale = gas
        self.name = name
        self.c = math.sqrt(g * R * temp)
        rho = p_amb / (R * temp)
        self.Y = area / (rho * self.c)       # admittance, m3/s per Pa
        self.Z = 1.0 / self.Y
        self.D = length / self.c * fs        # delay in samples
        if self.D < 1.0:
            raise ValueError(f"{name}: delay {self.D:.2f} samples is below 1")
        radius = math.sqrt(area / math.pi)
        alpha = lambda f: scale * 3.0e-5 * math.sqrt(f) / radius  # Np/m (Kinsler & Frey, air)
        f_lo, f_hi = 50.0, 4000.0
        self.g = math.exp(-alpha(f_lo) * length) * loss_extra
        ratio = math.exp(-(alpha(f_hi) - alpha(f_lo)) * length)
        self.b = one_pole_for_ratio(ratio, 2.0 * math.pi * f_hi / fs)
        self.fwd = Delay(self.D)   # travelling from end a to end b
        self.bwd = Delay(self.D)
        self.lf = 0.0              # loss filter state of the wave arriving at b
        self.lb = 0.0              # ... arriving at a
        i = int(self.D)
        self.di = i
        self.df = self.D - i


CLOSED, SOURCE, JUNCTION, OPEN = range(4)


class Bank:
    """Exhaust of one cylinder bank: runners 1..6 -> manifold -> pipe -> muffler -> outlet."""

    def __init__(self, p: dict, fs: float):
        gas = (p["gas.exhaust_gamma"], p["cycle.gas_constant"], p["gas.ambient_pressure"],
               p["gas.wall_loss_scale"])
        t_m, t_p, t_f = p["gas.manifold_temperature"], p["gas.pipe_temperature"], p["gas.muffler_temperature"]
        area = lambda d: math.pi / 4.0 * d * d
        a_man = area(p["exhaust.manifold_diameter"])
        a_run = area(p["exhaust.runner_diameter"])
        a_pipe = area(p["exhaust.pipe_diameter"])
        a_muf = area(p["muffler.diameter"])
        a_hole = p["muffler.baffle_hole_area"]
        a_out = area(p["muffler.outlet_diameter"])
        L = p["muffler.length"]
        t_b = p["muffler.baffle_thickness"]
        pos = p["muffler.baffle_position"]
        r_hole = math.sqrt(a_hole / math.pi)
        r_out = math.sqrt(a_out / math.pi)

        S = []  # sections, in a fixed order shared with C++
        S.append(Section("M0", p["exhaust.manifold_closed_end"], a_man, t_m, gas, fs))
        for k in range(1, 6):
            S.append(Section(f"M{k}", p["exhaust.cylinder_pitch"], a_man, t_m, gas, fs))
        S.append(Section("M6", p["exhaust.manifold_tail"], a_man, t_m, gas, fs))
        for k in range(1, 7):
            S.append(Section(f"R{k}", p["exhaust.runner_length"], a_run, t_m, gas, fs))
        S.append(Section("P", p["exhaust.pipe_length"], a_pipe, t_p, gas, fs))
        S.append(Section("C1", L * pos - t_b / 2.0, a_muf, t_f, gas, fs))
        S.append(Section("B", t_b + 2.0 * 0.85 * r_hole, a_hole, t_f, gas, fs, p["muffler.baffle_loss"]))
        S.append(Section("C2", L * (1.0 - pos) - t_b / 2.0, a_muf, t_f, gas, fs))
        S.append(Section("O", p["muffler.outlet_length"] + p["radiation.end_correction"] * r_out,
                         a_out, t_f, gas, fs))
        self.sections = S
        ix = {s.name: i for i, s in enumerate(S)}
        # nodes: (type, [(section index, end 'a'=0 / 'b'=1), ...])
        N = [(CLOSED, [(ix["M0"], 0)])]
        for k in range(1, 7):
            N.append((JUNCTION, [(ix[f"M{k-1}"], 1), (ix[f"M{k}"], 0), (ix[f"R{k}"], 1)]))
        N.append((JUNCTION, [(ix["M6"], 1), (ix["P"], 0)]))
        N.append((JUNCTION, [(ix["P"], 1), (ix["C1"], 0)]))
        N.append((JUNCTION, [(ix["C1"], 1), (ix["B"], 0)]))
        N.append((JUNCTION, [(ix["B"], 1), (ix["C2"], 0)]))
        N.append((JUNCTION, [(ix["C2"], 1), (ix["O"], 0)]))
        N.append((OPEN, [(ix["O"], 1)]))
        self.valve_nodes = []
        self.runner_ix = [ix[f"R{k}"] for k in range(1, 7)]
        for k in range(1, 7):
            self.valve_nodes.append(len(N))
            N.append((SOURCE, [(ix[f"R{k}"], 0)]))
        self.nodes = N
        self.out_section = S[ix["O"]]
        self.runner_Z = S[ix["R1"]].Z
        # open end: |R| = end_reflection_at_ka1 where k a = 1 in ambient air
        c0 = math.sqrt(1.4 * 287.0 * p["gas.ambient_temperature"])
        f1 = c0 / (2.0 * math.pi * r_out)
        self.open_b = one_pole_for_ratio(p["radiation.end_reflection_at_ka1"], 2.0 * math.pi * f1 / fs)
        self.open_state = 0.0
        self.U = [0.0] * 6          # volume velocity injected at each valve, m3/s
        self.p_valve = [0.0] * 6    # gauge pressure at each valve (last sample), Pa
        self.u_out = 0.0            # volume velocity leaving the outlet, m3/s
        self.n = 0
        self.arr_a = [0.0] * len(S)
        self.arr_b = [0.0] * len(S)

    def valve_wave(self, k: int) -> float:
        """Wave arriving this sample at the valve end of runner k (0..5), after arrive()."""
        return self.arr_a[self.runner_ix[k]]

    def step(self) -> float:
        self.arrive()
        return self.scatter()

    def arrive(self):
        """First half of a sample: the waves arriving at every pipe end."""
        S = self.sections
        n = self.n
        arr_a, arr_b = self.arr_a, self.arr_b
        for i, s in enumerate(S):
            buf, m = s.fwd.buf, s.fwd.mask
            x = buf[(n - s.di) & m] * (1.0 - s.df) + buf[(n - s.di - 1) & m] * s.df
            s.lf = s.g * (1.0 - s.b) * x + s.b * s.lf
            arr_b[i] = s.lf
            buf, m = s.bwd.buf, s.bwd.mask
            x = buf[(n - s.di) & m] * (1.0 - s.df) + buf[(n - s.di - 1) & m] * s.df
            s.lb = s.g * (1.0 - s.b) * x + s.b * s.lb
            arr_a[i] = s.lb

    def scatter(self) -> float:
        """Second half: outgoing waves at every node (self.U set for this sample).
        Returns the outlet volume velocity (m3/s, outward)."""
        S = self.sections
        n = self.n
        arr_a, arr_b = self.arr_a, self.arr_b
        vk = 0
        for kind, ends in self.nodes:
            if kind == JUNCTION:
                num = 0.0
                den = 0.0
                for si, e in ends:
                    a = arr_b[si] if e else arr_a[si]
                    num += S[si].Y * a
                    den += S[si].Y
                pj = 2.0 * num / den
                for si, e in ends:
                    s = S[si]
                    if e:
                        s.bwd.buf[n & s.bwd.mask] = pj - arr_b[si]
                    else:
                        s.fwd.buf[n & s.fwd.mask] = pj - arr_a[si]
            elif kind == CLOSED:
                si, e = ends[0]
                s = S[si]
                s.fwd.buf[n & s.fwd.mask] = arr_a[si]
            elif kind == SOURCE:
                si, e = ends[0]
                s = S[si]
                a = arr_a[si]
                out = a + s.Z * self.U[vk]
                s.fwd.buf[n & s.fwd.mask] = out
                self.p_valve[vk] = a + out
                vk += 1
            else:  # OPEN
                si, e = ends[0]
                s = S[si]
                a = arr_b[si]
                self.open_state = -(1.0 - self.open_b) * a + self.open_b * self.open_state
                s.bwd.buf[n & s.bwd.mask] = self.open_state
                self.u_out = (a - self.open_state) / s.Z
        self.n = n + 1
        return self.u_out


# ----------------------------------------------------------------- the model

class ExhaustModel:
    """12 cylinders, 2 banks. Call process() once per sample."""

    def __init__(self, p: dict, fs: float | None = None):
        self.p = p
        self.fs = float(fs or p["output.sample_rate"])
        self.cyc = Cycle(p)
        self.fire_deg = firing_angles(p)
        self.banks = [Bank(p, self.fs), Bank(p, self.fs)]
        self.rng = XorShift32(int(p["variation.seed"]))
        self.evo = p["valves.exhaust_open"]
        self.evc = p["valves.exhaust_close"]
        self.lift = p["valves.exhaust_lift_max"] / 1000.0
        self.dv = p["valves.exhaust_valve_diameter"] / 1000.0
        self.cd = p["valves.discharge_coefficient"]
        self.a_port = p["valves.port_area_limit"]
        self.p_amb = p["gas.ambient_pressure"]
        self.t_man = p["gas.manifold_temperature"]
        self.R = p["cycle.gas_constant"]
        self.rho_man = self.p_amb / (self.R * self.t_man)
        self.rho0 = self.p_amb / (287.0 * p["gas.ambient_temperature"])
        self.sig_full = p["variation.heat_sigma_full_load"]
        self.sig_none = p["variation.heat_sigma_no_load"]
        self.sig_phase = p["variation.phase_sigma"]
        self.flow_noise = p["variation.flow_noise"]
        self.theta = 0.0
        self.rpm = 0.0
        self.load = 0.0
        self.psi = PsiTable(self.cyc.g)
        # intake pressure at no load (idle / free running), tabulated so that the audio
        # thread never runs the bisection
        self.noload_rpm0, self.noload_step = NOLOAD_RPM0, NOLOAD_STEP
        self.noload_tab = [self.cyc.noload_intake(NOLOAD_RPM0 + i * NOLOAD_STEP) for i in range(NOLOAD_N)]
        # per cylinder: pending EVO state (p, T, m) from its last firing, live blowdown state
        self.pending = [None] * 12
        self.live = [None] * 12   # [p, T, m] while the exhaust valve is open
        self.u_prev = [0.0, 0.0]
        self.fired = []           # (sample, cylinder) for checks

    def intake_pressure(self) -> float:
        x = (self.rpm - self.noload_rpm0) / self.noload_step
        x = min(max(x, 0.0), NOLOAD_N - 1.0)
        i = min(int(x), NOLOAD_N - 2)
        f = x - i
        p0 = self.noload_tab[i] * (1.0 - f) + self.noload_tab[i + 1] * f
        return p0 + self.load * (self.cyc.p_full - p0)

    def fire(self, cyl: int):
        """Firing notification of cylinder cyl (1..12): its closed cycle -> state at EVO."""
        sig = self.sig_none + self.load * (self.sig_full - self.sig_none)
        heat = 1.0 + sig * self.rng.gauss()
        phase = self.sig_phase * self.rng.gauss()
        p_evo, t_evo, mass, _ = self.cyc.closed_cycle(self.rpm, self.intake_pressure(), heat, phase)
        self.pending[cyl - 1] = (p_evo, t_evo, mass)

    def valve_area(self, phi: float) -> float:
        s = math.sin(math.pi * (phi - self.evo) / (self.evc - self.evo))
        return min(math.pi * self.dv * self.lift * s * s, self.a_port)

    VALVE_ITER = 24

    def valve_flow(self, area: float, pc: float, tc: float, a: float, z: float) -> float:
        """Mass flow through the valve (kg/s, + = out of the cylinder).

        The valve-end pressure pv and the flow must agree with the pipe: pv = p_amb + 2a + Z U,
        U = mdot / rho. h(pv) = U(pv) - (pv - p0) / Z falls with pv and changes sign between
        pc and p0 = p_amb + 2a, so a fixed number of bisection steps finds it."""
        if area <= 0.0:
            return 0.0
        psi_t = self.psi
        R = self.R
        p0 = max(self.p_amb + 2.0 * a, 1000.0)
        lo, hi = (pc, p0) if pc < p0 else (p0, pc)
        rho = self.rho_man
        k_out = area * pc / math.sqrt(R * tc)
        k_in = area / math.sqrt(R * self.t_man)
        for _ in range(self.VALVE_ITER):
            pv = 0.5 * (lo + hi)
            if pc >= pv:
                md = k_out * psi_t(pv / pc)
            else:
                md = -k_in * pv * psi_t(pc / pv)
            if md / rho - (pv - p0) / z > 0.0:
                lo = pv
            else:
                hi = pv
        pv = 0.5 * (lo + hi)
        if pc >= pv:
            return k_out * psi_t(pv / pc)
        return -k_in * pv * psi_t(pc / pv)

    def process(self, n_index: int = 0):
        """One sample. Returns (pressure at 1 m from one outlet summed over both banks, Pa,
        dU/dt of each bank)."""
        dtheta = self.rpm * 6.0 / self.fs
        th0 = self.theta
        th1 = th0 + dtheta
        dt = 1.0 / self.fs
        cyc = self.cyc
        g = cyc.g
        R = self.R
        phis = []
        # 1. events: firing notifications (closed cycle) and the exhaust valve opening/closing
        for c in range(12):
            phi0 = (th0 - self.fire_deg[c]) % 720.0
            phi1 = (th1 - self.fire_deg[c]) % 720.0
            phis.append(phi1)
            if dtheta > 0.0 and phi1 < phi0:
                self.fire(c + 1)
                self.fired.append((n_index, c + 1))
            if self.live[c] is None and phi0 < self.evo <= phi1 and self.pending[c] is not None:
                self.live[c] = list(self.pending[c])
                self.pending[c] = None
            if self.live[c] is not None and (phi1 >= self.evc or phi1 < phi0):
                self.live[c] = None
        # 2. waves arriving at every pipe end
        for b in self.banks:
            b.arrive()
        # 3. each open valve: solve the flow and the valve-end pressure together (implicit),
        #    then advance the cylinder gas
        for c in range(12):
            bank = self.banks[0 if c < 6 else 1]
            k = c % 6
            if self.live[c] is None:
                bank.U[k] = 0.0
                continue
            pc, tc, m = self.live[c]
            phi1 = phis[c]
            v = cyc.volume(phi1)
            dvdt = cyc.dvolume(phi1) * dtheta * self.fs
            area = self.cd * self.valve_area(phi1)
            mdot = self.valve_flow(area, pc, tc, bank.valve_wave(k), bank.runner_Z)
            t_in = tc if mdot >= 0.0 else self.t_man
            dp = -g * pc * dvdt / v - g * R * t_in * mdot / v
            pc = max(pc + dp * dt, 1000.0)
            m = max(m - mdot * dt, 1e-7)
            tc = pc * v / (m * R)
            self.live[c] = [pc, tc, m]
            noise = (2.0 * self.rng.uniform() - 1.0) * math.sqrt(3.0)
            bank.U[k] = mdot / self.rho_man * (1.0 + self.flow_noise * noise)
        self.theta = th1 % 720.0
        # 4. scattering at every node, radiation at the outlets
        dudt = []
        for b in range(2):
            u = self.banks[b].scatter()
            dudt.append((u - self.u_prev[b]) * self.fs)
            self.u_prev[b] = u
        p1m = self.rho0 / (4.0 * math.pi) * (dudt[0] + dudt[1])
        return p1m, dudt


# ---------------------------------------------------------------- rendering

def render(p: dict, rpm_of_t, load: float, seconds: float, preroll: float = 0.6):
    """Render the listener pressure (Pa) behind the tank. rpm_of_t: t -> rpm."""
    model = ExhaustModel(p)
    fs = model.fs
    dx = p["listener.distance_behind"]
    dy = p["radiation.outlet_offset"]
    dz = p["listener.height"] - p["radiation.outlet_height"]
    r = math.sqrt(dx * dx + dy * dy + dz * dz)
    k = model.rho0 / (4.0 * math.pi * r)
    model.load = load
    n_pre = int(preroll * fs)
    n = int(seconds * fs)
    out = []
    p1m = []
    for i in range(n_pre + n):
        t = (i - n_pre) / fs
        model.rpm = rpm_of_t(max(t, 0.0))
        pa, dudt = model.process(i)
        if i >= n_pre:
            out.append(k * (dudt[0] + dudt[1]))
            p1m.append(pa)
    fired = [(i - n_pre, c) for i, c in model.fired if i >= n_pre]
    return out, p1m, fired, r


def write_wav(path: Path, samples, fs: int, full_scale: float):
    """Write a 16-bit mono WAV, 1.0 = full_scale Pa (the same factor for every WAV).

    Returns the peak |x| / full_scale BEFORE clipping, so a value above 1.0 shows
    that the file clipped (2026-12-17: the old version returned the clipped peak,
    which read 1.00 and hid how far the ramp went over). Clipped samples are
    counted and printed as a warning."""
    path.parent.mkdir(parents=True, exist_ok=True)
    peak = 0.0
    clipped = 0
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(fs)
        frames = bytearray()
        for x in samples:
            y = x / full_scale
            peak = max(peak, abs(y))
            if abs(y) > 1.0:
                clipped += 1
            v = int(round(max(-1.0, min(1.0, y)) * 32767))
            frames += struct.pack("<h", v)
        w.writeframes(bytes(frames))
    if clipped:
        print(f"WARNING {path.name}: {clipped} samples clipped (peak {peak:.2f} of full scale "
              f"{full_scale} Pa). Raise output.full_scale_pressure for every WAV, not this one.")
    return peak


def dbfs(peak: float) -> float:
    return 20.0 * math.log10(max(peak, 1e-12))


class Tee:
    """Print and write the same lines to a log file, so the log always matches the run
    that made the WAVs (2026-12-17: render_log.txt had been edited by hand / left from an
    older run and named a load 0.6 ramp next to a load 0.4 file)."""

    def __init__(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.f = open(path, "w", encoding="utf-8")
        self.path = path

    def __call__(self, line: str = ""):
        print(line)
        self.f.write(line + "\n")
        self.f.flush()

    def close(self):
        self.f.close()


def spl(samples) -> float:
    ms = sum(x * x for x in samples) / max(len(samples), 1)
    return 10.0 * math.log10(max(ms, 1e-30) / (20e-6) ** 2)


def spectrum_png(path: Path, cases, fs: int):
    """Spectra of the rendered cases, with the firing and bank orders marked."""
    try:
        import numpy as np
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    fig, axes = plt.subplots(len(cases), 1, figsize=(10, 3.2 * len(cases)))
    for ax, (label, x, rpm) in zip(np.atleast_1d(axes), cases):
        a = np.asarray(x)
        n = 1 << int(math.log2(len(a)))
        a = a[:n] * np.hanning(n)
        spec = np.abs(np.fft.rfft(a)) * 2.0 / np.sum(np.hanning(n))
        f = np.fft.rfftfreq(n, 1.0 / fs)
        db = 20.0 * np.log10(np.maximum(spec, 1e-9) / 20e-6)
        ax.plot(f, db, lw=0.6, color="#33587a")
        f_fire = rpm / 60.0 * 6.0
        for h, col in ((0.5, "#c06020"), (3.0, "#2a8a4a"), (6.0, "#c03030")):
            ax.axvline(rpm / 60.0 * h, color=col, lw=0.8, ls="--")
        ax.set_xscale("log")
        ax.set_xlim(10, 6000)
        ax.set_ylim(max(db.max() - 70, 0), db.max() + 5)
        ax.set_title(f"{label}: firing {f_fire:.0f} Hz (red), bank {f_fire/2:.0f} Hz (green), cycle {rpm/120:.1f} Hz (orange)")
        ax.set_xlabel("Hz")
        ax.set_ylabel("dB SPL")
        ax.grid(True, which="both", alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    return True


def calibrate(p: dict, log=print):
    cyc = Cycle(p)
    rows = []
    for rpm, target in ((2500, 600), (3000, 700)):
        kw = cyc.power(rpm, cyc.p_full) / 1000.0
        rows.append((rpm, kw, kw * 1000.0 / PS, target))
    log("Full-load power (heat_release_efficiency = %.3f):" % cyc.eta)
    for rpm, kw, ps, target in rows:
        log(f"  {rpm} rpm: {kw:.0f} kW = {ps:.0f} PS (sources: {target} PS, {100*(ps/target-1):+.1f} %)")
    for rpm in (800, 1000, 2000):
        pn = cyc.noload_intake(rpm)
        pe, te, _, imep = cyc.closed_cycle(rpm, pn)
        log(f"  no load {rpm} rpm: intake {pn/1e5:.2f} bar, EVO {pe/1e5:.2f} bar {te-273:.0f} C, "
              f"advance {cyc.advance(rpm):.1f} deg")
    pe, te, _, _ = cyc.closed_cycle(3000, cyc.p_full)
    log(f"  full load 3000 rpm: EVO {pe/1e5:.2f} bar {te-273:.0f} C")
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--calibrate", action="store_true", help="print the power check and stop")
    ap.add_argument("--rpm", type=float)
    ap.add_argument("--load", type=float, default=0.0)
    ap.add_argument("--seconds", type=float, default=4.0)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args(argv)
    p = load_params()
    fs = int(p["output.sample_rate"])
    full = p["output.full_scale_pressure"]
    log = Tee(OUT / "render_log_python.txt") if args.rpm is None and not args.calibrate else print
    calibrate(p, log)
    if args.calibrate:
        return 0
    if args.rpm is not None:
        cases = [(args.out or OUT / f"hl230_{int(args.rpm)}rpm_load{round(args.load * 100):02d}.wav",
                  lambda t: args.rpm, args.load, args.seconds, args.rpm)]
    else:
        cases = []
        for rpm, load in ((800.0, 0.0), (2000.0, 0.5)):
            tag = "idle" if load == 0.0 else f"load{round(load * 100):02d}"   # name from the value
            cases.append((OUT / f"hl230_{int(rpm):04d}rpm_{tag}.wav", lambda t, r=rpm: r, load, 5.0, rpm))
    log(f"WAV full scale: 1.0 = {full} Pa ({20 * math.log10(full / 20e-6):.1f} dB SPL), the same for every WAV")
    plots = []
    for path, rpm_f, load, secs, rpm in cases:
        x, _, fired, r = render(p, rpm_f, load, secs)
        peak = write_wav(path, x, fs, full)
        rate = len(fired) / secs
        log(f"{path.name}: {rpm:.0f} rpm, load {load:.2f}, {spl(x):.1f} dB SPL at {r:.2f} m, "
            f"peak {peak:.2f} of full scale ({dbfs(peak):+.1f} dBFS, {peak * full:.2f} Pa), "
            f"firings {rate:.1f}/s (expected {rpm/120*12:.1f})")
        plots.append((path.stem, x, rpm))
    if spectrum_png(OUT / "spectra.png", plots, fs):
        log(f"spectra: {OUT / 'spectra.png'}")
    if log is not print:
        log.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
