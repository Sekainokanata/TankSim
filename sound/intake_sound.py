"""HL 230 intake sound for engine v1: offline reference model.

Added 2026-12-18 in the Duet cloud (本拠のレビュー v3: "エンジン v1 に吸気のモデルを入れる").
Built like the exhaust model in engine_sound.py and from its parts (Section, PsiTable,
Cycle, XorShift32), so the exhaust model and its samples are untouched.

1. Intake valve open (350 .. 590 deg after firing TDC; D 655/31c, D 656/21): every sample
   the cylinder fills (or, early in the overlap, spills back) through the valve as a
   compressible orifice, solved together with the pressure at the valve end of the runner.
   During the valve overlap (350 .. 375 deg) the cylinder is held at the exhaust back
   pressure with residual gas; after the exhaust valve closes the cylinder gas is
   advanced like the exhaust blowdown (adiabatic, mass and energy in or out).
2. Four carburettors (Solex 52 JFF II, two per bank, three cylinders each). Each is a
   digital waveguide network: 3 runners -> manifold (plenum) -> throttle -> carburettor
   horn -> duct -> oil-bath air cleaner -> outlet pipe -> open end.
3. The throttle is a quasi-steady compressible orifice between the manifold and the
   carburettor horn (choked below 0.53 of the upstream pressure), solved every sample
   with the waves arriving at both sides. Its area is set every sample so that the mean
   manifold pressure is the v1 intake-valve-closing pressure for the current rpm and load
   (the same pressure the exhaust model's closed cycle uses): mean mass flow = trapped air
   of the v1 cycle, area = that flow / orifice flow per unit area at that pressure ratio.
   So the intake follows the v1 load: at part load the throttle is choked and passes only
   the parts of the manifold pulses that lift the manifold above the critical ratio.
4. The open outlet reflects and radiates like the exhaust outlet; the four outlets are
   summed into one monopole at the intake grille (tank_common engine_deck.intake_grille):
   p = 1 / (4 pi r) * d(mdot)/dt, in pascals 1 m away (Pa*m).

Pipe waves are gauge pressures relative to the ambient pressure; the manifold therefore
carries the (negative) mean manifold pressure as a DC part. The wall-loss filters of the
runners and the manifold act on each wave minus half of the target mean gauge pressure, so
the pulses lose energy like in the exhaust pipes while the mean is held (the exhaust model
removes DC at the radiation and does not need this). Downstream of the throttle the mean
is ambient and the loss filters are the plain exhaust ones. All volume velocities in the intake pipes are
mass flow / rho_ref with rho_ref = ambient pressure / (R * air temperature).

The C++ version (UE/.../EngineSound/HL230IntakeModel.*) follows the same steps in the same
order and draws the same random numbers.

Usage:
    python sound/intake_sound.py --rpm 1500 --load 0.5 --seconds 2 --out x.wav
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import engine_sound as ES  # noqa: E402

CLOSED, SOURCE, JUNCTION, OPEN, THROTTLE = range(5)
UNIT_CYLS = ((1, 2, 3), (4, 5, 6), (7, 8, 9), (10, 11, 12))   # carburettor -> cylinders
UNIT_FRONT = (True, False, True, False)                       # cylinders 1 and 7 are at the flywheel (front)


class Unit:
    """One carburettor: runners x3 -> plenum -> throttle -> horn -> duct -> cleaner -> outlet."""

    def __init__(self, p: dict, fs: float, front: bool):
        gas = (p["intake.gamma"], p["cycle.gas_constant"], p["gas.ambient_pressure"], p["intake.wall_loss_scale"])
        t = p["intake.air_temperature"]
        area = lambda d: math.pi / 4.0 * d * d
        a_run = area(p["intake.runner_diameter"])
        a_pl = p["intake.plenum_volume"] / p["intake.plenum_length"]
        a_carb = p["intake.carb_area"]
        a_duct = area(p["intake.duct_diameter"])
        a_cl = area(p["intake.cleaner_diameter"])
        a_out = area(p["intake.outlet_diameter"])
        r_out = math.sqrt(a_out / math.pi)
        duct = p["intake.duct_length_front"] if front else p["intake.duct_length_rear"]
        S = []   # fixed order shared with C++
        for k in range(1, 4):
            S.append(ES.Section(f"R{k}", p["intake.runner_length"], a_run, t, gas, fs))
        S.append(ES.Section("PL", p["intake.plenum_length"], a_pl, t, gas, fs))
        S.append(ES.Section("H", p["intake.carb_length"], a_carb, t, gas, fs))
        S.append(ES.Section("D", duct, a_duct, t, gas, fs))
        S.append(ES.Section("CL", p["intake.cleaner_volume"] / a_cl, a_cl, t, gas, fs))
        S.append(ES.Section("O", p["intake.outlet_length"] + p["radiation.end_correction"] * r_out,
                            a_out, t, gas, fs))
        self.sections = S
        self.dc_h = [0.0] * len(S)   # mean (DC) part of each travelling wave, held through the loss filter
        ix = {s.name: i for i, s in enumerate(S)}
        N = [(JUNCTION, [(ix["R1"], 1), (ix["R2"], 1), (ix["R3"], 1), (ix["PL"], 0)]),
             (THROTTLE, [(ix["PL"], 1), (ix["H"], 0)]),
             (JUNCTION, [(ix["H"], 1), (ix["D"], 0)]),
             (JUNCTION, [(ix["D"], 1), (ix["CL"], 0)]),
             (JUNCTION, [(ix["CL"], 1), (ix["O"], 0)]),
             (OPEN, [(ix["O"], 1)])]
        for k in range(1, 4):
            N.append((SOURCE, [(ix[f"R{k}"], 0)]))
        self.nodes = N
        self.runner_ix = [ix[f"R{k}"] for k in range(1, 4)]
        self.ipl, self.ih = ix["PL"], ix["H"]
        self.runner_Z = S[ix["R1"]].Z
        c0 = math.sqrt(1.4 * 287.0 * p["gas.ambient_temperature"])
        f1 = c0 / (2.0 * math.pi * r_out)
        self.open_b = ES.one_pole_for_ratio(p["radiation.end_reflection_at_ka1"], 2.0 * math.pi * f1 / fs)
        self.open_state = 0.0
        self.U = [0.0] * 3      # volume velocity from each valve into its runner (+ = back into the pipe)
        self.Ut = 0.0           # volume velocity through the throttle into the manifold
        self.u_out = 0.0        # volume velocity leaving the outlet (+ = out of the pipe)
        self.p_hiss = 0.0       # jet noise of the throttle gap, written into the horn (Pa, wave variable)
        self.hiss = [0.0] * 6   # b0 b1 b2 a1 a2 (0 = no low-pass) and the noise scale (sqrt(W) per unit of noise)
        self.hz = [0.0] * 5     # previous noise value, x1 x2 y1 y2 of the low-pass
        self.n = 0
        self.arr_a = [0.0] * len(S)
        self.arr_b = [0.0] * len(S)

    def fill_dc(self, p_gauge: float):
        """Start with the manifold side (runners, plenum) at a mean gauge pressure."""
        self.set_dc(p_gauge)
        for i in self.runner_ix + [self.ipl]:
            s = self.sections[i]
            h = 0.5 * p_gauge
            s.fwd.buf = [h] * len(s.fwd.buf)
            s.bwd.buf = [h] * len(s.bwd.buf)
            s.lf = s.lb = h

    def set_dc(self, p_gauge: float):
        """Mean gauge pressure of the manifold side (runners, plenum): each wave carries half."""
        h = 0.5 * p_gauge
        for i in self.runner_ix + [self.ipl]:
            self.dc_h[i] = h

    def arrive(self):
        S = self.sections
        n = self.n
        arr_a, arr_b = self.arr_a, self.arr_b
        for i, s in enumerate(S):
            # wall loss acts on the wave minus its mean part, so the mean manifold pressure is held
            hd = (1.0 - s.g) * self.dc_h[i]
            buf, m = s.fwd.buf, s.fwd.mask
            x = buf[(n - s.di) & m] * (1.0 - s.df) + buf[(n - s.di - 1) & m] * s.df
            s.lf = (1.0 - s.b) * (s.g * x + hd) + s.b * s.lf
            arr_b[i] = s.lf
            buf, m = s.bwd.buf, s.bwd.mask
            x = buf[(n - s.di) & m] * (1.0 - s.df) + buf[(n - s.di - 1) & m] * s.df
            s.lb = (1.0 - s.b) * (s.g * x + hd) + s.b * s.lb
            arr_a[i] = s.lb

    def scatter(self) -> float:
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
            elif kind == THROTTLE:
                spl, sh = S[self.ipl], S[self.ih]
                spl.bwd.buf[n & spl.bwd.mask] = arr_b[self.ipl] + spl.Z * self.Ut
                sh.fwd.buf[n & sh.fwd.mask] = arr_a[self.ih] - sh.Z * self.Ut + self.p_hiss
            elif kind == SOURCE:
                si, e = ends[0]
                s = S[si]
                s.fwd.buf[n & s.fwd.mask] = arr_a[si] + s.Z * self.U[vk]
                vk += 1
            elif kind == OPEN:
                si, e = ends[0]
                s = S[si]
                a = arr_b[si]
                self.open_state = -(1.0 - self.open_b) * a + self.open_b * self.open_state
                s.bwd.buf[n & s.bwd.mask] = self.open_state
                self.u_out = (a - self.open_state) / s.Z
        self.n = n + 1
        return self.u_out


class IntakeModel:
    """12 intake valves, 4 carburettors. Set rpm and load, call process() once per sample."""

    VALVE_ITER = 24
    THROTTLE_ITER = 24

    def __init__(self, p: dict, fs: float | None = None):
        self.p = p
        self.fs = float(fs or p["output.sample_rate"])
        self.cyc = ES.Cycle(p)
        self.fire_deg = ES.firing_angles(p)
        self.units = [Unit(p, self.fs, f) for f in UNIT_FRONT]
        self.rng = ES.XorShift32(int(p["intake.seed"]))
        self.ivo = p["intake.valve_open"]
        self.ivc = 720.0 + p["valves.intake_close"]
        self.evc = p["valves.exhaust_close"]
        self.lift = p["intake.lift_max"]
        self.dv = p["intake.valve_diameter"]
        self.cd = p["intake.discharge_coefficient"]
        self.a_port = p["intake.port_area_limit"]
        self.p_amb = p["gas.ambient_pressure"]
        self.t_air = p["intake.air_temperature"]
        self.t_res = p["intake.residual_temperature"]
        self.p_back = p["cycle.exhaust_back_pressure"]
        self.R = p["cycle.gas_constant"]
        self.rho_ref = self.p_amb / (self.R * self.t_air)
        self.flow_noise = p["intake.flow_noise"]
        self.cd_t = p["intake.throttle_cd"]
        self.a_t_max = p["intake.carb_area"]
        self.psi_c = ES.PsiTable(self.cyc.g)            # cylinder gas
        self.psi_a = ES.PsiTable(p["intake.gamma"])     # air through the throttle
        self.noload_rpm0, self.noload_step = ES.NOLOAD_RPM0, ES.NOLOAD_STEP
        self.noload_tab = [self.cyc.noload_intake(ES.NOLOAD_RPM0 + i * ES.NOLOAD_STEP) for i in range(ES.NOLOAD_N)]
        # trapped air per cylinder per cycle per pascal of manifold pressure (the v1 closed cycle)
        self.m_per_pa = self.cyc.volume(p["valves.intake_close"]) / (self.R * self.cyc.t_ivc)
        self.theta = 0.0
        self.rpm = 0.0
        self.load = 0.0
        self.live = [None] * 12     # [p, T, m] while the intake valve is open
        self.u_prev = [0.0] * 4
        self.a_throttle = 0.0       # last throttle area (m2), for checks
        self.trim = 0.0             # log of the throttle area correction (slow integrator, see process)
        self.trim_rate = 1.0 / p["intake.trim_time"]
        self.p_target = 0.0
        self.hiss_k = p["intake.hiss_lighthill_k"]
        self.hiss_st = p["intake.hiss_strouhal"]
        self.hiss_n = int(p["intake.hiss_update"])
        self.gap_perimeter = p["intake.throats_per_carb"] * math.pi * p["intake.throat_diameter"]
        self.ns = 0
        self.pm_tau = 0.25 * p["intake.trim_time"]   # low-pass of the measured manifold pressure
        self.pm_lp1 = self.pm_lp2 = 0.0
        self.started = False

    def manifold_target(self) -> float:
        """The v1 intake-valve-closing pressure (ExhaustModel.intake_pressure), Pa absolute."""
        x = (self.rpm - self.noload_rpm0) / self.noload_step
        x = min(max(x, 0.0), ES.NOLOAD_N - 1.0)
        i = min(int(x), ES.NOLOAD_N - 2)
        f = x - i
        p0 = self.noload_tab[i] * (1.0 - f) + self.noload_tab[i + 1] * f
        return p0 + self.load * (self.cyc.p_full - p0)

    def throttle_area(self, p_m: float) -> float:
        """Throttle area that passes the v1 trapped air of 3 cylinders at manifold pressure p_m."""
        mdot = 3.0 * self.m_per_pa * p_m * self.rpm / 120.0
        k = self.cd_t * self.p_amb / math.sqrt(self.R * self.t_air) * self.psi_a(p_m / self.p_amb)
        if k <= 0.0:
            return self.a_t_max
        return min(mdot / k, self.a_t_max)

    def valve_area(self, phi: float) -> float:
        s = math.sin(math.pi * (phi - self.ivo) / (self.ivc - self.ivo))
        return min(math.pi * self.dv * self.lift * s * s, self.a_port)

    def valve_flow(self, area: float, pc: float, tc: float, a: float, z: float) -> float:
        """Mass flow through an intake valve (kg/s, + = out of the cylinder into the runner).
        pv = p_amb + 2a + Z U, U = mdot / rho_ref; bisection between pc and p0 = p_amb + 2a."""
        if area <= 0.0:
            return 0.0
        psi_t = self.psi_c
        R = self.R
        p0 = max(self.p_amb + 2.0 * a, 1000.0)
        lo, hi = (pc, p0) if pc < p0 else (p0, pc)
        rho = self.rho_ref
        k_out = area * pc / math.sqrt(R * tc)
        k_in = area / math.sqrt(R * self.t_air)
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

    def throttle_flow(self, area: float, a_m: float, z_m: float, a_h: float, z_h: float) -> float:
        """Volume velocity through the throttle into the manifold (m3/s at rho_ref).
        Manifold side pm = p_amb + 2 a_m + Z_m U, horn side ph = p_amb + 2 a_h - Z_h U;
        U = mdot(ph -> pm) / rho_ref. The root lies between 0 and the U that makes pm = ph."""
        if area <= 0.0:
            return 0.0
        u0 = 2.0 * (a_h - a_m) / (z_m + z_h)
        lo, hi = (0.0, u0) if u0 > 0.0 else (u0, 0.0)
        k = area * self.cd_t / math.sqrt(self.R * self.t_air) / self.rho_ref
        psi_t = self.psi_a
        pa = self.p_amb
        for _ in range(self.THROTTLE_ITER):
            u = 0.5 * (lo + hi)
            pm = max(pa + 2.0 * a_m + z_m * u, 1000.0)
            ph = max(pa + 2.0 * a_h - z_h * u, 1000.0)
            f = k * ph * psi_t(pm / ph) if ph >= pm else -k * pm * psi_t(ph / pm)
            if u - f < 0.0:
                lo = u
            else:
                hi = u
        u = 0.5 * (lo + hi)
        pm = max(pa + 2.0 * a_m + z_m * u, 1000.0)
        ph = max(pa + 2.0 * a_h - z_h * u, 1000.0)
        return k * ph * psi_t(pm / ph) if ph >= pm else -k * pm * psi_t(ph / pm)

    def hiss_coefficients(self, u: Unit, area: float):
        """Jet noise of the throttle gap (Lighthill): W = K rho U^8 A / c^5 = K M^5 mdot U^2,
        spectrum S(f) = C f^2 / (1 + (f/fp)^4) with fp = St U / (2 h), h = gap width,
        and integral W. Made from differenced white noise (S ~ f^2) through a Butterworth
        low-pass at fp, scaled to sqrt(W) and written into the horn as a pressure wave."""
        h = u.hiss
        h[0] = h[1] = h[2] = h[3] = h[4] = h[5] = 0.0
        if self.hiss_k <= 0.0 or area <= 0.0:
            return
        zpl, zh = u.sections[u.ipl].Z, u.sections[u.ih].Z
        pm = self.p_amb + 2.0 * u.arr_b[u.ipl] + zpl * u.Ut
        ph = self.p_amb + 2.0 * u.arr_a[u.ih] - zh * u.Ut
        pu, pd = (ph, pm) if u.Ut >= 0.0 else (pm, ph)
        gm = self.p["intake.gamma"]
        pe = max(pd, pu * (2.0 / (gm + 1.0)) ** (gm / (gm - 1.0)))
        if pu <= pe:
            return
        mach = math.sqrt(2.0 / (gm - 1.0) * ((pu / pe) ** ((gm - 1.0) / gm) - 1.0))
        tj = self.t_air / (1.0 + 0.5 * (gm - 1.0) * mach * mach)
        uj = mach * math.sqrt(gm * self.R * tj)
        mdot = self.rho_ref * abs(u.Ut)
        w = self.hiss_k * mach ** 5 * mdot * uj * uj
        if w <= 0.0:
            return
        dh = 2.0 * area / self.gap_perimeter
        fp = self.hiss_st * uj / dh
        c = w / (fp ** 3 * math.pi / (2.0 * math.sqrt(2.0)))
        h[5] = math.sqrt(c * self.fs ** 3 / (8.0 * math.pi * math.pi)) * math.sqrt(zh)
        if fp < 0.45 * self.fs:
            k = math.tan(math.pi * fp / self.fs)
            nrm = 1.0 / (1.0 + math.sqrt(2.0) * k + k * k)
            h[0] = k * k * nrm
            h[1] = 2.0 * h[0]
            h[2] = h[0]
            h[3] = 2.0 * (k * k - 1.0) * nrm
            h[4] = (1.0 - math.sqrt(2.0) * k + k * k) * nrm

    def process(self, extra_deg: float = 0.0):
        """One sample. Returns (pressure 1 m from the intake grille, Pa; dmdot/dt of each carburettor).
        extra_deg is added to this sample's crank step, as in ExhaustModel (phase locking in UE)."""
        if not self.started:
            g = self.manifold_target() - self.p_amb
            for u in self.units:
                u.fill_dc(g)
            self.pm_lp1 = self.pm_lp2 = self.p_amb + g
            self.started = True
        dtheta = self.rpm * 6.0 / self.fs + extra_deg
        th0 = self.theta
        th1 = th0 + dtheta
        dt = 1.0 / self.fs
        cyc = self.cyc
        g = cyc.g
        R = self.R
        # 1. events: intake valve opening / closing
        phis = [0.0] * 12
        for c in range(12):
            phi0 = (th0 - self.fire_deg[c]) % 720.0
            phi1 = (th1 - self.fire_deg[c]) % 720.0
            phis[c] = phi1
            if self.live[c] is None and phi0 < self.ivo <= phi1:
                v = cyc.volume(phi1)
                self.live[c] = [self.p_back, self.t_res, self.p_back * v / (R * self.t_res)]
            if self.live[c] is not None and (phi1 >= self.ivc or phi1 < phi0):
                self.live[c] = None
        # 2. waves arriving at every pipe end
        for u in self.units:
            u.arrive()
        # 3. throttles, then every open valve (implicit with its runner)
        self.p_target = self.manifold_target()
        for u in self.units:
            u.set_dc(self.p_target - self.p_amb)
        # the filling of this model draws a little less (or more) than the v1 trapped air, so a slow
        # integrator corrects the throttle area until the mean manifold pressure is the v1 one
        pm = 0.0
        for u in self.units:
            pm += self.p_amb + 2.0 * u.arr_b[u.ipl] + u.sections[u.ipl].Z * u.Ut
        # the pulses are taken out first (two one-pole low-passes), or the area would follow them
        a_lp = dt / self.pm_tau
        self.pm_lp1 += (0.25 * pm - self.pm_lp1) * a_lp
        self.pm_lp2 += (self.pm_lp1 - self.pm_lp2) * a_lp
        err = (self.p_target - self.pm_lp2) / self.p_target
        self.trim = min(max(self.trim + err * self.trim_rate * dt, -2.0), 2.0)
        area_t = min(self.throttle_area(self.p_target) * math.exp(self.trim), self.a_t_max)
        self.a_throttle = area_t
        for u in self.units:
            u.Ut = self.throttle_flow(area_t, u.arr_b[u.ipl], u.sections[u.ipl].Z,
                                      u.arr_a[u.ih], u.sections[u.ih].Z)
        for ui, cyls in enumerate(UNIT_CYLS):
            unit = self.units[ui]
            for k, cyl in enumerate(cyls):
                c = cyl - 1
                if self.live[c] is None:
                    unit.U[k] = 0.0
                    continue
                pc, tc, m = self.live[c]
                phi1 = phis[c]
                area = self.cd * self.valve_area(phi1)
                mdot = self.valve_flow(area, pc, tc, unit.arr_a[unit.runner_ix[k]], unit.runner_Z)
                if phi1 < self.evc:
                    pass                                   # overlap: held at the exhaust back pressure
                else:
                    v = cyc.volume(phi1)
                    dvdt = cyc.dvolume(phi1) * dtheta * self.fs
                    t_in = tc if mdot >= 0.0 else self.t_air
                    dp = -g * pc * dvdt / v - g * R * t_in * mdot / v
                    pc = max(pc + dp * dt, 1000.0)
                    m = max(m - mdot * dt, 1e-7)
                    tc = pc * v / (m * R)
                    self.live[c] = [pc, tc, m]
                noise = (2.0 * self.rng.uniform() - 1.0) * math.sqrt(3.0)
                unit.U[k] = mdot / self.rho_ref * (1.0 + self.flow_noise * noise)
        # 4. jet noise of each throttle gap (coefficients every hiss_update samples)
        upd = (self.ns % self.hiss_n) == 0
        for u in self.units:
            if upd:
                self.hiss_coefficients(u, area_t)
            r = (2.0 * self.rng.uniform() - 1.0) * math.sqrt(3.0)
            h, z = u.hiss, u.hz
            x = h[5] * (r - z[0])
            z[0] = r
            if h[0] != 0.0:
                y = h[0] * x + h[1] * z[1] + h[2] * z[2] - h[3] * z[3] - h[4] * z[4]
                z[2], z[1] = z[1], x
                z[4], z[3] = z[3], y
            else:
                y = x
                z[1] = z[2] = z[3] = z[4] = 0.0
            u.p_hiss = y
        self.ns += 1
        self.theta = th1 % 720.0
        # 5. scattering, radiation at the four outlets
        dmdt = []
        for i, u in enumerate(self.units):
            uo = u.scatter()
            dmdt.append((uo - self.u_prev[i]) * self.fs * self.rho_ref)
            self.u_prev[i] = uo
        return sum(dmdt) / (4.0 * math.pi), dmdt

    def manifold_pressure(self, ui: int) -> float:
        """Pressure at the manifold side of the throttle (absolute, Pa), for checks."""
        u = self.units[ui]
        return self.p_amb + 2.0 * u.arr_b[u.ipl] + u.sections[u.ipl].Z * u.Ut


def render(p: dict, rpm, load, preroll: float = 0.6, probe: bool = False):
    """rpm, load: sequences per output sample (the first value is held for the preroll).
    Returns the pressure 1 m from the grille (list, Pa) and, with probe, per-sample
    (manifold pressure of unit 0, throttle area)."""
    m = IntakeModel(p)
    n_pre = int(preroll * m.fs)
    out = []
    pm, at = [], []
    n = len(rpm)
    for i in range(n_pre + n):
        j = max(i - n_pre, 0)
        m.rpm = float(rpm[j])
        m.load = float(load[j])
        pa, _ = m.process()
        if i >= n_pre:
            out.append(pa)
            if probe:
                pm.append(m.manifold_pressure(0))
                at.append(m.a_throttle)
    return (out, pm, at) if probe else out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--rpm", type=float, default=1500.0)
    ap.add_argument("--load", type=float, default=0.5)
    ap.add_argument("--seconds", type=float, default=1.0)
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    p = ES.load_params()
    n = int(a.seconds * p["output.sample_rate"])
    y, pm, at = render(p, [a.rpm] * n, [a.load] * n, probe=True)
    print(f"{a.rpm:.0f} rpm load {a.load:.2f}: {ES.spl(y):.1f} dB at 1 m, manifold "
          f"{sum(pm[n//2:])/len(pm[n//2:])/1e5:.3f} bar (target {IntakeModel(p).cyc.p_full/1e5:.2f} at full load), "
          f"throttle {at[-1]*1e4:.2f} cm2")
    if a.out:
        ES.write_wav(Path(a.out), y, int(p["output.sample_rate"]), p["output.full_scale_pressure"])


if __name__ == "__main__":
    main()
