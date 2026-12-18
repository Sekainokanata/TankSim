"""Write the OpenFOAM (v1912) rhoCentralFoam case for the muzzle brake blast.

Quarter model (symmetry planes y = 0 and z = 0; the ports open towards ±y).
x along the bore, x = 0 at the rear face of the brake. Solids (barrel tube,
brake) are cut out of a graded Cartesian block mesh with topoSet + subsetMesh,
so walls are stair-stepped at the fine cell size. Inflow: a patch across the
bore at x = X_IN carrying the gas state at the muzzle as it decays (see
inflow()). Gas: air-equivalent single gas (see README.md).
Usage: python make_case.py CASE_DIR [--dx 0.0125] [--end 3.5e-3]"""
import argparse, json, math
from pathlib import Path
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
P = yaml.safe_load(open(HERE.parent / "cad" / "params" / "hull.yaml", encoding="utf-8"))
MB = {k: v["value"] / 1000 if v["unit"] == "mm" else v["value"] for k, v in P["muzzle_brake"].items()}
GN = {k: v["value"] / 1000 if v["unit"] == "mm" else v["value"] for k, v in P["gun"].items()}

# ---- muzzle gas state (estimates, see README.md section 2) -------------------
CHARGE = 2.50          # kg, Digl.R.P. (weapon.yaml, H.Dv. 481/60)
E_CHEM = 3.6e6         # J/kg (weapon.yaml)
M_PROJ, V0 = 10.2, 773.0
HEAT = 0.18            # share of chemical energy lost to the barrel (weapon.yaml)
GAM_P, R_P = 1.25, 330.0   # propellant gas (typical nitrocellulose/DEGN products)
CASE_VOL = 0.0090      # m3 chamber volume, estimate (cartridge case 88 x 571 mm)
GAM_A, R_A, CP_A = 1.4, 287.0, 1004.5
P_ATM, T_ATM = 1.0e5, 293.15

def muzzle_state():
    bore_a = math.pi * (GN["bore"] / 2) ** 2
    vol = CASE_VOL + bore_a * GN["bore_length"]
    e_int = CHARGE * E_CHEM * (1 - HEAT) - 0.5 * M_PROJ * V0 ** 2 - CHARGE * V0 ** 2 / 6
    p = e_int * (GAM_P - 1) / vol
    rho = CHARGE / vol
    T = p / (rho * R_P)
    return dict(bore_area=bore_a, volume=vol, e_int=e_int, p=p, rho=rho, T=T)

def inflow(t_end, n=200):
    """Air-equivalent inflow: same mass flux and same total enthalpy flux as the
    propellant gas. p decays exponentially; time constant from the charge mass."""
    s = muzzle_state()
    mdot0 = s["rho"] * V0 * s["bore_area"]
    h0 = GAM_P / (GAM_P - 1) * R_P * s["T"]          # J/kg static enthalpy of the real gas
    T_air0 = h0 / CP_A
    p_air0 = s["rho"] * R_A * T_air0
    tau = CHARGE / (mdot0 * GAM_P)                    # total mass released = CHARGE
    t = np.linspace(0, t_end, n)
    p = p_air0 * np.exp(-t / tau)
    T = T_air0 * (p / p_air0) ** ((GAM_A - 1) / GAM_A)
    return dict(state=s, mdot0=mdot0, T_air0=T_air0, p_air0=p_air0, tau=tau, t=t, p=p, T=T)

def header(cls, obj, loc=None):
    l = f'    location    "{loc}";\n' if loc else ""
    return ("FoamFile\n{\n    version     2.0;\n    format      ascii;\n"
            f"    class       {cls};\n{l}    object      {obj};\n}}\n\n")

def grading(L, d0, d1):
    """Cells and simpleGrading expansion (last/first) for length L from size d0 to d1."""
    if abs(d1 - d0) < 1e-9:
        return max(1, round(L / d0)), 1.0
    n = max(1, round(L * math.log(d1 / d0) / (d1 - d0)))
    return n, d1 / d0

def write(case, dx, t_end, coarse=0.08, write_dt=5e-6, x_lo=-2.0, x_hi=2.5, r_out=2.0, fine=(-0.2, 0.5), r_fine=0.25):
    case = Path(case)
    for d in ("system", "constant", "0.orig"):
        (case / d).mkdir(parents=True, exist_ok=True)
    X_IN = -0.30
    xs = [x_lo, fine[0], fine[1], x_hi]; ys = [0.0, r_fine, r_out]
    gx = [grading(fine[0] - x_lo, coarse, dx), (round((fine[1] - fine[0]) / dx), 1.0),
          grading(x_hi - fine[1], dx, coarse)]
    gy = [(round(r_fine / dx), 1.0), grading(r_out - r_fine, dx, coarse)]
    verts, idx = [], {}
    for k, z in enumerate(ys):
        for j, y in enumerate(ys):
            for i, x in enumerate(xs):
                idx[i, j, k] = len(verts); verts.append((x, y, z))
    blocks, faces = [], {"symY": [], "symZ": [], "far": []}
    for i in range(3):
        for j in range(2):
            for k in range(2):
                v = [idx[i, j, k], idx[i+1, j, k], idx[i+1, j+1, k], idx[i, j+1, k],
                     idx[i, j, k+1], idx[i+1, j, k+1], idx[i+1, j+1, k+1], idx[i, j+1, k+1]]
                n = (gx[i][0], gy[j][0], gy[k][0]); g = (gx[i][1], gy[j][1], gy[k][1])
                blocks.append(f"    hex ({' '.join(map(str, v))}) ({n[0]} {n[1]} {n[2]}) simpleGrading ({g[0]:.6g} {g[1]:.6g} {g[2]:.6g})")
                if j == 0: faces["symY"].append((v[0], v[1], v[5], v[4]))
                if k == 0: faces["symZ"].append((v[0], v[3], v[2], v[1]))
                if j == 1: faces["far"].append((v[3], v[7], v[6], v[2]))
                if k == 1: faces["far"].append((v[4], v[5], v[6], v[7]))
                if i == 0: faces["far"].append((v[0], v[4], v[7], v[3]))
                if i == 2: faces["far"].append((v[1], v[2], v[6], v[5]))
    fs = lambda L: "\n".join(f"            ({' '.join(map(str, f))})" for f in L)
    (case / "system/blockMeshDict").write_text(header("dictionary", "blockMeshDict") +
        "convertToMeters 1;\n\nvertices\n(\n" + "\n".join(f"    ({x:g} {y:g} {z:g})" for x, y, z in verts) +
        "\n);\n\nblocks\n(\n" + "\n".join(blocks) + "\n);\n\nedges ();\n\nboundary\n(\n"
        f"    symY {{ type symmetryPlane; faces (\n{fs(faces['symY'])}\n        ); }}\n"
        f"    symZ {{ type symmetryPlane; faces (\n{fs(faces['symZ'])}\n        ); }}\n"
        f"    far  {{ type patch; faces (\n{fs(faces['far'])}\n        ); }}\n"
        "    walls { type wall; faces (); }\n);\n\nmergePatchPairs ();\n", encoding="utf-8")
    # solids
    ro_b, rb = GN["muzzle_od"] / 2, GN["bore"] / 2
    Lb, ro, rh = MB["length"], MB["outer_diameter"] / 2, MB["bore_hole"] / 2
    tb, lc, hp = MB["baffle_thickness"], MB["chamber_length"], MB["port_height"]
    x_rw = Lb - 2 * lc - 2 * tb
    ch = [(x_rw + k * (lc + tb), x_rw + k * (lc + tb) + lc) for k in range(2)]
    acts = [
        ("solid", "new", f"cylinderToCell; p1 ({x_lo - 1} 0 0); p2 ({X_IN} 0 0); radius {ro_b};"),
        ("solid", "add", f"cylinderAnnulusToCell; p1 ({X_IN - 0.01} 0 0); p2 (0 0 0); outerRadius {ro_b}; innerRadius {rb};"),
        ("solid", "add", f"cylinderAnnulusToCell; p1 (0 0 0); p2 ({Lb} 0 0); outerRadius {ro}; innerRadius {rh};"),
    ]
    for a, b in ch:
        acts.append(("solid", "subtract", f"cylinderToCell; p1 ({a} 0 0); p2 ({b} 0 0); radius {ro - 0.018};"))
        acts.append(("solid", "subtract", f"boxToCell; box ({a} -1 {-hp/2}) ({b} 1 {hp/2});"))
    acts.append(("fluid", "new", "cellToCell; set solid;"))
    acts.append(("fluid", "invert", None))
    txt = header("dictionary", "topoSetDict") + "actions\n(\n"
    for name, action, src in acts:
        if src is None:
            txt += f"    {{ name {name}; type cellSet; action {action}; }}\n"
        else:
            st, rest = src.split(";", 1)
            txt += f"    {{ name {name}; type cellSet; action {action}; source {st}; {rest.strip()} }}\n"
    txt += ");\n"
    (case / "system/topoSetDict").write_text(txt, encoding="utf-8")
    (case / "system/topoSetDict.patches").write_text(header("dictionary", "topoSetDict") + "actions\n(\n"
        f"    {{ name inletF; type faceSet; action new; source patchToFace; patch walls; }}\n"
        f"    {{ name inletF; type faceSet; action subset; source boxToFace; box ({X_IN-0.08} -0.01 -0.01) ({X_IN+0.08} {rb+0.005} {rb+0.005}); }}\n"
        f"    {{ name inletF; type faceSet; action subset; source normalToFace; normal (-1 0 0); cos 0.99; }}\n"
        f"    {{ name brakeF; type faceSet; action new; source patchToFace; patch walls; }}\n"
        f"    {{ name brakeF; type faceSet; action subset; source boxToFace; box ({-0.6*dx} -1 -1) ({Lb+dx} 1 1); }}\n"
        ");\n", encoding="utf-8")
    (case / "system/createPatchDict").write_text(header("dictionary", "createPatchDict") +
        "pointSync false;\n\npatches\n(\n"
        "    { name inlet; patchInfo { type patch; } constructFrom set; set inletF; }\n"
        "    { name brake; patchInfo { type wall; } constructFrom set; set brakeF; }\n);\n", encoding="utf-8")
    # inflow tables
    fl = inflow(t_end * 1.05)
    tab = lambda vals: "(\n" + "\n".join(f"            ({t:.6e} {v:.6e})" for t, v in zip(fl["t"], vals)) + "\n        )"
    bf = lambda typ, inlet: (
        "boundaryField\n{\n    symY { type symmetryPlane; }\n    symZ { type symmetryPlane; }\n"
        f"    far {{ {typ} }}\n    walls {{ {{w}} }}\n    brake {{ {{w}} }}\n    inlet {{ {inlet} }}\n}}\n")
    (case / "0.orig/p").write_text(header("volScalarField", "p", "0") + f"dimensions [1 -1 -2 0 0 0 0];\n\ninternalField uniform {P_ATM};\n\n" +
        bf("type waveTransmissive; field p; phi phi; rho rho; psi thermo:psi; gamma 1.4; fieldInf 1e5; lInf 1; value uniform 1e5;",
           f"type uniformFixedValue; uniformValue table {tab(fl['p'])}; value uniform {fl['p'][0]:.6e};").replace("{w}", "type zeroGradient;"), encoding="utf-8")
    (case / "0.orig/T").write_text(header("volScalarField", "T", "0") + f"dimensions [0 0 0 1 0 0 0];\n\ninternalField uniform {T_ATM};\n\n" +
        bf(f"type inletOutlet; inletValue uniform {T_ATM}; value uniform {T_ATM};",
           f"type uniformFixedValue; uniformValue table {tab(fl['T'])}; value uniform {fl['T'][0]:.6e};").replace("{w}", "type zeroGradient;"), encoding="utf-8")
    (case / "0.orig/U").write_text(header("volVectorField", "U", "0") + "dimensions [0 1 -1 0 0 0 0];\n\ninternalField uniform (0 0 0);\n\n" +
        bf("type inletOutlet; inletValue uniform (0 0 0); value uniform (0 0 0);",
           f"type fixedValue; value uniform ({V0} 0 0);").replace("{w}", "type slip;"), encoding="utf-8")
    (case / "constant/thermophysicalProperties").write_text(header("dictionary", "thermophysicalProperties", "constant") +
        "thermoType\n{\n    type hePsiThermo; mixture pureMixture; transport const; thermo hConst;\n"
        "    equationOfState perfectGas; specie specie; energy sensibleInternalEnergy;\n}\n\n"
        f"mixture\n{{\n    specie {{ molWeight {8314.47/R_A:.4f}; }}\n    thermodynamics {{ Cp {CP_A}; Hf 0; }}\n"
        "    transport { mu 0; Pr 1; }\n}\n", encoding="utf-8")
    (case / "constant/turbulenceProperties").write_text(header("dictionary", "turbulenceProperties", "constant") + "simulationType laminar;\n", encoding="utf-8")
    (case / "system/fvSchemes").write_text(header("dictionary", "fvSchemes") +
        "fluxScheme Kurganov;\n\nddtSchemes { default Euler; }\n\ngradSchemes { default Gauss linear; }\n\n"
        "divSchemes\n{\n    default none;\n    div(tauMC) Gauss linear;\n}\n\nlaplacianSchemes { default Gauss linear corrected; }\n\n"
        "interpolationSchemes\n{\n    default linear;\n    reconstruct(rho) vanLeer;\n    reconstruct(U) vanLeerV;\n    reconstruct(T) vanLeer;\n}\n\n"
        "snGradSchemes { default corrected; }\n", encoding="utf-8")
    (case / "system/fvSolution").write_text(header("dictionary", "fvSolution") +
        "solvers\n{\n    \"(rho|rhoU|rhoE)\" { solver diagonal; }\n    U { solver smoothSolver; smoother GaussSeidel; nSweeps 2; tolerance 1e-9; relTol 0.01; }\n"
        "    e { $U; tolerance 1e-10; relTol 0; }\n}\n", encoding="utf-8")
    # probes on circles about the brake centre
    xc = Lb / 2; th = np.arange(0, 181, 15)
    pr = []
    meta = []
    for R in (1.0, 1.5):
        for t in th:
            c, s = math.cos(math.radians(t)), math.sin(math.radians(t))
            pr.append((xc + R * c, max(R * s, 0.006), 0.006)); meta.append(("horizontal", R, int(t)))
            pr.append((xc + R * c, 0.006, max(R * s, 0.006))); meta.append(("vertical", R, int(t)))
    (case / "probes_meta.json").write_text(json.dumps({"x_centre": xc, "points": pr, "meta": meta}, indent=1), encoding="utf-8")
    plist = "\n".join(f"            ({x:.4f} {y:.4f} {z:.4f})" for x, y, z in pr)
    (case / "system/controlDict").write_text(header("dictionary", "controlDict") +
        "application rhoCentralFoam;\nstartFrom latestTime;\nstartTime 0;\nstopAt endTime;\n"
        f"endTime {t_end};\ndeltaT 1e-8;\nwriteControl adjustableRunTime;\nwriteInterval {write_dt:.3e};\n"
        "purgeWrite 0;\nwriteFormat binary;\nwritePrecision 8;\nwriteCompression off;\ntimeFormat general;\ntimePrecision 8;\n"
        "runTimeModifiable false;\nadjustTimeStep yes;\nmaxCo 0.4;\nmaxDeltaT 1e-5;\n", encoding="utf-8")
    # No function objects: the Ubuntu 24.04 OpenFOAM 1912 package stops on any of them
    # ("error in IOstream sha1"). Fields are written every WRITE_DT and sampled by sample.py.
    (case / "inflow.json").write_text(json.dumps({k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in fl.items()}, indent=1), encoding="utf-8")
    (case / "Allrun").write_text("""#!/bin/bash
# Mesh and run. Needs OpenFOAM v1912 (or newer ESI version) in the environment.
cd "$(dirname "$0")"
NP=${NP:-4}
blockMesh > log.blockMesh 2>&1 || exit 1
topoSet > log.topoSet 2>&1 || exit 1
subsetMesh fluid -patch walls -overwrite > log.subsetMesh 2>&1 || exit 1
topoSet -dict system/topoSetDict.patches > log.topoSet2 2>&1 || exit 1
createPatch -overwrite > log.createPatch 2>&1 || exit 1
rm -rf 0 && cp -r 0.orig 0
checkMesh > log.checkMesh 2>&1
if [ "$NP" -gt 1 ]; then
  decomposePar -force > log.decomposePar 2>&1 || exit 1
  mpirun --allow-run-as-root --oversubscribe -np $NP rhoCentralFoam -parallel > log.rhoCentralFoam 2>&1
else
  rhoCentralFoam > log.rhoCentralFoam 2>&1
fi
""", encoding="utf-8")
    (case / "system/decomposeParDict").write_text(header("dictionary", "decomposeParDict") +
        "numberOfSubdomains 4;\nmethod scotch;\n", encoding="utf-8")
    return fl

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("case")
    ap.add_argument("--dx", type=float, default=0.0125); ap.add_argument("--end", type=float, default=3.5e-3)
    ap.add_argument("--coarse", type=float, default=0.08)
    a = ap.parse_args()
    fl = write(a.case, a.dx, a.end, a.coarse)
    print(json.dumps({k: fl[k] for k in ("mdot0", "T_air0", "p_air0", "tau")} | {"state": fl["state"]}, indent=1))
