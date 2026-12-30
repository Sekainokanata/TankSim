"""武装の車内音源を out/interior_sources/ に書き出す(2026-12-17、本拠レビュー v2 の T2)。

  out/interior_sources/interior_sources.json   音源の一覧(位置・向き・時刻・ピーク・信号ファイル)
  out/interior_sources/*.wav                   各音源の信号(float32 モノ、48 kHz、単位は JSON に書く)

座標はすべて tank_common/vehicle_frame.yaml から wsound/layout.py で計算する
(点の定義は vehicle_frame.yaml の weapon_interior。基準点からのずれだけが書いてある)。
信号は乾いた点音源(車内の残響・遮蔽を入れていない)。車内の伝達は車内スレッドの側で掛ける。

    python3 scripts/make_interior_sources.py      (tank_weapon_sound/ で)
"""
import datetime
import json
import math
import sys
from pathlib import Path

import numpy as np
import soundfile as sf

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from wsound import armor, blast, gunmech, layout, mg34, render   # noqa: E402
from wsound.params import FS, P, _load_vframe                     # noqa: E402

OUT = ROOT / "out" / "interior_sources"
OUT.mkdir(parents=True, exist_ok=True)
AZ = [0, 90, 180, 270]

# ---------------------------------------------------------------- 音源の説明
MECH = {   # gunmech のキー -> (日本語の説明、配置の名前、何が鳴るか)
    "breech": ("閉鎖機(垂直鎖栓式の鎖栓と閉鎖機の箱)", "breech_face",
               "開く・閉じる時の鎖栓の当たり、抽筒子の跳ね、装填時の薬莢縁の着座"),
    "breech_gas": ("砲尾から出る残りガス", "breech_face",
                   "閉鎖機が開いた瞬間に砲身から逆流する燃焼ガスの音(排煙の吹き出し)"),
    "cradle": ("揺架と駐退復座機", "cradle", "後座・復座の止まり、閉鎖機の楔の当たりが揺架に伝わる振動"),
    "barrel": ("砲身の砲尾側", "barrel_breech_end", "発射と後座で砲身が鳴る振動(砲尾側の端で代表)"),
    "floor": ("旋回床", "case_floor", "空薬莢が床に落ちて当たる振動"),
    "case": ("空薬莢", "case_floor", "空薬莢そのものの鳴り(床に落ちて跳ねる)"),
    "deflector": ("薬莢受けの板", "deflector", "抽出された空薬莢が当たって落ちる板"),
    "rack": ("弾薬架", "ammo_rack", "装填手が次弾を引き出す時の弾と架の当たり"),
    "switch": ("安全装置(射撃回路のスイッチ)", "safety_switch", "閉鎖後に装填手が安全装置を戻す音"),
}
ARMOR_JA = {"mantlet": "砲防盾", "front": "砲塔前面", "side_L": "砲塔左側面", "side_R": "砲塔右側面",
            "rear": "砲塔後面", "roof": "砲塔天板"}
MG_JA = {"mg_receiver": "機関部の外筒(遊底が緩衝器に当たる・閉鎖・抽筒)",
         "mg_mount": "銃架(同軸は防盾の内側の架、車体は前面の装甲板)",
         "mg_link": "弾帯のリンク(送り)", "mg_chute": "空薬莢のシュート・袋の枠",
         "port_blast": "銃眼から入る銃口の爆風(−26 dB)"}


def r6(v):
    return [round(float(c), 4) for c in v]


def where(name, el=0.0):
    """位置の記述: 付き方、砲塔 0/90/180/270° の vehicle 座標、砲塔座標、砲の座標。"""
    att = layout.attach(name)
    d = {"layout": name, "attach": att,
         "pos_vehicle_by_az": {str(a): r6(layout.point(name, a, el)) for a in AZ}}
    if att != "hull":
        d["turret_uvw"] = r6(layout.turret_uvw(name, el))
    if att == "gun":
        d["gun_svw"] = r6(layout.gun_svw(name))
    sp = layout._spec(name)
    if "normal" in sp:
        d["normal_vehicle_by_az"] = {str(a): r6(layout.normal(name, a, el)) for a in AZ}
    return d


def peak_db(x):
    p = float(np.max(np.abs(x)))
    return round(20 * math.log10(max(p, 1e-12) / 2e-5), 1)


def write(fname, x):
    sf.write(OUT / fname, np.asarray(x, np.float32), FS, subtype="FLOAT")
    return fname


def first_time(x, frac=0.01):
    a = np.abs(x)
    i = int(np.argmax(a > frac * a.max())) if a.max() > 0 else 0
    return round(i / FS, 4)


fr = _load_vframe()
sources = []

# ---------------------------------------------------------------- 主砲の発射と装填(Pzgr. 39、6 s)
dur = 6.0
n = int(dur * FS)
src, pos, ev, rc, Ftr = gunmech.sequence("Pzgr39", dur)
for k, s in src.items():
    ja, lay, what = MECH[k]
    fn = write(f"gun_{k}_Pzgr39.wav", s)
    sources.append({"id": f"gun_{k}", "group": "main_gun_mechanism", "name_ja": ja, "what": what,
                    **where(lay), "signal": fn, "unit": "Pa*m", "peak_db_at_1m": peak_db(s),
                    "first_sound_s": first_time(s), "generator": f"wsound.gunmech.sequence -> src['{k}']",
                    "status": "estimated"})

# ---------------------------------------------------------------- 砲塔装甲 6 面(爆風の圧力と砲耳の力で鳴る)
eb = blast.energy_budget("Pzgr39")
MZ = np.array(P("positions", "muzzle"), float)
a_src, a_pos, a_info = armor.interior(eb["E_blast"], MZ, [1, 0, 0], n, Ftr)
for k, s in a_src.items():
    face = k.replace("armor_", "")
    tav = P("turret_armor", face)
    fn = write(f"{k}_Pzgr39.wav", s)
    sources.append({"id": k, "group": "turret_armor", "name_ja": ARMOR_JA[face] + "の振動",
                    "what": "外の爆風が装甲を叩く力と砲耳の後座の力で鳴る板の振動を、内向きの点音源にしたもの",
                    **where(f"armor_{face}"), "size_m": tav["size"], "signal": fn, "unit": "Pa*m",
                    "peak_db_at_1m": peak_db(s), "first_sound_s": first_time(s),
                    "blast_on_face": a_info.get(face), "generator": "wsound.armor.interior",
                    "status": "estimated"})

# ---------------------------------------------------------------- 装填手ハッチ(開口として渡す)
hz = np.array(layout.point("loader_hatch"), float)
c, s_el, r = blast.direction_terms(MZ, [1, 0, 0], hz)
f, inf = blast.muzzle_event(eb["E_blast"], r, c, s_el)
ta = blast.arrival_time(r, inf["E_dir"])
outside = render.bl_event(f, ta, 0.05, n)
fn = write("hatch_outside_free_field_Pzgr39.wav", outside)
sources.append({"id": "loader_hatch_aperture", "group": "aperture", "name_ja": "装填手ハッチ(開口)",
                "what": "ハッチの外側の自由音場の爆風(Pa、点音源ではない)。開口モデル(縁の回折)の入力に使う",
                **where("loader_hatch"), "normal_vehicle_by_az": {str(a): [0.0, 0.0, 1.0] for a in AZ},
                "radius_m": {"open": P("gun", "hatch_radius"), "closed_leak": P("gun", "leak_radius")},
                "signal": fn, "unit": "Pa (ハッチの中心、外側の自由音場)", "peak_db": peak_db(outside),
                "outside_peak_kpa": round(inf["peak_pa"] / 1e3, 1), "arrival_s": round(ta, 5),
                "distance_from_muzzle_m": round(r, 3),
                "current_model": "wsound.armor.hatch_leak_tf(点音源の近似)。車内スレッドで開口モデルに置き換える予定",
                "generator": "wsound.blast.muzzle_event + bl_event", "status": "estimated"})

# ---------------------------------------------------------------- 排煙装置(信号はまだ作っていない)
sources.append({"id": "turret_fan", "group": "ventilation", "name_ja": "砲塔の排煙装置(換気扇)",
                "what": "砲塔天板の右後ろの排煙扇。閉鎖機を開けた時の燃焼ガスを外へ出す。風量 12 m³/min",
                **where("turret_fan"), "normal_vehicle_by_az": {str(a): [0.0, 0.0, 1.0] for a in AZ},
                "signal": None, "unit": None,
                "note": "武装の側では音を作っていない(電動扇の音は補機・車内の担当)。上の蓋のすき間は外の爆風の漏れ道にもなりうる",
                "source": "tiger1.info First kind of ventilator fan(初期の砲塔、天板の右後ろ、12 m³/min)。位置は装填手ハッチの後ろと推定",
                "status": "estimated"})

# ---------------------------------------------------------------- MG 34(同軸と車体前方)の機関部、15 発 0.2 s から
times, T = mg34.shot_times(15, 0.2, seed=2)
mdur = 1.8
mn = int(mdur * FS)
port = 10 ** (P("mg34", "interior_port_db") / 20)
f_mg, _ = blast.muzzle_event(P("mg34", "blast_energy"), 1.0, -1.0, 0.0, "mg34")
for mount, lay in [("coax", "coax_receiver"), ("hull", "hull_mg_receiver")]:
    msrc = mg34.mechanics(mount, times, mdur)
    bl = np.zeros(mn)
    for t in times:
        bl += render.bl_event(f_mg, t + 1.0 / 340.3, 0.02, mn)
    msrc["port_blast"] = bl * port
    for k, s in msrc.items():
        fn = write(f"mg_{mount}_{k}_15rds.wav", s)
        ja = MG_JA.get(k, k)
        k = k.replace("mg_", "")
        sources.append({"id": f"mg_{mount}_{k}", "group": f"mg34_{mount}",
                        "name_ja": ("同軸" if mount == "coax" else "車体前方") + " MG 34: " + ja,
                        **where("hull_mg_plate" if mount == "hull" and k in ("mount", "port_blast") else lay), "signal": fn, "unit": "Pa*m", "peak_db_at_1m": peak_db(s),
                        "shot_times_s": [round(float(t), 4) for t in times],
                        "generator": f"wsound.mg34.mechanics('{mount}')" if k != "port_blast" else "render_all.py と同じ銃眼の漏れ",
                        "status": "estimated"})

doc = {
    "made": datetime.date.today().isoformat(),
    "by": "tank_weapon_sound/scripts/make_interior_sources.py",
    "frame": {"file": "tank_common/vehicle_frame.yaml", "read": fr is not None,
              "axes": "X 前(0 = 第 1 転輪の軸)、Y 左(0 = 中心線)、Z 上(0 = 地面)、m",
              "turret_axis": [layout._v("turret", "axis_x"), layout._v("turret", "axis_y")],
              "trunnion": layout._v("gun", "trunnion")},
    "fs": FS,
    "how_to_use": [
        "unit が Pa*m の信号は 1 m 換算の点音源(自由音場)。距離 r [m] の耳では信号 / r、遅れ r / 343 s。",
        "信号は乾いている(車内の残響、遮蔽、装甲の内張りの吸音は入れていない)。render_all.py では残響 0.2 s を足していた。",
        "attach = hull は車体に固定。turret は砲塔と一緒に旋回軸のまわりで az 回る。gun は砲耳のまわりで俯仰 el にも付いて動く。",
        "pos_vehicle_by_az は俯仰 0° の値。他の角度は wsound.layout.point(layout, az, el) で計算する(式は INTERFACE.md)。",
        "turret_uvw は砲塔座標(旋回軸から前 u、左 v、高さ w = 地面から)。gun_svw は砲の軸の座標(砲耳から前 s、左 v、上 w)。",
        "主砲の信号は Pzgr. 39 の 1 発、t = 0 が発射。閉鎖機が開く・薬莢が落ちる・次弾の装填・閉鎖まで 6 s。",
        "loader_hatch_aperture の信号は点音源ではなく、ハッチの外側の音圧(Pa)。開口(縁の回折)のモデルに入れて使う。",
    ],
    "events_s": {k: round(float(v), 4) for k, v in ev.items() if k != "_caps"},
    "sources": sources,
}
(OUT / "interior_sources.json").write_text(json.dumps(doc, ensure_ascii=False, indent=1), encoding="utf-8")
print(len(sources), "sources ->", OUT)
for s in sources:
    print(f"  {s['id']:24s} {s['attach']:6s} {s['pos_vehicle_by_az']['0']}  {s.get('peak_db_at_1m', s.get('peak_db'))}")
