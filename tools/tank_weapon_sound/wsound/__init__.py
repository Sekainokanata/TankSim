"""Tiger 131 weapon sounds (design doc ch. 7): offline Python prototype.

blast.py   muzzle blast (Friedlander waveform, Kinney-Graham P(r), T(r), placeholder brake directivity)
shock.py   projectile shock wave (point-mass ballistics with Cd(M), Mach-cone arrival, Whitham N-wave)
gunmech.py recoil, run-out, semi-automatic breech, case ejection and floor bounces, loading (modal synthesis)
armor.py   turret armour vibration from the blast and the trunnion force
mg34.py    MG 34 per-round blast, bullet shock, bolt/feed/ejection mechanics
render.py  listening scenes (a stand-in for UE + Steam Audio + tank_propagation_sound, NOT to be ported)
"""
