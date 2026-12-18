# FEM メッシュ収束の比べ(2026-12-17、python3 fem/conv_compare.py の出力)

### link

| mesh scale | tets | dof | f1..f8 Hz | max |Δf| vs finest, first 8 | top f Hz |
|---|---|---|---|---|---|
| 0.7 | 80184 | 417801 | 179 355 477 545 702 1041 1108 1189 | 0.00 % | 4269 |
| 1.0 | 36123 | 197946 | 180 359 479 548 708 1049 1115 1196 | 1.10 % | 4560 |
| 1.4 | 20749 | 120717 | 183 364 482 552 718 1062 1124 1203 | 2.69 % | 4661 |

band figure (dB, re finest mesh) per octave 125 / 250 / 500 / 1000 / 2000 / 4000 / 8000 Hz

- scale 0.7: — / +0.0 / +0.0 / +0.0 / +0.0 / — / —
- scale 1.0: — / +0.0 / -0.2 / +0.0 / -0.1 / — / —
- scale 1.4: — / +0.1 / -0.1 / -0.6 / +2.3 / — / —
(— : band not covered by the modes of every run (last mode of the coarsest set 4269 Hz), or more than 30 dB below the strongest band because the contact points sit on nodes)

### wheel

| mesh scale | tets | dof | f1..f8 Hz | max |Δf| vs finest, first 8 | top f Hz |
|---|---|---|---|---|---|
| 0.7 | 66095 | 383886 | 137 137 141 141 328 348 348 535 | 0.00 % | 1870 |
| 1.0 | 33754 | 198537 | 137 137 141 141 328 349 349 533 | 0.49 % | 1877 |
| 1.4 | 17982 | 107250 | 137 137 142 142 329 352 352 531 | 1.20 % | 1888 |

band figure (dB, re finest mesh) per octave 125 / 250 / 500 / 1000 / 2000 / 4000 / 8000 Hz

- scale 0.7: +0.0 / +0.0 / +0.0 / +0.0 / — / — / —
- scale 1.0: +0.0 / +0.0 / +0.0 / +0.0 / — / — / —
- scale 1.4: +0.0 / +0.0 / +0.1 / +0.0 / — / — / —
(— : band not covered by the modes of every run (last mode of the coarsest set 1870 Hz), or more than 30 dB below the strongest band because the contact points sit on nodes)

### idler

| mesh scale | tets | dof | f1..f8 Hz | max |Δf| vs finest, first 8 | top f Hz |
|---|---|---|---|---|---|
| 0.75 | 97669 | 525732 | 153 153 157 157 317 317 318 318 | 0.00 % | 1959 |
| 1.0 | 49228 | 276813 | 154 154 158 158 318 318 318 318 | 0.44 % | 1968 |
| 1.4 | 22541 | 133635 | 155 155 159 159 319 319 320 320 | 1.18 % | 1987 |

band figure (dB, re finest mesh) per octave 125 / 250 / 500 / 1000 / 2000 / 4000 / 8000 Hz

- scale 0.75: +0.0 / +0.0 / — / +0.0 / — / — / —
- scale 1.0: +0.0 / +0.0 / — / -0.0 / — / — / —
- scale 1.4: +0.1 / +0.0 / — / +0.0 / — / — / —
(— : band not covered by the modes of every run (last mode of the coarsest set 1959 Hz), or more than 30 dB below the strongest band because the contact points sit on nodes)

### sprocket

| mesh scale | tets | dof | f1..f8 Hz | max |Δf| vs finest, first 8 | top f Hz |
|---|---|---|---|---|---|
| 0.8 | 145320 | 798516 | 140 140 140 140 185 185 202 202 | 0.00 % | 1542 |
| 1.0 | 107007 | 605118 | 141 141 141 141 186 186 203 203 | 0.52 % | 1547 |
| 1.4 | 66012 | 384117 | 142 142 142 142 188 188 204 204 | 1.47 % | 1557 |

band figure (dB, re finest mesh) per octave 125 / 250 / 500 / 1000 / 2000 / 4000 / 8000 Hz

- scale 0.8: +0.0 / +0.0 / +0.0 / +0.0 / — / — / —
- scale 1.0: +0.0 / +0.0 / -0.0 / -0.0 / — / — / —
- scale 1.4: +0.0 / +0.0 / -0.0 / -0.0 / — / — / —
(— : band not covered by the modes of every run (last mode of the coarsest set 1542 Hz), or more than 30 dB below the strongest band because the contact points sit on nodes)



## 2026-12-17 high band (modes up to 5.7 kHz)

Production modes are now solved by spectrum slicing up to 5.7 kHz (`modal.py --fmax 5700`, the default). Check of the
high band with a finer mesh (scale 0.8, `conv/s0.8_fmax5700/`, script `conv/high_band_check.py`):

| part | modes 1.0 / 0.8 | mean / max |Δf| 2–4 kHz | mean / max |Δf| 4–5.7 kHz | band figure 2 k / 4 k (1.0 − 0.8) |
|---|---|---|---|---|
| wheel | 157 / 159 | 0.26 / 0.36 % | 0.29 / 0.47 % | +0.01 / −0.12 dB |
| link | 36 / 37 | 0.92 / 2.63 % | 1.79 / 5.90 % | −0.01 / +0.25 dB |

The sprocket and idler were not rerun finer (the sprocket at 0.8 would take about an hour and most of the memory).
Their meshes have more elements per bending wavelength at 5.7 kHz than the wheel (sprocket: 18 mm P2 elements,
28 mm plate, wavelength about 0.22 m; wheel: 14 mm, 8 mm disc, about 0.13 m), so the same accuracy is expected
(estimate, not computed).
