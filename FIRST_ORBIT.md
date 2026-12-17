# Prvi avtonomni oblet: postopek za operaterja

En ukaz izvede: povezavo s Tellom in OptiTrackom, preverjanje na tleh,
vzlet, prevzem iz izmerjenega stanja, stabilizacijo, radialni prihod,
en krog 360° z neprekinjeno povratno zanko OptiTrack, sočasen video in
poze, pristanek, fizično potrditev in shranjevanje. Ozadje in varnostna
pravila: [VARNOST_LETENJA.md](docs/context/VARNOST_LETENJA.md#nadzor-enega-kroga-sdk).

## Kaj je preverjeno in kaj ne

| | Stanje |
|---|---|
| Pot CLI → pristanek, odpovedi (sledenje, SDK, video, operater, baterija, meje) | pytest s simuliranim SDK/NatNet |
| Regulator na modelu odziva tega drona (FB+10: 1,29 cm/s na RC, τ 1,3 s, zamik 0,29 s) z driftom 8,5 cm/s ob prevzemu | offline: umiritev v 7–9 s, največji odmik 16–20 cm, napaka v krogu ≤ 11 cm, krog 360° |
| LR odziv | **ni izmerjen.** Model: LR = FB, LR mrtvo območje ±4 in LR 2× FB uspejo; LR ≤ 0,6× FB pristane brez kroga |
| Fizični let po teh spremembah | **ni izveden** |

Prejšnja privzeta preslikava (Janov model) je bila za ta dron približno 7,6× prešibka.
V modelu je to povzročilo nasičeno nihanje do 7 cm z ukazi ±10. Stari način `--launch-recovery`
je držal vzletišče z RC ±4, kar 8–9 cm/s drifta ne premaga. Oboje je nadomeščeno.

## 1. Prostor in postavitev

- Zavarovan prostor, opazovalec, ljudje zunaj območja leta in padca. Neodvisno
  fizično obvladovanje mora biti dogovorjeno.
- Kvader `x_bounds_m`, `z_bounds_m` (zdaj ±1,25 m okoli predmeta) mora biti
  prost do tal. Valj `object_radius_m + clearance_m` (0,37 m) zajema predmet
  s stojalom.
- **Vzletišče:** približno 0,85 m od središča predmeta po diagonali kvadra, nos
  proti središču. Pri sedanjem središču (X −0,7309, Z −1,6242) so možne točke
  (−1,33; −2,23), (−0,13; −2,23), (−1,33; −1,02) ali (−0,13; −1,02).
  Razlog: do ACK vzleta (do 3,7 s) dron brez ukazov odplava 8–9 cm/s,
  pristanek pa doda še 2,7 s in 10–12 cm rezerve. Bližje kroga ali robu
  program že med vzletom zahteva LAND (`projected_touchdown`).
- 17. 12. je drift kazal nazaj in desno glede na nos. Pri nosu proti središču
  nazaj pomeni stran od predmeta. Če let konča s `projected_touchdown`, iz
  `poses.csv` preberi smer drifta in vzletišče premakni v nasprotno smer.

## 2. Nastavitve

- `config.yaml` → `wifi.ssid`, `drone.host`, `optitrack` (strežnik, `rigid_body_id: 15`).
- `physical_orbit`: `center_xz_m`, `radius_m` (0,60), `direction` (1 ali −1),
  `height_y_m` (0,85 nad vzletiščem), `speed_m_s` (0,015), meje in odmik.
  Krog s prekrivanjem traja 261 s. Če preverjanje javi premalo časa, ostani
  bližje krogu ali nastavi `speed_m_s: 0.02` (krog približno 196 s).
- Baterija **≥ 90 %** (pri 8 %/min in meji 50 % je to 300 s).
- Motive: TELLO_RB sledeno, +Y navzgor, enote metri, NatNet unicast.

## 3. Ukazi (PowerShell, koren repozitorija)

```powershell
uv run --locked python -m scripts.physical_orbit plan
uv run --locked python -m scripts.physical_orbit preflight --physical
uv run --locked --with pycolmap==4.2.1 python -m scripts.physical_orbit fly tmp/first-orbit-01 --physical
```

`plan` je brez povezave: preveri `response_source`, `orbit_seconds` in
`flight_blocked`. `preflight` preveri video, telemetrijo in poze na tleh ter
izpiše `heading_error_deg` (naj bo blizu 0). Za vsak let uporabi novo mapo.

## 4. Kaj potrdi operater

Program izpiše načrt, absolutne višine Motive in vir odziva. Preveri:
+Y navzgor, nos `-Z` proti središču, prosto območje, opazovalca, tla in
mirujoče motorje. Šele nato vnesi `VZLET`. Poza na tleh se do vzleta ne sme
premakniti za več kot 2 cm ali 3°.

## 5. Pričakovani potek

| Faza | Trajanje | Kaj se zgodi |
|---|---|---|
| TAKEOFF | 2–6 s | SDK `takeoff`, brez RC do ACK. Nadzor poz, meja in projekcije dotika vsakih 10 ms. |
| HANDOFF | 1 tik | Referenca = izmerjena poza, regulator dobi izmerjeno hitrost. Prvi ukazi so majhni. |
| STABILIZE | 2–12 s | Drži pozo, dokler ni ≤ 10 cm in ≤ 4 cm/s 1 s. Sicer LAND. |
| APPROACH | ~20 s | Radialno do kroga s 1,5 cm/s in rampo 1 s. |
| ORBIT | ~261 s | En krog, nos proti predmetu. Referenca počaka pri zaostanku > 12 cm. |
| LAND | ~3 s | Po izmerjenih 360°. Program zahteva `PRISTAL`. |
| SAVE | | Zapis, analiza, izbor slik in poskus redke rekonstrukcije. |

## 6. Prekinitev

- **Preslednica ali Esc:** LAND (tudi med čakanjem na ACK vzleta).
- **Ctrl+C:** poskus pristanka.
- **E:** takojšnja ustavitev motorjev, **dron pade**. Samo v sili.
- Samodejni LAND: izguba sledenja v stabilizaciji ali > 0,2 s v krogu,
  kvader, valj predmeta, projekcija dotika, odmik > 30 cm, 20 s čakanja
  reference, baterija, zastarela telemetrija, zamuda RC > 0,2 s, rok leta.
- Po vsakem vzletu vnesi `PRISTAL` šele po fizičnem pregledu. Do takrat ne zapiraj konzole.

## 7. Zapisi

V `tmp/first-orbit-01/`: `plan.json`, `preflight.json`, `result.json`
(`termination`, `launch_handoff`, `measured_sweep_deg`, `reference_completed`),
`flight.csv` (faza, referenca, napaka, `action` run/wait/hold), `rc.csv`,
`events.csv`, `poses.csv` (vse poze 120 Hz), `frames/` in `frames.csv`
(čas opazovanja slik), `analysis/summary.json`, `analysis/images/`, `analysis/colmap/`.

## 8. Rekonstrukcija

Analiza in redki COLMAP se zaženeta samodejno po `PRISTAL`. Ponovno in naprej:

```powershell
uv run --locked --with pycolmap==4.2.1 python -m scripts.analyze_physical_orbit tmp/first-orbit-01 tmp/first-orbit-01-analysis
uv run --locked --with pycolmap==4.2.1 python -m scripts.process_orbit tmp/first-orbit-01 tmp/first-orbit-01-model
```

Profili `visual`, `metric` in `full` so opisani v [UPORABA.md](docs/UPORABA.md#enoten-offline-workflow-fizičnega-zajema).

## 9. Odprto za fizično validacijo

1. **LR odziv.** Edina odločitev, ki je model ne more potrditi. Prvi let je
   hkrati najmanjši preizkus: v stabilizaciji (≤ 12 s, z vsemi mejami) se
   pokaže, ali LR premaga drift. Če let konča z `launch_not_stabilized` ali
   `tracking_*`, primerjaj v `rc.csv` in `poses.csv` LR ukaze s hitrostjo v
   desno. Šele z izmerjenim razmerjem LR/FB popravi stolpec LR v odzivu
   (lokalna preslikava), ne meje RC.
2. Projekcija dotika temelji na dveh spustih; pristanek ob napaki je še vedno lahko 10–20 cm dlje.
3. Časovni zamik kamere in odmik kamere nista izmerjena (metrična poravnava).
4. Zamuda RC pri videu v 260 s letu: dovoljeno 0,2 s; preveri `rc.csv` po letu.
