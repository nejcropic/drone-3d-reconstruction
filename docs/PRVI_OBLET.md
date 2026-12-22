# Prvi avtonomni oblet: postopek za operaterja

En ukaz izvede: povezavo s Tellom in OptiTrackom, preverjanje na tleh,
vzlet, prevzem iz izmerjenega stanja, stabilizacijo, radialni prihod,
en krog 360° z neprekinjeno povratno zanko OptiTrack, sočasen video in
poze, pristanek, fizično potrditev in shranjevanje. Ozadje in varnostna
pravila: [VARNOST_LETENJA.md](VARNOST_LETENJA.md#nadzor-enega-kroga-sdk).

## Kaj je preverjeno in kaj ne

| | Stanje |
|---|---|
| Pot CLI → pristanek, odpovedi (sledenje, SDK, video, operater, baterija, meje) | pytest s simuliranim SDK/NatNet |
| Regulator na modelu odziva tega drona (FB+10: 1,29 cm/s na RC, τ 1,3 s, zamik 0,29 s) z driftom 8,5 cm/s ob prevzemu | offline: umiritev v 7–9 s, največji odmik 16–20 cm, napaka v krogu ≤ 11 cm, krog 360° |
| LR odziv | **ni izmerjen.** Model: LR = FB, LR mrtvo območje ±4 in LR 2× FB uspejo; LR ≤ 0,6× FB pristane brez kroga |
| Fizični let | 17. 12.: štirje poskusi obleta, en prevzem (`flight20`), noben krog. Drift Tella je presegel avtoriteto RC ([zapis](lab/2026-12-17.md#poskusi-obleta-17-12-iz-operaterskega-postopka)) |
| Izboljšana strategija, višine, ponovni zajem | pytest in simulacija na modelu tega drona; brez leta |

Prejšnja privzeta preslikava (Janov model) je bila za ta dron približno 7,6× prešibka.
V modelu je to povzročilo nasičeno nihanje do 7 cm z ukazi ±10. Stari način `--launch-recovery`
je držal vzletišče z RC ±4, kar 8–9 cm/s drifta ne premaga. Oboje je nadomeščeno.

## 1. Prostor in postavitev

- Zavarovan prostor, opazovalec, ljudje zunaj območja leta in padca. Neodvisno
  fizično obvladovanje mora biti dogovorjeno.
- Kvader `x_bounds_m`, `z_bounds_m` (zdaj ±1,25 m okoli predmeta) mora biti
  prost do tal. Valj `object_radius_m + clearance_m` (0,37 m) zajema predmet
  s stojalom.
- **Podstavek:** kamera gleda 14° navzdol. Pri višini 0,85 m vidi na mestu predmeta samo pas 0,43 do 0,93 m nad telesom
  na vzletišču (`visible_object_y_m` v načrtu). Predmet mora stati v tem pasu ([izmera](lab/2026-12-21_kalibracija_na_letih.md)).
- **Vzletišče:** približno 0,8 do 0,85 m od središča predmeta po diagonali kvadra, nos
  proti središču. Pri sedanjem središču (X −0,6102, Z −1,9584) so možne točke
  (−1,21; −2,56), (−0,01; −2,56), (−1,21; −1,36) ali (−0,01; −1,36).
  Program zahteva LAND, ko krog možnega dotika (|v|·T + rezerva, pri 10 cm/s
  in 1 m višine približno 0,48 m) ne ostane v kvadru in zunaj valja predmeta.

## 2. Nastavitve

- `config.yaml` → `wifi.ssid`, `drone.host`, `optitrack` (strežnik, `rigid_body_id: 15`).
- `physical_orbit`: `center_xz_m`, `radius_m` (0,60), `direction` (1 ali −1),
  `height_y_m` (0,85 nad vzletiščem), `speed_m_s` (0,02), meje in odmik.
  `controller`: `kp` 1,5, `kd` 1,0, `rc_limit` 20. Višji `rc_limit` od 26 nima meritve.
  Krog s prekrivanjem traja približno 196 s. Pri 0,015 m/s (261 s) po poznem
  ACK ne ostane dovolj časa.
- Baterija **≥ 90 %** (pri 8 %/min in meji 50 % je to 300 s).
- Motive: TELLO_RB sledeno, +Y navzgor, enote metri, NatNet unicast.

## 3. Ukazi (PowerShell, koren repozitorija)

```powershell
uv run --locked python -m scripts.flight.physical_orbit plan
uv run --locked python -m scripts.flight.physical_orbit preflight --physical
uv run --locked --with pycolmap==4.2.1 python -m scripts.flight.physical_orbit fly tmp/first-orbit-01 --physical
```

Pri driftu, kakršen je bil 17. 12., uporabi zadnji ukaz z `--accept-takeoff-drift`.
Program na ACK vzleta čaka do 15 s (po tem Tello brez ukazov sam pristane) in ne
pristane zaradi napovedanega dotika. V simulaciji osmih smeri drifta uspe brez zastavice 8/8 prevzemov pri 5 cm/s, 5/8 pri 8,5 cm/s in nobeden pri 12 cm/s, z
zastavico pa vsaj 7/8 do 16 cm/s ([simulacija](lab/2026-12-22_simulacije_in_rekonstrukcija.md)). LAND sproži šele dejanska meja kvadra ali valja.
Po ACK regulator drži izmerjeno pozo in nato radialno prileti na najbližjo točko
kroga, ne nazaj na vzletišče, ker to ne bi prineslo ničesar razen časa.
Ostanejo operater, sledenje, baterija, kvader, valj, umiritev in rok leta.
**Spust po LAND na meji lahko odnese dron še do približno 0,5 m čez mejo:**
ta pas okoli kvadra mora biti prost in na isti višini (ne rob mize).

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
| TAKEOFF | 2–15 s | SDK `takeoff`, brez RC do ACK. Nadzor poz, meja in projekcije dotika vsakih 10 ms. |
| HANDOFF | 1 tik | Referenca = izmerjena poza, regulator dobi izmerjeno hitrost. Prvi ukazi so majhni. |
| STABILIZE | 2–12 s | Drži pozo, dokler ni ≤ 10 cm in ≤ 4 cm/s 1 s. Sicer LAND. |
| APPROACH | ~15–30 s | Radialno do kroga z 2 cm/s in rampo 1 s. |
| ORBIT | ~196 s | En krog, nos proti predmetu. Referenca počaka pri zaostanku > 12 cm. |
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
uv run --locked --with pycolmap==4.2.1 python -m scripts.reconstruction.analyze_physical_orbit tmp/first-orbit-01 tmp/first-orbit-01-analysis
uv run --locked --with pycolmap==4.2.1 python -m scripts.reconstruction.process_orbit tmp/first-orbit-01 tmp/first-orbit-01-model
```

Izboljšana strategija, dve višini in ponovni zajem so v [LABORATORIJ.md](LABORATORIJ.md#6-primerjalni-poskus-3-osnovne-in-3-izboljšane-ponovitve-let).
Profili `visual`, `metric` in `full` so opisani v [UPORABA.md](UPORABA.md#offline-rekonstrukcija).

## 9. Odprto za fizično validacijo

1. **LR odziv.** Edina odločitev, ki je model ne more potrditi. Prvi let je
   hkrati najmanjši preizkus: v stabilizaciji (≤ 12 s, z vsemi mejami) se
   pokaže, ali LR premaga drift. Če let konča z `launch_not_stabilized` ali
   `tracking_*`, primerjaj v `rc.csv` in `poses.csv` LR ukaze s hitrostjo v
   desno. Šele z izmerjenim razmerjem LR/FB popravi stolpec LR v odzivu
   (lokalna preslikava), ne meje RC.
2. **Drift med vzletom** ([zapis 17. 12.](lab/2026-12-17.md#poskusi-obleta-17-12-iz-operaterskega-postopka), [diagnostika](DIAGNOSTIKA_DRIFTA.md)) je trenutna blokada. Projekcija dotika temelji na treh spustih.
3. Zamik videa je iz dveh letov ocenjen na 0,10 s. Odmik kamere od telesa še ni izmerjen; postopek s tablo je v
   [LABORATORIJ.md](LABORATORIJ.md#3-kalibracija-kamere-dron-v-roki-brez-vzleta).
4. Zamuda RC pri videu v 260 s letu: dovoljeno 0,2 s; preveri `rc.csv` po letu.
5. ACK vzleta: 4,0 s, 5,7 s in več kot 8 s. Rok 8 s je ostal nespremenjen.
