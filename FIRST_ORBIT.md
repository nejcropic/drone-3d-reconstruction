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
| Fizični let po teh spremembah | 1 poskus, pristal pred prevzemom (glej spodaj) |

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
  proti središču. Pri sedanjem središču (X −0,6102, Z −1,9584) so možne točke
  (−1,21; −2,56), (−0,01; −2,56), (−1,21; −1,36) ali (−0,01; −1,36).
  Program zahteva LAND, ko krog možnega dotika (|v|·T + rezerva, pri 10 cm/s
  in 1 m višine približno 0,48 m) ne ostane v kvadru in zunaj valja predmeta.

## Prvi fizični poskus 17. 12. (`first-orbit-02`)

- Vzlet ob 0,676 m od središča, nos proti središču (yaw −86°), baterija 88 %.
  **ACK vzleta ni prišel v 8 s**, zato je program zahteval LAND brez RC.
  Regulator ni nikoli prevzel; `rc.csv` je prazen. LR/FB iz tega leta ni merljiv.
- Dvig v 2,8 s na 0,99 m, nato posedanje na 0,70 m. Drift brez ukazov
  10 cm/s desno in 4 cm/s nazaj glede na nos (povprečje 3–8 s), ob LAND 15,6 cm/s.
  Odmik od vzletišča ob LAND 66 cm, ob dotiku 71 cm, 12 cm od roba −Z.
  Nič poz ni bilo neveljavnih. Video je bil brez izgub (528 sličic), redki COLMAP je
  registriral 9/9 izbranih slik.
- Med spustom se je smer obrnila, zato je točka s konstantno hitrostjo zgrešena za 62 cm.
  Pravilo je zato zdaj krožno, ne smerno. Ponovitev tega zapisa s krožnim pravilom
  pristane pri katerem koli vzletišču ali smeri v tem kvadru v 2–4,4 s.
- **Posledica:** pri tem driftu (≈ 1 m v 8 s brez ukazov) kvader ±1,25 m ne
  dopušča varnega začetka. Programska oprema pred ACK ne more ukazovati.
  Treba je zmanjšati drift. Vsi trije leti (17. 12.) so imeli zasuk −83° do −86°
  in drift nazaj ali desno glede na nos. To ustreza pristranskosti IMU ali trima,
  pa tudi okolju (sijajna bela miza, VPS). Ti možnosti še nista ločeni.
- **Pred naslednjim letom:** v aplikaciji Tello izvedi kalibracijo IMU in
  težišča, pod območje položi mat podlago z izrazito teksturo in vzleti z
  drugačnim zasukom (npr. diagonalna točka zgoraj). Isti ukaz `fly` je hkrati
  preizkus: let samodejno pristane, če drift ogroža prostor. Nov `sdk_state.csv`
  zabeleži vgx/vgy drona ob OptiTracku. Če je vgx/vgy ≈ 0 pri 10 cm/s
  dejanske hitrosti, gre za napako ocenjevalnika (VPS).

## Poskusa `first-orbit-08` in `-09` (17. 12., `--accept-takeoff-drift`)

- Oba sta vzletela blizu roba −Z, ne na diagonali: `-08` pri (−0,69; −2,45),
  0,42 m od roba, `-09` pri (−1,20; −2,69), samo 0,18 m od roba. Nos je bil
  obakrat proti središču, zato je drift nazaj šel naravnost proti robu.
- `-08`: ACK po 5,2 s, prevzem 6 cm od roba pri 18 cm/s proti njemu, LAND po
  0,5 s (`outside_flight_volume`). RC je bil pravilnega predznaka (fb +, lr +),
  a v 0,5 s z zakasnitvijo 0,29 s in τ 1,3 s ni mogel ničesar narediti.
- `-09`: rob dosežen že med vzletom, pred ACK. Program je zahteval LAND brez RC.
- Drift v vseh treh letih: vedno nazaj glede na nos (0,2–0,5 m v 8 s), bočno
  enkrat desno (0,6 m), enkrat levo (0,6 m) in enkrat malo (0,15 m).
- `sdk_state.csv`: med 15–18 cm/s dejanske hitrosti je dron poročal vgx = vgy = 0,
  pitch = roll = 0 in tof 83 cm. Ocenjevalnik hitrosti (VPS) gibanja ne vidi, zato
  ga dron ne zavira. To kaže na podlago ali osvetlitev (npr. IR OptiTracka), ne
  na nagnjen trim. Hipoteza, ni ločena.
- **Omejitev regulatorja:** RC 10 da po meritvi FB okoli 13 cm/s. Drift 15–18 cm/s
  je večji, zato ga regulator ob tej omejitvi ne more popolnoma ujeti. Rešitev je
  manjši drift (podlaga), ne višja omejitev RC brez meritve.
  *Posodobljeno 17. 12. zvečer:* po pregledu Janovega leta je omejitev pri obletu 20
  (Kp 1,5, Kd 1,0). Glej `docs/context/FLIGHT20_2026-12-17.md`.
- **Postavitev:** vzletišče na diagonali, 0,85 m od središča, nos proti središču
  (točke zgoraj). Tam je nazaj in bočno do roba okoli 0,92 m, proti valju predmeta
  0,48 m. Največji opaženi drift do ACK je bil 0,4 m, do LAND 0,72 m.

## Let `flight20` (17. 12.): prevzem uspel, prekinitev pri 30 cm

Podrobna analiza je v [docs/context/FLIGHT20_2026-12-17.md](docs/context/FLIGHT20_2026-12-17.md).
Preslikava in predznaki so pravilni (120/120 ukazov). Nekomandirano gibanje drona
je preseglo avtoriteto RC 10. LAND brez zaviranja ga je odnesel 1,36 m čez mejo in
z dvignjene površine. Naslednji oblet ni smiseln, dokler drift na tleh in mat
podlagi ni izmerjen in manjši.

## 2. Nastavitve

- `config.yaml` → `wifi.ssid`, `drone.host`, `optitrack` (strežnik, `rigid_body_id: 15`).
- `physical_orbit`: `center_xz_m`, `radius_m` (0,60), `direction` (1 ali −1),
  `height_y_m` (0,85 nad vzletiščem), `speed_m_s` (0,02), meje in odmik.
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
pristane zaradi napovedanega dotika. LAND sproži šele dejanska meja kvadra ali valja.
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

Profili `visual`, `metric` in `full` so opisani v [UPORABA.md](docs/UPORABA.md#enoten-offline-workflow-fizičnega-zajema).

## 9. Odprto za fizično validacijo

1. **LR odziv.** Edina odločitev, ki je model ne more potrditi. Prvi let je
   hkrati najmanjši preizkus: v stabilizaciji (≤ 12 s, z vsemi mejami) se
   pokaže, ali LR premaga drift. Če let konča z `launch_not_stabilized` ali
   `tracking_*`, primerjaj v `rc.csv` in `poses.csv` LR ukaze s hitrostjo v
   desno. Šele z izmerjenim razmerjem LR/FB popravi stolpec LR v odzivu
   (lokalna preslikava), ne meje RC.
2. **Drift med vzletom** (zgoraj) je trenutna blokada. Projekcija dotika temelji na treh spustih.
3. Časovni zamik kamere in odmik kamere nista izmerjena (metrična poravnava).
4. Zamuda RC pri videu v 260 s letu: dovoljeno 0,2 s; preveri `rc.csv` po letu.
5. ACK vzleta: 4,0 s, 5,7 s in več kot 8 s. Rok 8 s je ostal nespremenjen.
