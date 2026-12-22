# Laboratorijski postopek od kalibracije do rezultatov

Celoten vrstni red dela s točnimi ukazi. Koda za vse korake je pripravljena; v laboratoriju
ostanejo meritve, nadzorovani leti in zagon analiz. Ukaze poganjaš v PowerShell iz korena
repozitorija. Vse, kar vzleti, je označeno z **LET** in zahteva ročni `VZLET` ter `PRISTAL`.

Naslednji korak začni šele, ko je izpolnjen pogoj prejšnjega. Pravila letenja so v
[VARNOST_LETENJA.md](VARNOST_LETENJA.md), potek enega leta pa v [PRVI_OBLET.md](PRVI_OBLET.md).

## 0. Doma, z internetom

Med povezavo na Wi-Fi drona interneta ni, zato morajo biti vsi paketi že v predpomnilniku.

- [ ] `git pull`, nato `uv sync --locked` in `uv run --locked pytest -q`.
- [ ] Paketi za rekonstrukcijo:

  ```powershell
  $sfm  = "--with","pycolmap==4.2.1"
  $mesh = $sfm + "--with","trimesh","--with","scipy","--with","scikit-image","--with","xatlas","--with","coacd","--with","fast-simplification","--with","mujoco==3.3.7"
  uv run --locked @mesh python -c "import pycolmap, trimesh, skimage, xatlas, coacd, mujoco; print('ok')"
  ```

- [ ] Natisni tablo ChArUco v merilu 100 % in jo zalepi na ravno trdo ploščo (A3):

  ```powershell
  uv run --locked python -m scripts.reconstruction.calibrate_camera board tmp/charuco.pdf --square-mm 45
  ```

- [ ] Računalnik z grafično kartico: pripravi okolje Nerfstudio ([navodila](https://docs.nerf.studio/quickstart/installation.html))
      in v `config.yaml` nastavi `reconstruction.nerfstudio_bin` ter `gsplat_python`. Preveri:

  ```powershell
  & <gsplat_python> -c "import torch, gsplat; print(torch.cuda.is_available(), gsplat.__version__)"
  ```

- [ ] Preveri načrt: `uv run --locked python -m scripts.flight.physical_orbit plan`. Polja `flight_blocked` ne sme biti.
- [ ] Neobvezno: Python 3.13 (`uv python pin 3.13`) ima na Windows natančnejšo uro. V 3.12 je korak ure 15,6 ms.
      Testi uspejo na obeh.

## 1. Oprema in prostor

- [ ] Tello z vsaj tremi baterijami, nove propelerje v rezervi, markerje na telesu TELLO_RB.
- [ ] **Predmet z vidno, neponavljajočo se teksturo**, ne bel ali bleščeč. Najbolje 3D-natisnjen in polepljen, ker imaš potem
      referenčni CAD. Širina do 0,3 m (`object_radius_m: 0.15`).
- [ ] **Podstavek**: predmet mora biti v pasu `visible_object_y_m` iz načrta. Pri višini leta 0,85 m in polmeru 0,6 m je to
      0,43 do 0,93 m nad telesom drona na vzletišču, za par višin 0,75 in 0,95 m pa 0,53 do 0,83 m na obeh posnetkih. Predmet, ki stoji na tleh, kamera ne vidi.
- [ ] Mat podlaga z izrazitim nepravilnim vzorcem pod celotnim območjem leta, vsaj 2 × 2 m, na tleh in ne na mizi.
- [ ] Prost kvader ±1,25 m okoli predmeta in še 0,5 m okrog njega, na isti višini. Opazovalec, ljudje zunaj območja.
- [ ] Enakomerna svetloba brez utripanja in neposrednega sonca. Za vse lete naj bo enaka.
- [ ] Z merilom izmeri tri mere predmeta X, Y, Z in še dve dodatni meri. Zapiši, katera bo za merilo in katere samo za preverjanje.

## 2. OptiTrack in Tello na tleh

- [ ] Kalibriraj Motive, +Y navzgor, izhodišče na tleh, NatNet unicast, TELLO_RB ID 15.
- [ ] `uv run --locked python -m examples.optitrack.check_optitrack` vrne veljavno pozo. Premakni telo po X, Y in Z ter preveri predznake.
- [ ] V aplikaciji Tello kalibriraj IMU in težišče. Pred serijo zamenjaj poškodovane propelerje.
- [ ] Izmeri središče predmeta: telo TELLO_RB postavi na sredino podstavka in vpiši X, Z v `physical_orbit.center_xz_m`.
      Ustrezno premakni `x_bounds_m` in `z_bounds_m`.
- [ ] `uv run --locked python -m scripts.flight.physical_orbit preflight tmp/ground-01 --physical`

**Pogoj:** `heading_error_deg` pod 10°, video in telemetrija delujeta, poze so brez vrzeli.

## 3. Kalibracija kamere (dron v roki, brez vzleta)

- [ ] Tablo postavi mirno v prostor OptiTracka. Zaženi snemanje, dron drži pri miru, dokler se ne izpiše `Recording`, nato ga počasi vodi 0,5 do 1 m pred tablo. Nagibaj ga
      gor, dol, levo, desno in ga vrti okoli optične osi, vsaj ±15°. Pokrij tudi robove slike. Propelerje prej snemi.

  ```powershell
  uv run --locked python -m scripts.flight.physical_orbit record tmp/kalib-01 --physical --seconds 60
  uv run --locked python -m scripts.flight.physical_orbit record tmp/kalib-02 --physical --seconds 40
  ```

- [ ] Izmeri dejansko velikost kvadrata na natisu (npr. čez 6 kvadratov, deljeno s 6) in izračunaj:

  ```powershell
  uv run --locked python -m scripts.reconstruction.calibrate_camera run tmp/kalib-01 data/camera_calibration/calibration.json --square-mm 45.0
  uv run --locked python -m scripts.reconstruction.calibrate_camera check data/camera_calibration/calibration.json tmp/kalib-02
  ```

**Pogoj:** ukaz `run` sam zavrne slab posnetek (napaka točk nad 1 px, premalo nagibov, položaj nad 20 mm, zasuk nad 3°).
Zamik videa naj bo blizu 0,10 s, kot v [prejšnjih letih](lab/2026-12-21_kalibracija_na_letih.md).
Pri `check` naj bo `position_rms_m` pod 0,01. Datoteko na tem mestu uporabijo analize po letu in meni samodejno.

## 4. Drift in odziv (**LET**, kratko)

Oblet ne more uspeti, dokler dron sam odnaša nad 8 cm/s. Vrstni red T0 do T3, mape in odločitve so v
[DIAGNOSTIKA_DRIFTA.md](DIAGNOSTIKA_DRIFTA.md).

```powershell
uv run --locked python -m scripts.flight.horizontal_hold --fly --baseline-only              # LET: drift brez RC
uv run --locked python -m scripts.diagnostics.analyze_hold_trials data/horizontal_hold/session_<datum>
uv run --locked python -m examples.drone.optitrack_calibration                              # LET: en impulz LR ali FB
```

**Pogoj:** drift brez RC ≤ 3 cm/s na mat podlagi (dopustno do 8 cm/s) in shranjena preslikava `data/optitrack_calibration/mapping.json`.
`plan` potem izpiše `response_source: local_mapping`. Če je LR precej šibkejši od FB, ponovi simulacijo pred letom:
`uv run --locked python -m scripts.simulation.physical_orbit_sim tmp/sim`.

## 5. Prvi krog in uglasitev (**LET**)

- [ ] Dron postavi 0,8 m od središča po diagonali kvadra, nos proti predmetu, baterija ≥ 90 %.
- [ ] `uv run --locked python -m scripts.flight.physical_orbit fly tmp/tune-01 --physical`
- [ ] Preberi `tmp/tune-01/analysis/summary.json`, del `flight_metrics`.

| Kaj vidiš | Kaj narediš |
|---|---|
| `orbit_completed: true`, RMSE pod 0,05 m | Nastavitve pusti in jih zakleni za vse primerjalne lete. |
| Počasno odmikanje v eno smer | Najprej drift in odziv (korak 4). Ojačanja tega ne popravijo. |
| Nihanje s periodo nekaj sekund | Znižaj `kp` za 0,5. |
| Hiter tresljaj ukazov | Znižaj `kd` za 0,3. |
| `rc_saturated_fraction` nad 0,2 | Dron nima dovolj moči proti driftu. Meje RC ne višaj; ponovi korak 4. |
| `yaw_error_deg` stalno nad 5° | Preveri `heading_error_deg` in osvetljenost markerjev. |

V simulaciji je rezultat skoraj enak za `kp` od 1 do 2,5, zato začni z obstoječim 1,5 / 1,0. Spremeni eno vrednost naenkrat.

## 6. Primerjalni poskus: 3 osnovne in 3 izboljšane ponovitve (**LET**)

Pred prvo ponovitvijo zapiši in potem ne spreminjaj: predmet, svetlobo, `controller`, `speed_m_s`, `radius_m`, kalibracijo in
`reconstruction` v `config.yaml`. Ponovitve izmenjuj (O, I, O, I, O, I), da baterija ali svetloba ne prizadeneta samo ene skupine.
Neuspešni poskusi ostanejo v tabeli.

**Skupne testne slike.** Z isto kamero posnemi predmet z roke in ročno izberi 10 do 15 ostrih slik okoli predmeta v
mapo `tmp/test-slike`. Te slike ne smejo biti v nobenem učnem naboru.

```powershell
uv run --locked python -m scripts.flight.physical_orbit record tmp/test-posnetek --physical --seconds 60
```

**Osnovna strategija:** en krog, stalna hitrost, enakomeren izbor slik.

```powershell
uv run --locked python -m scripts.flight.physical_orbit fly tmp/O1 --physical --strategy baseline
```

**Izboljšana strategija:** dve višini v dveh letih, hitrost glede na napako in ostrino, izbor po ostrini in pokritosti, ponovni zajem vrzeli.

```powershell
uv run --locked python -m scripts.flight.physical_orbit plan --strategy improved --heights 0.75
uv run --locked python -m scripts.flight.physical_orbit fly tmp/I1a --physical --strategy improved --heights 0.75
uv run --locked python -m scripts.flight.physical_orbit fly tmp/I1b --physical --strategy improved --heights 0.95
uv run --locked python -m scripts.reconstruction.merge_sessions tmp/I1a tmp/I1b --output tmp/I1
uv run --locked python -m scripts.reconstruction.analyze_physical_orbit tmp/I1 tmp/I1-izbor --select-only --calibration data/camera_calibration/calibration.json
```

Če `missing_views` v `tmp/I1-izbor/summary.json` ni prazen, posnemi samo manjkajoče odseke. Dron postavi pri azimutu
`launch_azimuth_deg`, ki ga izpiše `plan` z isto možnostjo `--recapture`. Nato združi vse tri lete:

```powershell
uv run --locked python -m scripts.flight.physical_orbit fly tmp/I1c --physical --strategy improved --heights 0.75 0.95 --recapture tmp/I1-izbor/summary.json
uv run --locked python -m scripts.reconstruction.merge_sessions tmp/I1a tmp/I1b tmp/I1c --output tmp/I1-vse
```

Med leti predmeta in izhodišča Motive ne premikaj. Kopijo surovih map takoj shrani tudi drugam.

## 7. Rekonstrukcija (po letih, brez opreme)

Najlažje prek menija `run_analysis.bat` → **3D-rekonstrukcija**. Isti ukaz ročno:

```powershell
$bounds = "-0.81","1.76","0.60","-0.41","2.16","0.95"   # xmin ymin zmin xmax ymax zmax
uv run --locked @mesh python -m scripts.reconstruction.process_orbit tmp/O1 tmp/model-O1 --profile full --strategy interval --calibration data/camera_calibration/calibration.json --holdout tmp/test-slike --bounds @bounds --size-m 0.200 0.140 0.170
uv run --locked @mesh python -m scripts.reconstruction.process_orbit tmp/I1-vse tmp/model-I1 --profile full --strategy views --calibration data/camera_calibration/calibration.json --holdout tmp/test-slike --bounds @bounds --size-m 0.200 0.140 0.170
```

- **Izrez** je v oseh MuJoCo: `x = X`, `y = −Z`, `z = Y` iz Motive. Spodnji `z` naj bo 1 do 2 mm nad podstavkom, sicer podstavek ostane del predmeta.
- `--profile metric` izpusti Splatfacto. Z njim lahko mrežo dobiš tudi brez grafične kartice (`mesh_method: stereo`).
- `--known-height-m` popravi merilo po izmerjeni višini. Potem višine ne štej kot neodvisno preverjeno mero.
- Prekinjen ukaz ponovi enako; nadaljuje pri nedokončani fazi.
- **Primerjava metod za mrežo:** v `config.yaml` zamenjaj `reconstruction.mesh_method` in ponovi isti ukaz z isto delovno mapo. COLMAP in
  poravnava ostaneta, prejšnja mreža se shrani v `reconstruction/mesh-<metoda>/`.

Če imaš CAD predmeta, oceni še obliko:

```powershell
uv run --locked @mesh python -m scripts.reconstruction.evaluate_mesh tmp/model-I1/reconstruction/export/visual.obj predmet.stl tmp/model-I1/reconstruction/export/geometry.json --ignore-bottom-m 0.005
```

## 8. Primerjava in merila

```powershell
uv run --locked python -m scripts.reconstruction.compare_strategies --baseline tmp/model-O1 tmp/model-O2 tmp/model-O3 --improved tmp/model-I1 tmp/model-I2 tmp/model-I3 --output tmp/primerjava
```

Merila so bila določena pred leti in so zapisana v kodi:

| Merilo | Meja |
|---|---|
| RMSE položaja / zasuka med obletom | ≤ 0,05 m / ≤ 5° |
| Kotna pokritost, manjkajoči odseki | ≥ 345°, 0 |
| Delež registriranih slik, reprojekcijska napaka | ≥ 95 %, ≤ 1 px |
| RMSE poravnave z OptiTrackom | ≤ 10 mm |
| Največja napaka mere | ≤ 5 mm |
| Chamfer do CAD | ≤ 3 mm |

Tri ponovitve na skupino dajo opisno primerjavo. Natančni permutacijski test pri 3 + 3 ne more doseči p pod 0,1, zato
v članku ne piši o statistični značilnosti. Pri združenih letih se časi in napake seštejejo oziroma združijo čez vse lete, `battery_used_percent` pa ni uporaben.

## 9. Kaj naredi, ko gre narobe

| Izpis ali znak | Pomen | Ukrep |
|---|---|---|
| `projected_touchdown` | Drift ob vzletu bi pristanek odnesel iz kvadra | Zmanjšaj drift ali premakni vzletišče. `--accept-takeoff-drift` samo ob dovolj praznega prostora. |
| `launch_not_stabilized` | Dron se v 12 s ni umiril | Izmeri drift in odziv LR. |
| `tracking_error`, `tracking_stalled` | Odmik nad 30 cm ali 20 s čakanja | Drift je premočan ali odziv prešibek. |
| `Tracking lost during launch stabilization` | OptiTrack ne vidi telesa | Preveri kamere pri 0 do 1,5 m višine in odseve. |
| `stale_sdk_telemetry` | Wi-Fi zveza | Izklopi druge odjemalce in VPN, približaj računalnik. |
| `low_battery`, `flight_budget_reached` | Premalo energije ali časa | Polna baterija, višini leti ločeno. |
| `object_out_of_view` pri večini slik | Predmet zunaj kadra | Preveri nos, višino podstavka in `visible_object_y_m`. |
| `No holdout image could be registered` | Testne slike ne ustrezajo | Ista kamera, ista postavitev in svetloba. |
| COLMAP registrira malo slik | Premalo teksture ali prekrivanja | Teksturirano ozadje in predmet, počasnejši let. |
| Velika `inlier_rmse_m` | Kalibracija ali premaknjen predmet | Ponovi `calibrate_camera check`; med združenimi leti se nič ne sme premakniti. |
| `No surface inside the bounds` | Napačen izrez | Preveri pretvorbo osi `(X, −Z, Y)`. |
| Mreža je luknjasta | Gladka ali bleščeča površina | Dodaj teksturo ali uporabi `mesh_method: 2dgs`. |

## 10. Kaj odneseš iz laboratorija

- [ ] vse mape letov, tudi neuspešne, ter `tmp/kalib-*`, `data/camera_calibration/`, `data/optitrack_calibration/`
- [ ] uporabljeni `config.yaml` in izpis `git rev-parse HEAD`
- [ ] izmerjene mere predmeta in fotografije postavitve
- [ ] posnetek leta s telefona za video

Predloge tabel, slik, članka, predstavitve in videa so v [PREDLOGE.md](PREDLOGE.md).
