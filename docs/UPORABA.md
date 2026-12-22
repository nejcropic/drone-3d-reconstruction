# Navodila za uporabo

Vse ukaze zaženi iz korena repozitorija. Nastavitve so v [config.yaml](../config.yaml),
namestitev in hiter zagon v [README](../README.md). Pred vsakim letom preberi
[varnost letenja](VARNOST_LETENJA.md). Vrstni red dela v laboratoriju je v
[LABORATORIJ.md](LABORATORIJ.md).

## Povezava s Tellom

- Na Windows `wifi.enabled: true` poveže nastavljeni SSID, počaka na IPv4 pot do
  drona in po koncu obnovi prejšnje omrežje. Pri nepotrjenem pristanku povezava
  ostane odprta za operaterja. Za ročno povezavo nastavi `wifi.enabled: false`.
- `video_frame`, stanje in let uporabljajo SDK (DJITelloPy), originalni JPEG
  (`capture.mode: photo`) pa native protokol (TelloPy). **En protokol na sejo:**
  pred menjavo končaj program in ponovno vklopi Tello.
- Ob timeoutu preveri Wi-Fi, druge odjemalce, VPN in požarni zid.

## Meniji

| Meni | Zagon | Vsebina |
|---|---|---|
| **Meritve in zajem** | `run_measurement.bat` ali `uv run --locked python measurement.py` | načrt poti, primerjava trajektorij, posnetek na tleh za kalibracijo kamere, preverjanje in snemanje OptiTracka, kalibracija LR/FB, preizkus +10 cm, načrt vrnitve nad vzletišče, načrt in preverjanje obleta, simuliran oblet, stanje Tella, serija slik |
| **Analiza zajema** | `run_analysis.bat` ali `uv run --locked python analysis.py` | statistika zajema, primerjava posnetkov in obletov, 3D-rekonstrukcija, združevanje letov, primerjava workflowov in strategij, analiza kratkih preizkusov regulatorja, predvajanje Janovega obleta |
| **Fizični oblet** | `run_physical_orbit.bat` | 1 načrt brez povezave, 2 preverjanje na tleh, 3 posnetek na tleh za kalibracijo, **4 osnovni oblet, 5 izboljšani oblet (SDK LET)** |

Možnosti z oznako **(SDK LET)** dejansko vzletijo. Vsaka zahteva ročni `VZLET` in po
letu ročni `PRISTAL`. Preklic vnosa v meniju ne zažene ukaza.

## OptiTrack in Motive

V Motive omogoči NatNet streaming rigid bodyjev (+Y navzgor, metri). V `optitrack`
nastavi `server_address`, `client_address`, `use_multicast` in `rigid_body_id`
(TELLO_RB = 15). Loopback `127.0.0.1` velja, ko Motive in Python tečeta na istem
računalniku. [Preverjena nastavitev](MERITVE.md#optitrack--laboratorijsko-preverjanje-5-11-2026)

```powershell
uv run --locked python -m examples.optitrack.check_optitrack    # ena veljavna poza
uv run --locked python -m examples.optitrack.record_optitrack   # 30 s zapisa + trajectory.html
```

Zapis je v `data/optitrack/session_*/` (`measurements.csv`, `session.json`,
`trajectory.html`). Koordinate so v oseh Motive, kvaternion je `(qx, qy, qz, qw)`.
Pred letom ločeno premakni telo po X, Y in Z ter preveri predznake.

## Nadzorovani fizični oblet

Celoten operaterski postopek, postavitev, prekinitve in zapisi so v
**[PRVI_OBLET.md](PRVI_OBLET.md)**. Kratko:

```powershell
uv run --locked python -m scripts.flight.physical_orbit plan
uv run --locked python -m scripts.flight.physical_orbit preflight --physical
uv run --locked --with pycolmap==4.2.1 python -m scripts.flight.physical_orbit fly tmp/orbit-01 --physical
```

`plan` je brez povezave (`response_source`, `orbit_seconds`, `flight_blocked`).
`preflight` preveri video, telemetrijo, poze in `heading_error_deg` na tleh.
`fly` nadzira vzlet, prevzame izmerjeno stanje, počaka na umiritev, radialno
prileti na krog, izvede en krog in po `PRISTAL` analizira zapis. Za vsak let
uporabi novo mapo. Preslednica ali Esc zahteva LAND, **E izklopi motorje (dron pade)**.

| Možnost | Pomen |
|---|---|
| `--strategy improved` | referenca se upočasni pri slabem sledenju, zasuku ali ostrini (do 40 % hitrosti, nikoli nad načrt) |
| `--heights 0.75 0.95` | višine tega leta namesto `height_y_m` ali `heights_y_m` iz `config.yaml` |
| `--recapture summary.json` | samo odseki `missing_views` prejšnje analize; `plan` izpiše `launch_azimuth_deg` |
| `record --seconds 60` | video in poze na tleh ali v roki, brez vzleta in brez RC (5 do 120 s) |

Pri 0,02 m/s en krog traja približno 196 s, zato gre v en let samo ena višina. `plan` drugače izpiše
`flight_blocked`.

## Kalibracija kamere

```powershell
uv run --locked python -m scripts.reconstruction.calibrate_camera board tmp/charuco.pdf --square-mm 45
uv run --locked python -m scripts.flight.physical_orbit record tmp/kalib-01 --physical --seconds 60
uv run --locked python -m scripts.reconstruction.calibrate_camera run tmp/kalib-01 data/camera_calibration/calibration.json --square-mm 45.0
uv run --locked python -m scripts.reconstruction.calibrate_camera check data/camera_calibration/calibration.json tmp/kalib-02
```

`--square-mm` pri `run` je velikost, izmerjena na natisu. Tabla miruje, dron v roki nagibaš okoli več osi.
Ukaz zavrne posnetek s premalo nagibi ali preveliko napako in ničesar ne nadomesti s privzetimi vrednostmi.
Analiza po letu in meni uporabita kalibracijo na tej poti samodejno. `calibrate_camera flight` iz leta in modela COLMAP oceni
samo zamik ([rezultat](lab/2026-12-21_kalibracija_na_letih.md)).

## Horizontalno držanje in vrnitev nad vzletišče

Eksperimentalen kratek preizkus (samo LR/FB, brez UD in yaw). Brez `--fly` se ne poveže.

```powershell
uv run --locked python -m scripts.flight.horizontal_hold --launch-return         # načrt vrnitve
uv run --locked python -m scripts.flight.horizontal_hold --baseline-only         # samo nevtralna faza
uv run --locked python -m scripts.flight.horizontal_hold --launch-return --fly   # let, ločena odobritev
```

- `--launch-return` začne 4 s PD ob prvem RC terminu po ACK vzleta s ciljem nad
  prvotnim XZ. Začetna hitrost je naklon zadnjih 250 ms vzleta; brez veljavne
  ocene program takoj zahteva LAND.
- Privzeto Kp 20 RC/m, Kd 8 RC/(m/s), RC ±4, filter hitrosti 0,2 s. `--kp`, `--kd`,
  `--rc-limit` in `--baseline-s` lahko nastavitve samo zmanjšajo.
- Meje: polmer 0,50 m od vzletišča, višina 0,35–1,50 m nad tlemi, zasuk ≤ 20° med
  vzletom in ≤ 15° med vodenjem. LAND se zahteva, ko projekcija dotika
  `land_travel_s(h) = 0,7 s + h / 0,38 m/s` (+ ½·0,03 m/s²·T²) doseže polmer, tudi
  med čakanjem na ACK. To ni zavorna pot. Ozadje: [dinamika 17. 12.](lab/2026-12-17_dinamika.md).
- Zapis je v `data/horizontal_hold/session_*/` (`trial.json` s `sdk_state`,
  `measurements.csv`, `commands.csv`).

RC ±4 po [meritvah 17. 12.](lab/2026-12-17.md) ne premaga 8–9 cm/s drifta po vzletu.
Pred naslednjim letom velja [diagnostika drifta](DIAGNOSTIKA_DRIFTA.md).

## Kalibracija LR/FB in preizkus +10 cm

V meniju **Meritve in zajem**:

- **Kalibriraj OptiTrack – odziv FB in LR (SDK LET)**: en izoliran impulz na zagon,
  nato pristanek in `PRISTAL`. Dva sklopa pri zasukih, ki se razlikujeta za ~90°,
  skupaj 24 sprejetih meritev. Rezultat je `data/optitrack_calibration/mapping.json`,
  objavi se šele po preverjanju celotne zbirke.
- **Preizkus OptiTrack – premik 10 cm in pristanek (SDK LET)**: zahteva preslikavo
  za isti SSID, strežnik in telo. Cilj +X 10 cm, RC ±10 pri 20 Hz, pristanek po
  vrnitvi ali največ 8 s. Zapis v `data/optitrack_step/session_*/`.

## Diagnostika posnetih poskusov

Vse je offline in ne spreminja nastavitev leta.

```powershell
uv run --locked python -m scripts.diagnostics.analyze_hold_trials data/horizontal_hold/session_1 data/horizontal_hold/session_2
uv run --locked python -m scripts.diagnostics.hold_response_bounds data/horizontal_hold/session_8
uv run --locked python -m scripts.diagnostics.analyze_orbit_drift tmp/flight20
uv run --locked python -m scripts.diagnostics.identify_dynamics fit measurements.csv commands.csv fit.json --source-clock
uv run --locked python -m scripts.diagnostics.compare_hold_controllers tmp/hold-study --authority
```

| Orodje | Kaj vrne |
|---|---|
| `analyze_hold_trials` | kadenca ukazov, odmik od vzletišča, hitrost pred prvim RC, nevodeno lebdenje do ACK, odmik ob dotiku |
| `hold_response_bounds` | razpon ojačenja K za LR/FB iz zaprte zanke, relativno na fit FB+10 |
| `analyze_orbit_drift` | drift v okviru telesa glede na RC in avtoriteta pri omejitvi RC |
| `identify_dynamics` | zamik, časovna konstanta, ojačenje in drift iz izoliranega impulza; `candidate_only` ni kalibracija |
| `compare_hold_controllers` | offline občutljivost horizontalnega držanja na model odziva (ni regulator leta) |

## Zajem na tleh

```powershell
uv run --locked python -m examples.capturing.check_drone_status   # baterija in telemetrija
uv run --locked python -m examples.capturing.automate_capture     # serija iz config.yaml
uv run --locked python -m examples.drone.drone_camera             # predogled videa, S shrani PNG
uv run --locked python -m examples.test_speed.photo_preflight     # preverjanje JPEG pred serijo
```

`capture.mode: photo` shrani originalni JPEG (2592×1936, `drone.photo_quality`
low/high), `video_frame` pa PNG iz videotoka (960×720) po ogrevanju. Rezultati so v
`data/photos/`. Namenske meritve hitrosti in zanesljivosti JPEG so v
`examples/test_speed/` (`photo_speed`, `photo_reliability`, `photo_cooldown`),
rezultati v `data/speed_tests/`. Ozadje: [arhitektura zajema](ARHITEKTURA.md#zajem-in-časovne-meritve).

## Načrt poti in simulacija

Nobena simulacija ne odpre povezave z opremo. Rezultati so sintetični in se ne
mešajo s fizičnimi meritvami.

```powershell
uv run --locked python -m examples.drone.plan_capture_trajectory > trajectory.csv
Get-Content trajectory.csv | uv run --locked python -m examples.drone.simulate_waypoints
uv run --locked python -m examples.drone.simulate_optitrack_hold
uv run --locked python -m scripts.simulation.acquire_orbit tmp/oblet --compare
uv run --locked python -m scripts.simulation.acquire_orbit tmp/oblet-izpad --scenario recover
uv run --locked python -m scripts.simulation.physical_orbit_sim tmp/sim                  # vse študije; --study controllers|gains|speed|launch
uv run --locked python -m scripts.simulation.compare_trajectories tmp/poti --height-spread-m 0.1
uv run --locked --with mujoco==3.3.7 python -m scripts.simulation.render_orbit tmp/izris  # zapis leta z znanim predmetom
uv run --locked python -m scripts.simulation.simulate_orbit
uv run --locked python -m scripts.simulation.evaluate_tracking
uv run --locked python -m scripts.simulation.evaluate_orbit_speed
uv run --locked python -m scripts.simulation.replay_orbit --output tmp/replay
```

- `trajectory` določa geometrijo (`stacked_circles` ali `vertical_zigzag`),
  `simulation` hitrost, zasuk, rampo, `adaptive`, seme in rok simulacije.
- `acquire_orbit` poveže dinamiko, watchdog povezav, regulator, sintetični video,
  analizo in sinhronizacijo. Scenariji: `healthy`, `recover`, `outage`, `no_sdk`,
  `no_tracking`, `unsafe`, `battery`, `camera`. `--compare` primerja fiksno in
  prilagodljivo napredovanje. [Rezultati](MERITVE.md#celoten-simuliran-oblet)
- `physical_orbit_sim` poganja pravi krmilni klic obleta na identificiranem modelu tega drona (drift, sunki, LR/FB,
  mrtva cona, izpadi, baterija). Uporabi ga pred spremembo ojačanj. `acquire_orbit` in `evaluate_tracking` uporabljata starejši, hitrejši model
  odziva in preverjata obnovo povezav, ne obnašanja tega drona. [Rezultati](lab/2026-12-22_simulacije_in_rekonstrukcija.md)
- `compare_trajectories` primerja krog, dva kroga in cikcak: čas, pokritost, odmik, 3D prikaz pogledov in varnostnih mej.
- `replay_orbit` predvaja Janove poze iz `_old/` in beleži hipotetične odločitve.

## Offline rekonstrukcija

Vhod je fizični zapis obleta ali mapa slik ene kamere. Za vsak workflow uporabi
novo delovno mapo zunaj `data/` in `_old/`. Težki paketi se dodajo z `uv --with`,
ne v lockfile. Isto je dostopno iz menija **Analiza → 3D-rekonstrukcija**.

```powershell
uv run --locked --with pycolmap==4.2.1 python -m scripts.reconstruction.process_orbit tmp/orbit-01 tmp/model-01
uv run --locked --with pycolmap==4.2.1 python -m scripts.reconstruction.process_orbit _old/DATASET/capture_20260826_172530 tmp/jan --images-only --stride 5
python -m scripts.reconstruction.process_orbit tmp/orbit-01 tmp/model-01 --profile visual --train-iterations 1000
$mesh = "--with","pycolmap==4.2.1","--with","trimesh","--with","scipy","--with","scikit-image","--with","xatlas","--with","coacd","--with","fast-simplification","--with","mujoco==3.3.7"
uv run --locked @mesh python -m scripts.reconstruction.process_orbit tmp/orbit-01 tmp/model-01 --profile metric --calibration data/camera_calibration/calibration.json --bounds @bounds --size-m @size
uv run --locked python -m scripts.reconstruction.merge_sessions tmp/orbit-01 tmp/orbit-02 --output tmp/orbit-skupaj
uv run --locked python -m scripts.reconstruction.compare_workflows tmp/model-01 tmp/model-02 --output tmp/primerjava
```

| Profil | Faze |
|---|---|
| `basic` | izbor slik, `sparse` (CPU SIFT, COLMAP), `dataset` (Nerfstudio `transforms.json`, delitev train/val/test) |
| `visual` | + `train` (Splatfacto), `gaussian` (PLY), `evaluate` (PSNR, SSIM, LPIPS na testnem naboru) |
| `metric` | + `sync` (poze kamere), `align` (Sim(3) COLMAP → OptiTrack), `dense` (izbrana metoda), `export`, `validate` (MuJoCo) |
| `full` | obe veji |

- `visual` teče v okolju Nerfstudio (`ns-train`, `ns-export`, `ns-eval` na PATH ali
  `reconstruction.nerfstudio_bin`).
- `--strategy views` izbere najostrejšo primerno sliko na vsak pogled, `interval` je enakomerna osnovna strategija.
  Vsaka sličica ima v `views.csv` razlog odločitve.
- `--holdout <mapa>` doda skupne testne slike. Uporabi iste za vse primerjane workflowe.
- `metric` potrebuje izmerjeno kalibracijo kamere (`relative_delay_seconds`,
  `translation_body_m`, `quaternion_body_from_camera_xyzw`), izrez `--bounds` in
  izmerjene mere `--size-m`. Izmišljene vrednosti dajo napačno merilo. Izrez in mere so v oseh MuJoCo.
  `--known-height-m` popravi merilo po izmerjeni višini.
- `workflow.json` hrani izvor, parametre in SHA-256 slik, `reconstruction/quality.json`
  pa zaključene in neuspele faze. Ponovni zagon nadaljuje neuspelo fazo;
  spremenjeni vhodi zahtevajo novo mapo.
- Posamezne faze lahko zaženeš tudi z `scripts.reconstruction.reconstruct <mapa> <faze...>`.
  `export` preslika OptiTrack v MuJoCo kot `(x, -z, y)`.

### Metoda za mrežo

Metodo izbereš v `config.yaml` z `reconstruction.mesh_method` (ali `--mesh-method`):

| Metoda | Potrebuje | Stanje |
|---|---|---|
| `stereo` (privzeto) | samo procesor, teksturiran predmet | preverjeno na sintetičnem predmetu in fotografijah vaze |
| `2dgs` | GPU s CUDA in okolje z `gsplat` (`gsplat_python`, npr. okolje Nerfstudio) | učenje preverjeno na procesorju v majhni ločljivosti, GPU ne |
| `sugar` | Linux ali WSL2, [SuGaR](https://github.com/Anttwo/SuGaR), okolje s CUDA 11.8 (`sugar_dir`, `sugar_python`) | klic pripravljen, nikoli zagnan |
| `colmap` | COLMAP s CUDA (`colmap`) | ni zagnano |

Za primerjavo zamenjaj metodo in ponovi isti ukaz z isto delovno mapo. Kamere, poravnava in izvoz so enaki, prejšnja
mreža se shrani v `reconstruction/mesh-<metoda>/`. Manjkajoče orodje se javi pred začetkom COLMAP.

```powershell
uv run --locked @mesh python -m scripts.reconstruction.evaluate_mesh tmp/model-01/reconstruction/export/visual.obj predmet.stl tmp/model-01/reconstruction/export/geometry.json --ignore-bottom-m 0.005
uv run --locked python -m scripts.reconstruction.compare_strategies --baseline tmp/O1 tmp/O2 tmp/O3 --improved tmp/I1 tmp/I2 tmp/I3 --output tmp/strategije
```

Rezultat 2DGS (`point_cloud.ply`) in Splatfacto si ogledaš v pregledovalniku Gaussov ali z `ns-viewer`, `export/model.xml` pa z
`uv run --with mujoco==3.3.7 python -m mujoco.viewer --mjcf=<pot>/model.xml`.
Kaj je preverjeno na katerih podatkih, je v [PROJECT_READINESS.md](PROJECT_READINESS.md).

## Uporaba knjižnice

```python
from pathlib import Path
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi

config = Path("config.yaml")
with drone_wifi(config), TelloDriver(**load_drone_config(config)) as drone:
    Path("photo.jpg").write_bytes(drone.take_photo().jpeg)
```

Uvozi in konstruktorji se ne povežejo z dronom. Za serijski zajem uporabi
`capture_series` ali `BackgroundCapture`, za let `TelloDriver.flight()` in
`rc_feedback()`. Podrobnosti API-ja so v [arhitekturi](ARHITEKTURA.md).
Podroben dnevnik se piše v `data/logs/`; nivo terminala določa `logging.console_level`.
