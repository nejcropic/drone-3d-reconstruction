# Navodila za uporabo

Vse ukaze zaženi iz korena repozitorija. Nastavitve so v [config.yaml](../config.yaml),
namestitev in hiter zagon v [README](../README.md). Pred vsakim letom preberi
[varnost letenja](VARNOST_LETENJA.md).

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
| **Meritve in zajem** | `run_measurement.bat` ali `uv run --locked python measurement.py` | načrt poti, preverjanje in snemanje OptiTracka, kalibracija LR/FB, preizkus +10 cm, načrt vrnitve nad vzletišče, načrt in preverjanje obleta, simuliran oblet, stanje Tella, serija slik |
| **Analiza zajema** | `run_analysis.bat` ali `uv run --locked python analysis.py` | statistika zajema, primerjava posnetkov in obletov, 3D-rekonstrukcija, primerjava workflowov, analiza kratkih preizkusov regulatorja, predvajanje Janovega obleta |
| **Fizični oblet** | `run_physical_orbit.bat` | 1 načrt brez povezave, 2 preverjanje na tleh, 3 nadzorovan oblet |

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
uv run --locked python -m scripts.simulation.simulate_orbit
uv run --locked python -m scripts.simulation.evaluate_tracking
uv run --locked python -m scripts.simulation.evaluate_orbit_speed
uv run --locked python -m scripts.simulation.replay_orbit --output tmp/replay
```

- `trajectory` določa geometrijo (`stacked_circles` ali `vertical_zigzag`),
  `offline_orbit` hitrost, zasuk, rampo, `adaptive`, seme in rok simulacije.
- `acquire_orbit` poveže dinamiko, watchdog povezav, regulator, sintetični video,
  analizo in sinhronizacijo. Scenariji: `healthy`, `recover`, `outage`, `no_sdk`,
  `no_tracking`, `unsafe`, `battery`, `camera`. `--compare` primerja fiksno in
  prilagodljivo napredovanje. [Rezultati](MERITVE.md#celoten-simuliran-oblet)
- `replay_orbit` predvaja Janove poze iz `_old/` in beleži hipotetične odločitve.

## Offline rekonstrukcija

Vhod je fizični zapis obleta ali mapa slik ene kamere. Za vsak workflow uporabi
novo delovno mapo zunaj `data/` in `_old/`. Težki paketi se dodajo z `uv --with`,
ne v lockfile. Isto je dostopno iz menija **Analiza → 3D-rekonstrukcija**.

```powershell
uv run --locked --with pycolmap==4.2.1 python -m scripts.reconstruction.process_orbit tmp/orbit-01 tmp/model-01
uv run --locked --with pycolmap==4.2.1 python -m scripts.reconstruction.process_orbit _old/DATASET/capture_20260826_172530 tmp/jan --images-only --stride 5
python -m scripts.reconstruction.process_orbit tmp/orbit-01 tmp/model-01 --profile visual --train-iterations 1000
uv run --locked --with pycolmap==4.2.1 --with trimesh --with scipy --with mujoco==3.3.7 python -m scripts.reconstruction.process_orbit tmp/orbit-01 tmp/model-01 --profile metric --calibration camera-calibration.json --bounds @bounds --size-m @size
uv run --locked python -m scripts.reconstruction.compare_workflows tmp/model-01 tmp/model-02 --output tmp/primerjava
```

| Profil | Faze |
|---|---|
| `basic` | izbor slik, `sparse` (CPU SIFT, COLMAP), `dataset` (Nerfstudio `transforms.json`, delitev train/val/test) |
| `visual` | + `train` (Splatfacto), `gaussian` (PLY), `evaluate` (PSNR, SSIM, LPIPS na testnem naboru) |
| `metric` | + `sync` (poze kamere), `align` (Sim(3) COLMAP → OptiTrack), `dense` (CUDA COLMAP), `export`, `validate` (MuJoCo) |
| `full` | obe veji |

- `visual` teče v okolju Nerfstudio (`ns-train`, `ns-export`, `ns-eval` na PATH ali
  `--nerfstudio-bin`). `dense` potrebuje zunanji COLMAP s CUDA (`--colmap`).
- `metric` potrebuje izmerjeno kalibracijo kamere (`relative_delay_seconds`,
  `translation_body_m`, `quaternion_body_from_camera_xyzw`), izrez `--bounds` in
  izmerjene mere `--size-m`. Izmišljene vrednosti dajo napačno merilo.
- `workflow.json` hrani izvor, parametre in SHA-256 slik, `reconstruction/quality.json`
  pa zaključene in neuspele faze. Ponovni zagon nadaljuje neuspelo fazo;
  spremenjeni vhodi zahtevajo novo mapo.
- Posamezne faze lahko zaženeš tudi z `scripts.reconstruction.reconstruct <mapa> <faze...>`.
  `export` preslika OptiTrack v MuJoCo kot `(x, -z, y)`.

Na Janovih slikah sta preverjena redki model (30/30 slik, 0,53 px) in priprava
podatkov. Poravnava, izvoz in trki so preverjeni samo na sintetičnih podatkih.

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
