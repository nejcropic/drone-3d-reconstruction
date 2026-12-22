# Changelog

## Neizdano

### Dodano
- Kalibracija kamere `calibrate_camera` (`board`, `run`, `check`, `flight`): notranji parametri,
  lega kamere na telesu in zamik videa iz enega posnetka table ChArUco. Način `physical_orbit record`
  posname video in poze na tleh, brez vzleta.
- Izboljšana strategija zajema (`fly --strategy improved`): hitrost reference se zmanjša pri slabem
  sledenju, zasuku ali ostrini, nikoli ne preseže načrtovane. `--heights` izbere višine leta,
  `--recapture` posname samo manjkajoče odseke. Privzeto obnašanje leta je nespremenjeno.
- `merge_sessions` združi lete istega predmeta (višine, ponovni zajem) v eno sejo.
- Izbor slik z enim razlogom na sličico (`views.csv`), območjem predmeta, osvetlitvijo, ostrino in
  seznamom manjkajočih pogledov. Enakomeren izbor ostane kot osnovna strategija (`--strategy interval`).
- Metoda za mrežo je nastavljiva v `config.yaml` (`reconstruction.mesh_method`): `stereo`, `2dgs`,
  `sugar`, `colmap`. Ista delovna mapa lahko primerja več metod.
- Izvoz za MuJoCo: izločen in zaprt predmet, tekstura iz fotografij, več konveksnih trkovnih delov,
  preizkus stika. `evaluate_mesh` primerja mrežo s CAD.
- `compare_strategies` za ponovljene poskuse z vnaprej določenimi merili; metrike leta v `summary.json`.
- Skupne testne slike (`--holdout`) in delitev slik brez skoraj enakih sosedov med učnim in testnim naborom.
- Simulacija `physical_orbit_sim` poganja pravi krmilni klic na modelu tega drona; `compare_trajectories`
  primerja poti s 3D prikazom; `render_orbit` izriše zapis z znanim predmetom.
- Dokumenti [LABORATORIJ](docs/LABORATORIJ.md), [PREDLOGE](docs/PREDLOGE.md) in [PROJECT_READINESS](docs/PROJECT_READINESS.md).

### Spremenjeno
- **`run_physical_orbit.bat` ima nove številke:** 3 je zdaj posnetek na tleh, 4 osnovni let, 5 izboljšani let.
- `flight.csv` ima stolpec `speed_scale`.
- `plan` izpiše vidni pas predmeta (`visible_object_y_m`) in zavrne pot, ki ne gre v čas leta.
- Poravnava uporablja gladko izvorno uro OptiTracka, kadar je z njo izmerjena kalibracija.

### Popravljeno
- `identify_dynamics` je iskal časovno konstanto samo do 1,0 s, izmerjena je 1,3 s.
- `analyze_orbit_drift` ne odpove več pri vrsticah brez sledenja.
- Neuspela priprava rekonstrukcije pusti delovno mapo prazno, da ukaz lahko ponoviš.
- Napačna globinska slika ne ustvari več polne prostornine; izločanje predmeta iz šumne mreže ne porabi več vsega pomnilnika.

## 0.2.0 – 2026-12-17

Prva stabilna verzija po laboratorijskih poskusih 15. in 17. decembra.

### Dodano
- Nadzorovan fizični oblet `scripts.flight.physical_orbit`: nadzor vzleta s projekcijo
  dotika, prevzem iz izmerjene poze in hitrosti, umiritev, radialni prihod, en krog,
  neprekinjen zapis poz, RC, videa in `sdk_state`, analiza po `PRISTAL`.
- Horizontalno držanje in vrnitev nad vzletišče `scripts.flight.horizontal_hold`.
- Diagnostika posnetih poskusov: `analyze_hold_trials`, `hold_response_bounds`,
  `analyze_orbit_drift`, `identify_dynamics`.
- Enoten offline workflow rekonstrukcije (`process_orbit`) s profili basic, visual,
  metric in full ter primerjava workflowov.
- Laboratorijski zapisi in analize letov v `docs/lab/`.

### Spremenjeno
- Letalna logika je v paketu `drone_capture.flight` (`optitrack_hold`,
  `horizontal_hold_math`, `handoff_velocity`, `launch_handoff`, `orbit_launch`,
  `orbit_recording`). `drone_capture._optitrack_hold` je zdaj `drone_capture.flight.optitrack_hold`.
- Skripte so razdeljene v `scripts/flight`, `scripts/diagnostics`, `scripts/simulation`
  in `scripts/reconstruction`. `scripts.test_horizontal_hold` je `scripts.flight.horizontal_hold`.
- Meni rekonstrukcije je `drone_capture.ui.workflow_menu`.
- Identificiran odziv FB (`FIT_GAIN`, `FIT_TAU`, `FIT_DELAY`) je v `horizontal_hold_math`.
- Oblet: RC ±20, Kp 1,5, Kd 1,0 (izbrano na modelu odziva), nastavljivo v
  `physical_orbit.controller` (`kp`, `kd`, `rc_limit`) z validacijo.
- `config.yaml` je urejen po sklopih (strojna oprema, fizični oblet, simulacija, zajem).
  Preimenovano: `drone.min_baterry` → `drone.min_battery_percent`, `offline_orbit` →
  `simulation`. Neuporabljeni `drone.camera_quality` je odstranjen iz YAML (privzeto 1).
- Zahtevan je Python 3.12 ali novejši.
- Dokumentacija je skrajšana in prestrukturirana (`docs/`, `docs/lab/`, `docs/reference/`).

### Odstranjeno
- Enkratne študije, katerih rezultati so dokumentirani: `analyze_baseline`,
  `compare_orbit_views`, `check_metric_mesh`, `benchmark_handoff_velocity`,
  `compare_takeoff_recovery`, `evaluate_adaptive_orbit`, `benchmark_video`.
- Zaganjalniki `run_check_optitrack.bat`, `run_record_optitrack.bat` in
  `run_tello_preflight.bat` (na voljo v meniju oziroma z `python -m`).
- Zastareli dokumenti `PREGLED_IZHODISCA`, `LABORATORIJSKI_NACRT_2026-12-03`,
  `HOLD_SENSITIVITY_2026-12-15`, `HORIZONTAL_HOLD_TEST` (vsebina v `UPORABA.md` in
  zgodovini gita) ter generiran `primer_trajektorije.html`.

## 0.1.0

Gonilnik Tello (SDK in native JPEG), pasivni OptiTrack NatNet, zajem in analiza slik,
offline simulacija obleta in osnovna rekonstrukcija COLMAP.
