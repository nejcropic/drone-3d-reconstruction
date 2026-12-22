# Pripravljenost projekta za laboratorij

Neodvisna revizija, 21. in 22. december 2026, veja `feature/full-project-readiness`.

| | |
|---|---|
| Začetni commit | `9db51cf` (main, 0.2.0): 711 testov uspešnih, 2 preskočena |
| Končni commit | vrh veje; koda, na kateri so bili pognani spodnji preizkusi, je v `1b56865` |
| Strojna oprema | ni bila uporabljena, noben ukaz za let ali preverjanje na tleh ni bil pognan |

**Povzetek:** programska oprema za celotno pot od obleta do primerjave rezultatov obstaja in teče od začetka do konca na
sintetičnem predmetu z znano obliko (odstopanje 0,8 mm). COLMAP in izbor slik sta preverjena na posnetih letih. **Ni dokazano**, da
dron opravi krog: drift iz 17. 12. ostaja odprt in ga programska oprema ne odpravi. Učenje na grafični kartici še ni bilo zagnano.
Vrstni red dela v laboratoriju je v [LABORATORIJ.md](LABORATORIJ.md).

## Oznake

`VERIFIED — REAL DATA` (posneti leti ali prave fotografije, brez novega leta), `VERIFIED — SIMULATION`,
`VERIFIED — UNIT/INTEGRATION TESTS`, `IMPLEMENTED — NOT YET VALIDATED`, `BLOCKED — HARDWARE`, `BLOCKED — ENVIRONMENT`, `NOT IMPLEMENTED`.

## Sledljivost zahtev seminarja

| Zahteva | Izvedba | Stanje |
|---|---|---|
| 1. Krog s stalno hitrostjo, zapis, meje, prekinitev, LAND ob izgubi sledenja | `physical_orbit fly --strategy baseline` | VERIFIED — UNIT/INTEGRATION TESTS, VERIFIED — SIMULATION; cel krog BLOCKED — HARDWARE |
| 1. Stabilen prevzem po vzletu | `launch_handoff`, `orbit_launch` | en prevzem v `flight20`; stabilnost pri driftu BLOCKED — HARDWARE |
| 2. Več višin, polmer in pogledi glede na predmet in kot kamere | `--heights`, `visible_object_y_m`, `compare_trajectories` | VERIFIED — SIMULATION; let BLOCKED — HARDWARE |
| 2. Prilagodljiva strategija (sledenje, zasuk, ostrina) | `orbit_path.AdaptiveSpeed`, `--strategy improved` | VERIFIED — SIMULATION; korist v letu BLOCKED — HARDWARE |
| 2. Predmet v kadru s fiksno kamero | nos proti središču, `object_in_view` za vsako sličico | VERIFIED — REAL DATA (zazna, da predmeta v `flight20` ni v kadru) |
| 3. Izbor ostrih in pravilno osvetljenih slik, brez dvojnikov | `analysis/selection.py`, `views.csv` | VERIFIED — REAL DATA |
| 3. Ponovni zajem manjkajočih pogledov | `missing_views`, `--recapture`, `merge_sessions` | načrt poti in združevanje VERIFIED — SIMULATION; let BLOCKED — HARDWARE |
| 4. COLMAP, delež registriranih slik | `offline_colmap`, `process_orbit` | VERIFIED — REAL DATA |
| 4. Gaussian splatting (Splatfacto), PSNR, SSIM, LPIPS | faze `train`, `gaussian`, `evaluate` | ukazi VERIFIED — UNIT/INTEGRATION TESTS; učenje BLOCKED — ENVIRONMENT (brez GPU) |
| 4. Enake nastavitve in skupne testne slike za obe strategiji | `config.yaml`, `--holdout` | VERIFIED — SIMULATION (12/12 testnih slik) |
| 5. Trikotniška mreža iz Gaussov | `mesh_method: 2dgs` | učenje in mreža VERIFIED — SIMULATION na procesorju; GPU BLOCKED — ENVIRONMENT |
| 5. SuGaR kot v nalogi | `mesh_method: sugar` | IMPLEMENTED — NOT YET VALIDATED |
| 5. Mreža brez GPU / COLMAP s CUDA | `stereo` / `colmap` | VERIFIED — SIMULATION in oblika na pravih fotografijah / BLOCKED — ENVIRONMENT |
| 5. Izločen in popravljen predmet, merilo, tekstura, konveksni trki, MJCF | `offline_mesh`, `texture` | VERIFIED — SIMULATION (dejanski MuJoCo 3.3.7) |
| 5. Smer, velikost in stik v MuJoCo | faza `validate` | VERIFIED — SIMULATION |
| 6. Vsaj 3 + 3 ponovitve, RMSE, čas, slike, uspešnost | `compare_strategies`, `flight_metrics` | VERIFIED — UNIT/INTEGRATION TESTS; podatki BLOCKED — HARDWARE |
| 6. Geometrija z dodatnimi merami | `--size-m`, `--known-height-m`, `evaluate_mesh` | VERIFIED — SIMULATION |
| Metrična kalibracija kamere | `calibrate_camera` | VERIFIED — SIMULATION (izrisana tabla); prava tabla BLOCKED — HARDWARE |
| Zamik videa | `calibrate_camera flight` | VERIFIED — REAL DATA (0,10 s v dveh letih) |
| Članek, PPTX, video | [PREDLOGE.md](PREDLOGE.md) | predloge pripravljene; vsebina BLOCKED — HARDWARE |

## Ugotovitve revizije

| Resnost | Ugotovitev | Rešitev |
|---|---|---|
| visoka | Kalibracije kamere ni bilo mogoče izdelati, metrični del jo je le zahteval. | `calibrate_camera`, način `record` |
| visoka | Manjkali so več višin, izboljšana strategija in ponovni zajem. | `--heights`, `--strategy improved`, `--recapture` |
| visoka | Ločenih letov ni bilo mogoče rekonstruirati skupaj. | `merge_sessions` |
| visoka | Izbor je vzel najostrejšo sliko sektorja, tudi če so bile vse neostre ali predmeta ni bilo v kadru. | `selection.py` z razlogi |
| visoka | Kamera na višini 0,85 m ne vidi predmeta na tleh. | `visible_object_y_m`, podstavek v postopku |
| visoka | Trki so bili ena konveksna ovojnica brez teksture in popravila. | CoACD deli, zapiranje, tekstura, preizkus stika |
| visoka | Ena napačna globinska slika je ustvarila polno prostornino; izločanje predmeta je porabilo nad 13 GB. | popravek v `surface_fusion` in `isolate`, odkrit na fotografijah vaze |
| srednja | Sosednje, skoraj enake slike v učnem in testnem naboru so polepšale oceno. | delitev po skupinah pogledov, `--holdout` |
| srednja | `identify_dynamics` ni mogel najti τ nad 1,0 s, izmerjena je 1,3 s. | mreža do 2,5 s |
| srednja | Simulacija je uporabljala 5-krat hitrejši odziv od izmerjenega in ni imela stalnega drifta. | `physical_orbit_sim` s pravim krmilnim klicem |
| srednja | Zamik iz zasukov slike je pristranski zaradi stabilizacije slike (hipoteza). | zamik iz položajev kamer |
| srednja | Zamik, izmerjen na eni uri, se je lahko uporabil na drugi. | `pose_clock` v kalibraciji |
| srednja | Prekinjena priprava je pustila neuporabno delovno mapo; učenja ni bilo mogoče nadaljevati. | čiščenje, nadaljevanje z zadnje kontrolne točke |
| srednja | Piksel COLMAP in OpenCV se razlikujeta za 0,5 px. | upoštevano v vseh treh pretvorbah |
| nizka | `analyze_orbit_drift` je odpovedal pri vrsticah brez sledenja. | izpuščene |
| nizka | `evaluate_tracking.FlightDynamics` ima Janove šibke odzive. | ostane za preizkuse obnove povezav, v navodilih je označen |

Pregledano brez potrebne spremembe: vrstni red kvaternionov (xyzw), lastništvo SDK niti, čiščenje znotraj Wi-Fi, ročna potrditev
pristanka, brez samodejnega EMERGENCY, zavrnitev nepodprtih nastavitev videa (firmware odgovori `unknown command`, program tega ne šteje za uspeh).

### Zakaj dron odnaša

Meritve kažejo na **premalo avtoritete ob driftu, ki ga vgrajeno držanje položaja ne vidi**, ne na nestabilen regulator. V
`flight20` je bilo 120/120 ukazov v pravo smer, telemetrija pa je med driftom do 0,56 m/s poročala hitrost 0. Podlaga,
osvetlitev, IMU ali propeler so še hipoteze; ločijo jih poskusi T0 do T3 v [DIAGNOSTIKA_DRIFTA.md](DIAGNOSTIKA_DRIFTA.md).

## Odločitve

| Odločitev | Razlog |
|---|---|
| Regulator, ojačanja in meje RC ostanejo | v simulaciji je obstoječi FF + PD + I najboljši v vseh nominalnih in motenih primerih |
| Prilagodljiva hitrost samo zmanjšuje hitrost in je izklopljena, dokler je ne izbereš | nobena varnostna meja se ne razširi |
| COLMAP brez poz OptiTracka, nato Sim(3) | registracija je že 100 %; poravnava ostane neodvisna kontrola |
| `2dgs` namesto SuGaR kot glavna metoda na GPU | v literaturi natančnejši (0,80 proti 1,33 mm) in hitrejši; dela v okolju Nerfstudio |
| `stereo` kot privzeta metoda | deluje brez GPU in je edina preverjena v celoti |
| Brez mask predmeta za COLMAP | ozadje pomaga registraciji; predmet loči metrični izrez. Z maskami ni bilo primerjano |
| Cikcak ostane samo v simulaciji | odziv po višini ni izmerjen |

## Izvedeni preizkusi

Podrobnosti in ukazi: [kalibracija na letih](lab/2026-12-21_kalibracija_na_letih.md), [simulacije in rekonstrukcija](lab/2026-12-22_simulacije_in_rekonstrukcija.md).

| Preizkus | Podatki | Rezultat |
|---|---|---|
| Celoten nabor testov | simulirani SDK in NatNet | 762 uspešnih, 7 preskočenih (manjkajo težki paketi), 46 s |
| Testi rekonstrukcije s pravimi paketi (tudi torch, gsplat, MuJoCo) | sintetični | 69 uspešnih, 26 s |
| COLMAP | trije leti in 150 Janovih slik | 100 % registriranih, 0,68 do 0,81 px |
| COLMAP in stereo na vazi | 25 fotografij s telefona | 24/25, 0,54 px, prepoznavna oblika z luknjami |
| Celotna pot do MuJoCo | izrisan predmet | Chamfer 0,78 mm, mere do 3,6 mm |
| Dva združena leta | dve izrisani seji | 84/84, poravnava 0,46 mm, Chamfer 0,81 mm |
| Učenje 2DGS, procesor, 96 × 72 px | izrisan predmet | PSNR 28,9 dB, Chamfer 1,76 mm |
| Regulator, vzletišča, hitrosti | model tega drona | RMSE 9 mm nominalno, 32 mm ob sunkih |

Čas in pomnilnik na 4 jedrih brez GPU: COLMAP 50 do 210 s, stereo 40 do 65 s, izvoz nekaj sekund, pomnilnik do 2 GB pri 63 slikah.

## Znane omejitve

- LR odziv, navpični odziv in dejanska poraba baterije niso izmerjeni; simulacija jih predpostavlja.
- Noben arhiv ne vsebuje predmeta v kadru med vodenim letom. Izboljšan izbor zato še ni primerjan na dokončanem krogu.
- `stereo` potrebuje teksturo. Gladka bela površina pusti luknje.
- SuGaR, Splatfacto, gsplat na GPU in COLMAP s CUDA niso bili zagnani. LPIPS obstaja samo v poti Nerfstudio.
- Pri 3 + 3 ponovitvah statistična značilnost ni dosegljiva.
- Windows zaganjalniki so bili pregledani, ne pognani. Testi so tekli na Linuxu.
- Tipke operaterja med blokiranim klicem SDK ne delujejo (obstoječa omejitev).

## Kaj ostane

**Potrebuje opremo:** drift (T0 do T3), odziv LR/FB, kalibracija s tablo, prvi krog, uglasitev, 3 + 3 leti, slike predmeta, posnetek za video.

**Potrebuje računalnik z GPU:** namestitev Nerfstudio, kratko učenje (`--train-iterations 1000`), nato polno učenje in `mesh_method: 2dgs`.
Po učenju primerjaj isti posnetek s `stereo`. SuGaR samo, če ga želiš primerjati (Linux ali WSL2).

## Odvisnosti

Jedro se ni spremenilo. Težki paketi se dodajajo z `uv run --with` in niso v `pyproject.toml`.

| Paket | Preverjena različica | Licenca |
|---|---|---|
| numpy, opencv-python | 2.5.4, 5.0.0.93 | BSD-3, Apache-2.0 |
| djitellopy, tellopy, av | 2.5.0, 0.7.0, 19.0.2 | MIT, Apache-2.0, BSD-3 |
| plotly, questionary, rich, PyYAML, pytest | 7.2.0, 2.1.1, 15.0.0, 6.0.3, 9.2.0 | MIT |
| pycolmap | 4.2.1 | BSD-3 |
| trimesh, xatlas, coacd, fast-simplification | 5.2.6, 0.0.11, 1.0.14, 0.2.0 | MIT |
| scipy, scikit-image | 1.18.1, 0.26.0 | BSD |
| mujoco | 3.3.7 | Apache-2.0 |
| torch, gsplat (samo učenje) | 2.16.0, 1.5.3 | BSD-3 in druge, Apache-2.0 |

SuGaR ima [licenco Gaussian-Splatting](https://github.com/Anttwo/SuGaR/blob/main/LICENSE.md) (Inria in MPII); pred uporabo zunaj študija jo preberi.
