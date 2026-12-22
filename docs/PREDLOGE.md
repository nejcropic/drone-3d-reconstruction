# Predloge za članek, predstavitev in video

Prazna polja (`—`) izpolni samo z meritvami iz laboratorija. Rezultatov simulacije ne piši v iste
tabele. Vir vsakega polja je naveden, zato ga je mogoče ponovno izračunati.

## Zapis poskusa (en na let)

| Polje | Vrednost |
|---|---|
| Oznaka (O1–O3, I1a, I1b …), datum, ura | — |
| Commit (`git rev-parse HEAD`), kopija `config.yaml` | — |
| Baterija: številka, začetek, konec | — |
| Predmet, podstavek (višina), podlaga, osvetlitev | — |
| Vzletišče X, Z in `heading_error_deg` | — |
| Kalibracija kamere (SHA-256 iz `summary.json`) | — |
| Izid (`termination`), `PRISTAL`, opažanja | — |

## Tabela 1: sledenje in zajem

Vir: `strategies.csv` iz `compare_strategies`. Povprečje ± standardni odklon treh ponovitev in vse tri vrednosti v prilogi.

| Mera | Osnovna | Izboljšana | Meja |
|---|---:|---:|---:|
| RMSE položaja med obletom [m] | — | — | ≤ 0,05 |
| RMSE zasuka [°] | — | — | ≤ 5 |
| Čas zajema [s] | — | — | |
| Uspešni leti / vsi poskusi | — | — | |
| Kotna pokritost [°] | — | — | ≥ 345 |
| Posnete / izbrane slike | — | — | |

## Tabela 2: rekonstrukcija

| Mera | Osnovna | Izboljšana | Meja |
|---|---:|---:|---:|
| Registrirane slike [%] | — | — | ≥ 95 |
| Reprojekcijska napaka [px] | — | — | ≤ 1 |
| RMSE poravnave [mm] | — | — | ≤ 10 |
| PSNR [dB] / SSIM / LPIPS na skupnih testnih slikah | — | — | |
| Največja napaka mere [mm] | — | — | ≤ 5 |
| Chamfer [mm], F pri 2 mm | — | — | ≤ 3 |

## Tabela 3: metode za mrežo (iste slike, iste kamere)

Vir: `reconstruction/quality.json` (trenutna metoda in `other_meshes`), `geometry.json`.

| Metoda | Čas [min] | Pomnilnik GPU [GB] | Chamfer [mm] | F pri 2 mm | Napaka mere [mm] |
|---|---:|---:|---:|---:|---:|
| `stereo` | — | 0 | — | — | — |
| `2dgs` | — | — | — | — | — |
| `sugar` ali `colmap` | — | — | — | — | — |

## Slike

| Slika | Vir |
|---|---|
| 1. Shema sistema | diagram v [README](../README.md) |
| 2. Načrtovani pogledi in vidni pas | `compare_trajectories` (3D HTML) |
| 3. Referenca in dejanska pot | `analysis/trajectory.html` vsakega leta |
| 4. Zavrnjene in izbrane slike z razlogi | `views.csv`, `images/` |
| 5. Redki model s kamerami | COLMAP GUI ali `colmap/sparse` |
| 6. Testna slika ob izrisu | `reconstruction/evaluate/renders/`, `surfels-*/test/` |
| 7. Mreža, trkovni deli in predmet v MuJoCo | `export/model.xml` |
| 8. Primerjava strategij po ponovitvah | `strategies.html` |

## Članek (4 strani)

1. **Uvod** (½): problem, prispevek, omejitve Tella.
2. **Metoda** (1½): koordinatni sistemi, regulator PID s krmiljenjem naprej, prilagodljiva hitrost, izbor slik, COLMAP in
   Sim(3), 2DGS in izvoz mreže. Vsako odločitev podpri z virom ali poskusom.
3. **Poskusi** (½): prostor, predmet, protokol 3 + 3, vnaprej določena merila.
4. **Rezultati** (1): tabeli 1 in 2, slike 3, 4, 7 in 8.
5. **Razprava in sklep** (½): kaj meritve dokazujejo, kaj je ostalo nepreverjeno, neuspešni leti.

Napiši tudi: tri ponovitve ne omogočajo sklepa o statistični značilnosti; stabilizacija slike in LR odziv; razlika med simulacijo in meritvijo.

## Predstavitev (PPTX, 10 prosojnic)

1. Naslov in cilj. 2. Sistem. 3. Zakaj dron odnaša (izmerjeni drift). 4. Regulator in varnost. 5. Osnovna in izboljšana pot.
6. Izbor slik z razlogi. 7. COLMAP in Gaussian splatting. 8. Mreža in MuJoCo. 9. Rezultati 3 + 3. 10. Omejitve in sklep.

## Video (do 2 minuti)

| Čas | Kader |
|---|---|
| 0:00–0:10 | naslov, predmet |
| 0:10–0:30 | postavitev OptiTrack in preverjanje na tleh |
| 0:30–1:00 | oblet s telefona ob videu z drona in trajektoriji |
| 1:00–1:20 | izbor slik in redki model |
| 1:20–1:40 | Gaussian splatting in mreža |
| 1:40–1:55 | predmet v MuJoCo, preizkus stika |
| 1:55–2:00 | rezultat v eni številki |
