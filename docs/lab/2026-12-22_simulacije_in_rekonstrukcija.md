# Preizkusi brez opreme (21. in 22. 12. 2026)

Trije viri podatkov so ločeni: **S** simulacija ali izrisani podatki, **A** analiza posnetih
letov, **F** prave fotografije s telefona. Nobeden ne potrjuje obnašanja drona v zraku.

## 1. Regulator (S)

`physical_orbit_sim` poganja pravi krmilni klic iz `physical_orbit` na modelu tega drona
(FB+10: K 0,0129 m/s na RC, τ 1,30 s, zamik 0,29 s). LR ni izmerjen, zato je predpostavka.

```powershell
uv run --locked python -m scripts.simulation.physical_orbit_sim tmp/sim --study controllers
```

RMSE položaja v krogu [mm]:

| Scenarij | PD | FF + PD | FF + PD + I (koda leta) | prilagojeno ojačanje |
|---|---:|---:|---:|---:|
| nominalno, drift 8,5 cm/s | 63 | 57 | **9** | 13 |
| sunki 4 cm/s | 71 | 65 | **32** | 40 |
| LR 0,6× FB | 85 | 79 | **22** | 32 |
| mrtva cona RC 4 | 70 | 65 | **17** | 25 |
| drift se vrti 3°/s | 69 | 56 | **35** | 41 |

- Odločilen je integralni člen, ki že obstaja. Zapletenejši regulator ni upravičen.
- Rezultat je skoraj enak za Kp med 1 in 2,5. `kp: 1.5` in `kd: 1.0` ostaneta.
- Izguba sledenja 0,04 s je neškodljiva, 0,10 s pa v modelu vedno konča let. Obnova zahteva tri sveže
  poze v 0,20 s. To je varnostno pravilo in ostaja nespremenjeno; Motive mora predmet in dron videti brez prekinitev.
- Hitrost 0,05 m/s namesto 0,02 m/s poveča RMSE z 9 na 12 mm.
- Prilagodljiva hitrost v simulaciji **ne zmanjša** RMSE. Njen namen je več sličic na pogled, kadar so slike neostre.

### Vzletišče (S)

Osem smeri drifta, uspešni prevzemi in krogi od 8:

| Oddaljenost od predmeta, zastavica | 5 cm/s | 8,5 cm/s | 12 cm/s | 16 cm/s |
|---|---:|---:|---:|---:|
| 0,8 m, brez zastavice | 8 | 5 | 0 | 0 |
| 0,8 m, `--accept-takeoff-drift` | 8 | 8 | 7 | 7 |
| 0,9 m, `--accept-takeoff-drift` | 8 | 8 | 8 | 5 |

Priporočilo je 0,8 m po diagonali kvadra. Pri driftu nad 8 cm/s najprej odpravi drift.

## 2. Trajektorije (S, samo geometrija)

`compare_trajectories tmp/poti` (višini ±0,12 m) z ocenjenim modelom kamere, 0,02 m/s, polmer 0,6 m:

| Pot | Čas | Slike | Pokrita površina | Razpon višinskih kotov (mediana) | Najmanjši odmik |
|---|---:|---:|---:|---:|---:|
| en krog | 196 s | 74 | 71 % | 1,9° | 0,45 m |
| dva kroga | 396 s | 149 | 93 % | 4,0° | 0,45 m |
| cikcak | 213 s | 79 | 80 % | 12,1° | 0,45 m |

Razpon kotov je občutljiv na izbiro višin: pri ±0,10 m je 10,8° za dva kroga in 8,1° za cikcak. Zato ne odloča med
njima. Zanesljiv sklep je, da ena višina pusti slabo tretjino površine nevidno.

Dva kroga ne gresta v en let (meja 300 s). Leti ju ločeno z `--heights` in združi z
`merge_sessions`. Cikcak bi šel v en let, vendar ga letalna koda ne podpira, ker navpični odziv ni izmerjen.

## 3. Izbor slik in COLMAP (A)

| Let | Izbor | Slike | Registrirane | Točke | Napaka | Čas |
|---|---|---:|---:|---:|---:|---:|
| `firstorbit` | izboljšan | 42 | 42 | 2305 | 0,706 px | 72 s |
| `firstorbit` | enakomeren | 72 | 72 | 8157 | 0,756 px | 99 s |
| `first-orbit-09` | izboljšan | 51 | 51 | 6854 | 0,769 px | |
| `first-orbit-09` | enakomeren | 72 | 72 | 6942 | 0,727 px | |
| `flight20` | enakomeren | 72 | 72 | 6127 | 0,805 px | |
| Janove slike | vse | 150 | 150 | 19001 | 0,727 px | 208 s |

Izboljšan izbor v `flight20` pravilno ne vrne nobene slike, ker predmeta ni v kadru. Mediana ostrine izbranih
slik je v `firstorbit` 0,060 proti 0,027, v `first-orbit-09` pa 0,038 proti 0,047. Izboljšan izbor
torej ni vedno ostrejši in v teh letih ne da več toček. V arhivih ni predmeta in noben krog ni dokončan,
zato to ni primerjava strategij.

### Ali naj COLMAP uporabi poze OptiTracka? (A)

| Let | Način | Registrirane | Točke | Napaka | Čas | Odstopanje od poz telesa RMS / max |
|---|---|---:|---:|---:|---:|---:|
| `firstorbit` | samo slike, nato Sim(3) | 42/42 | 2305 | 0,706 px | 49 s | 7,7 / 17,7 mm |
| `firstorbit` | poze kot predhodna ocena | 42/42 | 5909 | 0,778 px | 94 s | 7,1 / 15,5 mm |
| `first-orbit-09` | samo slike, nato Sim(3) | 51/51 | 6854 | 0,769 px | 40 s | 16,4 / 48,7 mm |
| `first-orbit-09` | poze kot predhodna ocena | 51/51 | 6823 | 0,773 px | 98 s | 15,1 / 43,3 mm |

Odstopanje vsebuje neznan odmik kamere od telesa. **Odločitev:** ostane samo slikovni COLMAP s poravnavo Sim(3).
Registracija je že popolna, razlika v odstopanju je pod 1,5 mm, čas pa je pol krajši. Poravnava ostane
neodvisna mera kakovosti; če bi poze vstopile v COLMAP, te kontrole ne bi bilo.

## 4. Mreža in MuJoCo na znanem predmetu (S)

`render_orbit` izriše zapis v obliki pravega leta z znanim nekonveksnim predmetom 200 × 140 × 170 mm.
Celotna pot `process_orbit --profile metric`:

| | stereo (procesor) | 2DGS (procesor, 96 × 72 px, 300 iteracij) |
|---|---:|---:|
| Poravnava z OptiTrackom RMSE | 0,42 mm | ista |
| Chamfer do resnice | **0,78 mm** | 1,76 mm |
| F pri 2 mm / 5 mm | 0,996 / 1,000 | 0,798 / 0,928 |
| Največja napaka mere | 3,6 mm | |
| PSNR / SSIM testnih slik | | 28,9 dB / 0,879 |

Spodnjih 6 mm je izvzetih, ker predmet stoji na podlagi. Izvoz ima zaprto mrežo, teksturo in 6 konveksnih
trkovnih delov; preizkus stika v MuJoCo uspe. Celoten potek potrebuje do 1,9 GB pomnilnika.
2DGS je tu v namerno majhni ločljivosti, zato stolpca **nista primerjava metod**. Dokazuje, da učenje,
izris globine in izvoz delujejo. Pot na grafični kartici (gsplat) ni bila zagnana.

**Dva leta v enem modelu:** `merge_sessions` je združil dve ločeno izrisani seji na treh višinah in z različnima
začetkoma snemanja. COLMAP je registriral 84/84 izbranih slik, poravnava je 0,46 mm, Chamfer 0,81 mm, F pri 2 mm 0,994,
največja napaka mere 2,8 mm. Pretvorba časa in poz je s tem preverjena do konca.

## 5. Prave fotografije: bela vaza (F)

25 fotografij s telefona, bela vaza z reliefom in jabolko, brez OptiTracka in zato brez merila.
COLMAP registrira 24/25 slik (7119 točk, 0,541 px, 77 s).

Vaza je razkrila dve napaki, ki ju čisti sintetični podatki niso:

| | prej | zdaj |
|---|---:|---:|
| Trikotniki zlite površine | 2 855 025 | 257 690 |
| Izločanje predmeta | sesutje, poraba nad 13 GB | 0,4 s, 274 MB |
| Sintetični predmet, Chamfer | 0,82 mm | 0,78 mm |

Vzrok prve: ena sama napačna globinska slika je lahko praznino razglasila za poln prostor. Zdaj
morata prostornino zakriti najmanj dva pogleda in noben je ne sme videti prazne. Vzrok druge: knjižnica je
kopirala vsak od več deset tisoč drobnih delov. Zdaj je oblika vaze prepoznavna, vendar ima luknje, kjer
bela površina nima teksture. Referenčne mere vaze ni, zato natančnost ni ocenjena.

**Nasvet za laboratorij:** izberi predmet z vidno neponavljajočo se teksturo (potiskan ali polepljen).

## 6. Izbira metode za mrežo

Naloga metodo navaja kot primer (SuGaR). Podatki iz literature na zbirki DTU:

| Metoda | Chamfer | Čas učenja |
|---|---:|---:|
| SuGaR | 1,33 mm | 52 min |
| 2DGS | 0,80 mm | 9 do 11 min |
| RaDe-GS | 0,68 mm | 8 min |
| PGSR | 0,52 mm | 30 min |

Vira: [MILo](https://arxiv.org/html/2506.24096), [GGGS](https://arxiv.org/pdf/2601.17835). To niso naše meritve.
Izbran je 2DGS: natančnejši in hitrejši od SuGaR ter na voljo v knjižnici `gsplat`, ki jo Nerfstudio že namesti.
SuGaR (samo Linux ali WSL2) ostane za primerjavo, `stereo` pa kot pot brez grafične kartice.
