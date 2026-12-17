# Potrjene meritve zajema

Posodobljeno 15. decembra 2026. Tu so zbrani odločilni rezultati.
Izvorni CSV/JSON/slike ostajajo v data/. Uporaba skript je v [navodilih](../UPORABA.md).

## Fizični poskus 15. decembra 2026

Ločena seja na tleh `orbit-preflight-20261215-180306-809311` je shranila
287 poz in 7 sličic. Povzetek leta `orbit-fly-20261215-180319-890957`
v `sess.txt` kaže vzlet in operatersko potrditev PRISTAL. Med prihodom
je po 49 ukazih potekel termin RC. Vodenje je trajalo 2,641 s od predaje
nadzora po vzletu, načrtovani prihod 32,251 s. Kroženje se še ni začelo.
Shranjenih je 493 opaženih sličic, od tega 67 med vodenjem. Vseh 67 ima
ocenjeno ujemanje s pozo, izbor je dal en pogled. Položajni RMSE 44,2 mm
in RMSE zasuka 0,70° veljata za sledenje referenci med prihodom.
Pri vzletu je smer od telesa do središča po izbrani konvenciji −89,32°,
izračunani yaw telesa −175,21°. Operater je nos usmeril proti predmetu.
V arhivu leta ima vzorec 699523 ob zahtevi za vzlet pri projekciji
lokalne osi −Z smer −85,19°. Odstopanje od smeri proti predmetu se tako
zmanjša s 85,89° na 4,13°. To je ocena iz ene postavitve. Pri predvajanju
poze 700134 bi načrtovani prihod trajal približno 6,96 s z osjo −Z.
Dejanski odziv po spremembi še ni preverjen.

V `flight.csv` je 50 korakov, v `rc.csv` 49 končanih klicev. Zadnji
korak je ob 452466,578 s, približno 35 ms za nominalnim terminom.
Ukaz je bil zavrnjen pred oddajo. Med prejemoma poz je vrzel 47 ms,
med opaženima slikama 379 in 380 pa 109 ms. Časi so kvantizirani.
Zapisi ne ločijo zamude razporejevalnika, niti in same obdelave.
Odzivi LR od −1 do 2 in FB od −3 do 1 so bili sočasni z drugimi kanali.
Iz teh kratkih podatkov ne moremo zanesljivo določiti vodoravne preslikave.

Ločeni lokalni preizkus na Windows s simuliranim SDK in 61 klici vzorčenja
pri 20 Hz je pokazal največji absolutni odmik od urnika 16,18 ms z uro
`monotonic()` in 0,56 ms s `perf_counter()`. Po ena meritev brez
videotoka in NatNeta. To ni potrditev časovnega obnašanja med letom.

## Celoten simuliran oblet

14. decembra 2026, Windows. [Ukazi za ponovitev](../UPORABA.md#celoten-oblet-brez-strojne-opreme).
Po en par za `healthy` in `recover`. V paru so enaki seme 42, šum po
korakih, trenutki motenj, začetna poza, teksture in dinamika. Dva kroga
polmera 1 m pri Y = 0,6 in 1,0 m, 60 načrtovanih pogledov, 18 mm/s,
3°/s, rampa 1 s, RC ±10, zakasnitev ukazov 100 ms, časovna konstanta
250 ms in sunek vetra 18 mm/s med 0,8 in 1,3 s. Standardni odklon
šuma je 1,5 mm po osi in 0,18° za zasuk. Nominalna pot traja 720,034 s.

| Scenarij | Napredovanje | Položaj RMSE / maks. [mm] | Zasuk RMSE / maks. [°] | Čas do konca poti [s] | Slike / načrt | Poze / slike | Pokritost [°] |
|---|---|---:|---:|---:|---:|---:|---:|
| healthy | fiksno | 6,859 / 13,214 | 0,235 / 0,878 | 720,70 | 60/60 | 60/60 | 347,98 |
| healthy | prilagodljivo | 6,274 / 11,976 | 0,227 / 1,036 | 799,65 | 60/60 | 60/60 | 347,95 |
| recover | fiksno | 6,854 / 12,988 | 0,234 / 0,878 | 722,25 | 60/60 | 60/60 | 348,00 |
| recover | prilagodljivo | 6,258 / 12,038 | 0,227 / 1,033 | 801,95 | 60/60 | 60/60 | 347,99 |

Zaključek poti z umiritvijo je uspel v 2/2 poskusih vsake strategije.
Čas vključuje vzpostavljanje povezav in premore. Sledijo še 4 s umirjanja.
V zadnji sekundi morajo biti vse meritve veljavne z napako do 20 mm in 3°.
Napake so iz vseh veljavnih poz proti zapisani referenci, vključno s premori
in umirjanjem. Pokritost je 360° minus največja krožna vrzel azimutov
sinhroniziranih zajemov okoli središča XZ, združeno po višinah. Prilagajanje
zmanjša položajni RMSE za 8,5–8,7 %, podaljša pot za približno 11 % in
poveča največjo napako zasuka. Vzorec je premajhen za oceno zanesljivosti.

| Scenarij | Napredovanje | Krmilni korak mediana / p95 / maks. [ms] | Vrh tracemalloc [MiB] | Stenski čas zajema [s] |
|---|---|---:|---:|---:|
| healthy | fiksno | 1,139 / 2,056 / 13,296 | 4,09 | 81,27 |
| healthy | prilagodljivo | 1,201 / 2,850 / 29,105 | 3,45 | 102,03 |
| recover | fiksno | 1,072 / 1,902 / 29,546 | 4,11 | 80,29 |
| recover | prilagodljivo | 1,218 / 2,277 / 11,475 | 3,44 | 86,03 |

`perf_counter` meri `watch.step` brez čakanja na niti. Vrh sledenih alokacij
med zajemom izpušča del izvornega pomnilnika in poznejšo analizo. Obremenitev
računalnika med zagoni se je spreminjala. Dva maksimuma sta presegla 25 ms.
Roki simulacije tečejo po virtualni uri pri 20 Hz. Rezultati ne zagotavljajo
pravočasne oddaje RC na opremi.

Začetna potrditev pri 0,40 s je zahtevala 8 korakov HOLD. Pri `recover`
sta izguba Wi-Fi pri 1,25 s in NatNeta pri 1,35 s zahtevali eno dodatno
vzpostavitev SDK in en ponovni zagon NatNeta. Nadaljevanje pri 1,95 s,
po neveljavnih pozah od 3,25 s še pri 3,55 s. Skupaj 28 korakov HOLD,
brez zajema med prekinitvami. Vsi štirje zagoni so zaključili simulirani
pristanek in niti. Ločeni `outage` je pri 6,25 s sprožil `recovery_timeout`,
ohranil 1/60 slik z ujemajočo se pozo in zaključil niti. LAND je bil zahtevan,
pristanek je ostal nepotrjen. Testi preverijo tudi manjkajoč SDK ali NatNet,
nevaren odmik, nizko baterijo, rok leta, kamero, zapis, Ctrl+C in napako rekonstrukcije.

Na fiksnem `healthy` je pycolmap 4.2.1 registriral 60/60 slik v enem modelu
s 7863 točkami in povprečno napako reprojekcije 0,141 px. Priprava podatkov
in poravnava Sim(3) sta uspeli s 60/60 središči in RMSE 2,853 mm.
Sintetični prizor in sočasni virtualni časovni žigi ne preverjajo kalibracije
Tella, meritev zakasnitve ali fizičnega leta.

Preverjanje 14. decembra 2026 je zaradi nedostopne privzete mape pytest
uporabilo ločene začasne mape. Za ponovitev izberi nova imena, ker pytest
izprazni `--basetemp`. Celoten zaklenjeni nabor je imel 458 uspešnih testov,
23 uspešnih podtestov in en izpuščen test z izbirnimi odvisnostmi.
Ločeno je z dodatnimi paketi uspelo vseh 12 testov rekonstrukcije.

```powershell
uv run --locked pytest -q tests/test_acquire_orbit.py --basetemp=tmp/pytest-acquire-02 --tb=short
uv run --locked pytest -q --basetemp=tmp/pytest-orbit-full-01 --tb=short
uv run --locked --with trimesh --with scipy --with mujoco==3.3.7 python -m pytest -q tests/test_reconstruct.py --basetemp=tmp/pytest-orbit-recon-01 --tb=short -rs
```

## Sočasni video in krmiljenje

Po en [simulirani zagon](../UPORABA.md#sočasni-zajem-v-simulaciji) na
kratkem loku z osmimi pogledi. Sintetični JPEG 960 × 720 pri nominalnih
30 Hz, OptiTrack 40 Hz, regulator 20 Hz in zapis PNG brez kompresije.
Vsi časi v tabeli so v ms.

| Scenarij | Koraki | Perioda p95 / max | Delo zanke p95 / max | Zajem mediana / p95 | Vrh MiB | Izpuščene / dekodirane | Shranjene |
|---|---:|---:|---:|---:|---:|---:|---:|
| healthy | 125 | 50,57 / 51,54 | 2,81 / 4,69 | 109,15 / 126,97 | 17,86 | 62 / 186 | 8/8 |
| recover | 157 | 50,41 / 51,02 | 2,43 / 2,92 | 89,88 / 116,56 | 17,79 | 78 / 234 | 8/8 |
| outage | 126 | 50,42 / 51,14 | 2,05 / 2,96 | 97,88 / 97,88 | 13,75 | 62 / 187 | 1/8 |

Delo zanke vključuje simulacijo, odločanje in oddajo v vrsto. Zajem traja
od opazovanja do preimenovanja PNG. Vrh meri tracemalloc in ne zajame
vsega pomnilnika procesa. Število izpuščenih zajema dekodirane sličice,
ki jih zanka ni prevzela po začetni predpomnjeni sliki. Ločeno je izbor
zavrnil 115, 147 in 123 prevzetih sličic. Izgub paketov H.264 nismo merili.

Vsi trije zagoni so uporabili po eno nit za ukaze, poslali simulirani LAND
in zaključili delovne niti. Pri obnovi je bilo 29 korakov HOLD, en ponovni
zagon NatNeta in tri potrditve pripravljenosti skupaj z začetno.
`scripts.reconstruction.reconstruct sync` je povezal 8/8 slik. Trajni izpad je sprožil
`recovery_timeout`. Poslani LAND ne potrjuje prejema. Meritev ne preverja
fizičnega leta, kalibracije, registracije COLMAP ali celotne poti iz YAML.

## Fotografija proti video sličici

JPEG photo low je2592×1936, video_frame PNG960×720. JPEG ohranja več teksture,
video kaže blokovne/barvne artefakte. Večja ločljivost sama ne dokazuje boljše
rekonstrukcije. PNG/JPEG bajti niso enakovredna mera kakovosti ali omrežnega prometa.
Čas JPEG vključuje ukaz/pripravo/prenos, čas videa branje računalniškega cachea;
noben ni ekspozicijski timestamp.

| Primerjava | JPEG low | Video PNG | Dokaz |
|---|---|---|---|
| 31.10., ista postavitev | 509675B /1.281s | 520809B /~0s branja | 10+10 slik; SIFT152/171, podrobnosti prta jasnejše v JPEG |
| comparison_20261101_153538_679891 | 723750B /2.047s | 503243.5B /~0s branja | 10+10; SIFT159/176, ogrevanje2.05s; tudi poznejši video artefakti |

Prva primerjava: data/photos/series_20261031_200420_917483_photo in
series_20261031_200105_420050_video_frame; analiza
`data/analysis/photo_vs_video_20261031_2004/`. Druga:
series_20261101_153428_563146_photo in series_20261101_153242_232050_video_frame;
analiza `data/analysis/comparison_20261101_153538_679891/` je uporabljena za prilogo mentorju.
V prvi seriji je prva video sličica vidno poškodovana; ogrevanje kasneje zmanjša
začetno težavo, ne odpravi vseh artefaktov. Homografija pri globini ni ground truth.

## Native JPEG low/high in hitrost

- series_20261031_193630, po10 slik: high1058254.5B/2.1095s, low496532B/1.2735s.
  Low približno53% manj bajtov in40% krajši čas. Vizualna razlika na statičnem
  detajlu zmerna; premikajoča oseba preprečuje neposredno referenčno primerjavo.
- Kvantizacijske tabele dosledno razlikujejo kakovosti: nastavitev ima učinek.
  Firmware video bitrate/resolution ukazov nasprotno ne podpira.
- Odstranitev dodatnega premora: photo153428 približno29.798s za10 slik,
  photo153955 24.127s (izpis24.12), približno19% manj. Novi JPEG večji in počasnejši;
  to ni kontrolirana primerjava prenosa. Mediana razmikov3.045→2.360s.
- photo_20261101_154927_924434: matrika low/high × interval0/1 × inline/background,
  timeout v9. od16 blokov,25 merjenih slik. Low1.9455s (prvi podatek1.047/prenos0.891),
  high2.906s (1.141/1.750). Disk največ0.016s, brez jasnega background prihranka.
  Low inline pri intervalu0/1:1.969/1.974s na sliko. Ni popolne matrike/zmagovalca.

## Zanesljivost in premori

| Seja (1.11., pod data/speed_tests/) | Izid |
|---|---|
| photo_reliability_20261101_161037_448236 | 15/15 |
| photo_reliability_20261101_161121_704149 | 9/15, zahteva10 brez podatkov |
| photo_reliability_20261101_161825_919808 | 3/15, med timeoutom297 telemetrijskih paketov |
| photo_cooldown_20261101_162211_253748 | 0.5s:15/15;0.25s:8 uspehov; nato odklop in poškodovan JSON zaradi State objekta (pisanje popravljeno) |
| photo_cooldown_20261101_162421_065735 | 0.5s:15/15;0.25s:4/15 |
| photo_cooldown_20261101_163026_933833 | 0.5s:15/15;0.25s:15/15;0s:6/15, odklop šele+18.891s |
| photo_cooldown_20261101_170404_214452 | 0.5s:11/30; odgovor00 pri+0.452s,272 telemetrijskih paketov, brez datoteke |
| photo_hover_20261101_183705_132597 | med letom9/15, zahteva10 brez datoteke kljub odgovoru00 in60 telemetrijskim paketom |

Zaključek: premor0.5s in letenje težave NE odpravita. Hipotezi polnega bufferja
ali pregrevanja nista potrjeni. Daljši timeout sam ni rešitev; ne ponavljaj foto
zahteve v isti neuporabni seji, ker lahko zamenjaš pozno datoteko z novo.

## Zadnji foto let 183705

9 JPEG se v celoti dekodira. Mediana1.422s, prvi podatek0.614s, prenos0.813s,
593838B. Kontaktni list vseh9 in polna slika5 vizualno pregledana: brez očitne
korupcije, prisotna mehkoba/šum in izgubljeni svetli detajli. Kadriranje se precej
spreminja, oseba se premika; to ni kontroliran zajem statičnega objekta.
Pristanek je v [VARNOST_LETENJA](VARNOST_LETENJA.md) označen kot nepopolno zabeležen.

## Kaj še ni izmerjeno

Kakovost COLMAP/GS iz naših zajemov, dejanski ekspozicijski časi, kamera-marker
extrinsic, merilo, metrična napaka držanja položaja in zanesljivost ob izgubi zveze.
Ne enači uspešnega dekodiranja, ostrosti ali programske simulacije s temi dokazi.

## Spletne sledi za timeout (hipoteze, ne popravki)

- [Go native knjižnica](https://pkg.go.dev/github.com/SMerrony/tello#Tello.TakePicture):
  opozori na občasno neizvedeno foto zahtevo, brez potrjene rešitve.
- [TelloLib](https://github.com/Kragrathea/TelloLib/blob/master/TelloLib/Tello.cs):
  podoben zaključek prenosa; FILE_SIZE ACK se razlikuje od TelloPy echo.
- [Prvotni reverse engineering](https://tellopilots.com/threads/tello-whats-possible.88/page-12):
  kratki FILE_SIZE payload00 je znano dodatno obvestilo.
- [MathWorks](https://www.mathworks.com/help/matlab/supportpkg/ryze-tello-shuts-down-when-idle.html):
  pregrevanje med mirovanjem; uporabno hlajenje na tleh, ne razlaga vseh naših timeoutov.
- [SDK/native konflikt](https://github.com/hanyazou/TelloPy/issues/95): protokolov ne mešamo.
- [Uporabnikova forum tema](https://tellopilots.com/threads/python-not-working-with-tello.6853/):
  SDK vzlet/pristanek in tekstovni UDP; brez rešitve native JPEG timeouta.

## OptiTrack — laboratorijsko preverjanje 5. 11. 2026

Delujoča povezava na istem računalniku:
- Motive 2.3.7, NatNet 3.1.
- Motive Local Interface: loopback.
- Broadcast Frame Data in Rigid Bodies: On.
- Transport: Unicast.
- server_address in client_address: 127.0.0.1.
- command_port: 1510, data_port: 1511.
- TELLO_RB Streaming ID: 15; rigid_body_id: 15.

check_optitrack.py je prejel veljavno pozo RB 15, staro 16 ms.
Pred tem je tracking_flag_false pomenil neveljavno sledenje telesu.

Seja session_20261105_122613_075608:
2172 meritev v 18,094 s, približno 120 meritev/s.
Prekinjena pred načrtovanimi 30 s. Povprečje ne potrjuje odsotnosti
izpadov ali veljavnosti vseh poz.

Ročni premiki so bili glede na dron, s približno stalno orientacijo.
V seji session_20261105_123023_388234 so razločeni premiki:
+X približno 1,00 m, −X 1,10 m, −Z 0,79 m, +Z 0,85 m,
+Y 0,69 m in −Y 0,66 m.

Potrjeno: +Y pomeni gor.
Začasna razlaga: desno približno +X, naprej približno +Z.
Predznaka vodoravnih smeri zahtevata še potrditev zaporedja premikov
druge seje. To ni splošna preslikava osi drona: po zasuku se spremeni.

Koordinate ostajajo izvorne osi Motive v metrih.
Kvaternion je qx,qy,qz,qw. NatNet timestamp ni čas ekspozicije slike.

Naslednji korak: potrditi vodoravni smeri z ločenima ročnima premikoma,
nato preveriti neprekinjenost in veljavnost poz ter odmik TELLO_RB
od kamere. Povezava vodenja z zajemom še ni preverjena.

## Sledenje 10. decembra 2026

### Obstoječe meritve in predvajanje

Pod `data/lab` so trije poskusi premika za +100 mm po X. Za napako do
zapisane reference uporabimo evklidsko razdaljo XYZ v fazi `outbound`.
Izločimo kopije z `rc_dispatch` in vrstice za prehod med fazama.
Zadnji stolpec prikazuje nasičenje vsaj enega kanala pri predvajanju
z novim regulatorjem na istih pozah brez ponovnega vzleta in umirjanja.

| Datoteka | Poze | RMSE [mm] | Najmanjša napaka [mm] | Novi RC na meji ±10 |
|---|---:|---:|---:|---:|
| flight.csv | 80 | 140,14 | 100,00 | 80/80 |
| flight_2.csv | 80 | 68,20 | 39,86 | 77/80 |
| flight_new/flight.csv | 10 | 105,46 | 74,63 | 9/9 |

Prva dva zapisa po 4 s kažeta odmika XYZ približno (112, −58, 143) in
(97, −50, −7) mm. Ob vrnitvi odmik preseže 200 mm. Tretji preseže mejo že
po 0,453 s pri (143, −107, −107) mm, zato zadnja poza ne dobi ukaza.
Zasuk se glede na začetek v posameznem zapisu spremeni za manj kot 0,6°.
Lokalna starost poz je največ 16 ms. To ne izključuje zamika pred sprejemom.
Ročni zapis `measurements.csv` vsebuje 256 neveljavnih od 3602 okvirjev
(niza 250 in 6). Ob predvajanju pri 20 Hz prvi dolg izpad sproži prekinitev
0,20 s po zaznavi. Kratek SDK let izstopi že ob prvi zaznani izgubi.

Verjetni dejavniki so začetni drift, zamik odziva, nasičenje, nepreverjena
orientacija TELLO_RB in odziv konkretnega drona. Stara zanka je po vsakem
vzorcu zahtevala ničelni RC. DJITelloPy 2.5.0 lahko preskoči klic v 1 ms po
prejšnjem, zato je bila mogoča izguba naslednjega popravka. Prva dva dnevnika
nimata RC, zadnji hrani le klice izvajalnika. Prejema, dejanskega vzroka in
učinka novih ukazov iz teh datotek ne moremo določiti.

### Simulacija 13. decembra 2026

[Ponovitev](../UPORABA.md#primerjava-vodenja-brez-strojne-opreme) primerja
isti PD z ničelno referenčno hitrostjo in s predkrmiljenjem (PK) na isti
časovni poti. To je primerjava algoritmov v modelu, brez merjenja novega leta.
Pri 20 Hz uporabimo RC ±20, 24 mm/s, do 5°/s, 1 s za pospešek in zaviranje,
50 ms stare poze, 100 ms zakasnitve ukaza, dinamiko prvega reda s konstanto
0,25 s, drugačne odzive kanalov, 6° zamika osi, šum 1,5 mm in 0,18°,
sunek +18 mm/s po Z za 0,5 s in izpad enega vzorca. To so predpostavke.

Vsaka celica kaže rezultat brez PK → s PK. RMSE je povprečje petih ponovitev
(semena 0–4) skozi pot in še 4 s držanja. Vrhovi so največje vrednosti čez
vse ponovitve. Prenihaj meri pozitivni premik čez končno ravnino v smeri
zadnjega odseka po koncu poti. Zadnji stolpec je največja napaka v zadnji sekundi.

| Pot in čas reference | RMSE [mm] | RMSE zasuka [°] | Vrh [mm] | Prenihaj [mm] | Konec [mm] |
|---|---:|---:|---:|---:|---:|
| Daljica 100 mm, 5,17 s | 28,96 → 5,84 | 0,03 → 0,03 | 48,06 → 10,67 | 0 → 1,85 | 8,55 → 0,96 |
| Dva kroga iz YAML, 540,28 s | 46,23 → 8,54 | 2,75 → 0,20 | 53,12 → 13,99 | 0 → 9,81 | 5,69 → 2,25 |
| Krog iz trajectory.csv, 262,68 s | 45,94 → 8,61 | 2,78 → 0,20 | 47,52 → 11,57 | 0 → 9,84 | 5,96 → 2,22 |

Oba regulatorja sta na vsaki poti 5/5 ponovitev zaključila znotraj 20 mm
in 3° vso zadnjo sekundo. Predkrmiljenje zmanjša zaostanek in poveča
prenihaj glede na PD. Majhna končna napaka v modelu
še ne dokazuje stabilnosti pri drugačnih odzivih ali na strojni opremi.

Ločeni test dejanske zanke `fly_step` s simuliranim SDK in idealnim
Janovim modelom pri začetnem zasuku 0° ter RC ±10 doseže le med 5 in 7 cm
pred obveznim obratom in se vrne v toleranco. Pri 3,5 s po umirjanju bi
že za vstop v toleranco potrebovali povprečno 22,9 mm/s. Janova matrika
pri čistem +X in FB=10 napove približno 18 mm/s. Časov in varnostnih mej
ne zvišuj na podlagi simulacije. [Laboratorijsko preverjanje](VARNOST_LETENJA.md#preizkus-sdk-z-optitrackom)

### Občutljivost na ojačenje in zamik

V Janovem `_old/REZULTATI/finalni_let_2_9_1.csv` (386 vzorcev) je razmerje
`Σ‖ΔXZ‖ / Σ(‖M [LR,FB]‖ dt)` približno 4,16. Odviti zasuk 372° deljen z
`Σ(rc_yaw dt)` da −0,648 °/s na RC. Prevladuje LR (mediana 19, FB 2).
Šum podaljša izmerjeno pot, kanali so sklopljeni in ukazi nepotrjeni.
Iz tega ni mogoče ločeno določiti obeh stolpcev M, mrtvega območja ali
zamika. Decembrski zapis ima le devet zabeleženih ukazov. Zato smo razmerji
uporabili za preizkus občutljivosti in ohranili zgodovinsko preslikavo.

V `test_delayed_gain_mismatch_settles_after_horizontal_stop` je pri 4,16×
vodoravnem in 1,7× kotnem odzivu ter 400 ms zamika ukaza zmanjšanje Kd XZ
z 0,34 na 0,04 zmanjšalo največjo napako zadnje sekunde z 52,7 na 8,1 mm
(zaključek 0/5 → 5/5). Pri 250 ms se je zmanjšala z 22,1 na 2,1 mm.
Pri 6× in 300 ms je prehodni vrh še 55,2 mm. Cena pri nominalni daljici
s PK je dvig RMSE s 4,32 na 5,84 mm. To so omejeni simulacijski preizkusi,
ne dokaz stabilnosti ali umeritev za let.


## Offline primerjava hitrosti obleta

Ponovitev 14. decembra uporablja 2 kroga polmera 1 m na višinah 0,6 in 1 m,
60 pogledov, 20 Hz, omejitev reference zasuka 5 °/s in rampo 1 s.
Položajna toleranca zajema je 20 mm, kotna 3°, časovno okno ±0,25 s.
Vsaka kombinacija 6 hitrosti in 4 scenarijev ima 3 ponovitve (semena 0–2).
Trajanje je trajanje reference brez dodatnih 4 s umirjanja, vzleta in
pristanka. Zajemi so geometrijsko sprejeti sintetični vzorci, ne dokaz
kakovosti slike ali rekonstrukcije.

Nominalni model (horizontalni/kotni faktor 1/1, zamik ukaza 100 ms,
simulacijski RC ±20):

| Hitrost [mm/s] | Čas [s] | RMSE [mm] | Vrh [mm] | Najmanj zajemov / 60 | RC na meji [%] |
|---:|---:|---:|---:|---:|---:|
| 24 | 540,28 | 8,54 | 13,32 | 60 | 0,00 |
| 30 | 432,42 | 10,76 | 17,45 | 60 | 0,00 |
| 36 | 360,52 | 13,02 | 21,30 | 60 | 0,59 |
| 48 | 270,64 | 273,67 | 341,66 | 2 | 98,68 |
| 60 | 216,71 | 565,12 | 716,01 | 1 | 99,67 |
| 90 | 149,44 | 875,05 | 1152,61 | 1 | 99,64 |

Pri 24, 30 in 36 mm/s so bili uspešni vsi trije zagoni, pri višjih
hitrostih nobeden. RMSE in delež RC na meji sta povprečji ponovitev,
vrh je največja vrednost. Že pri 36 mm/s vrh preseže 20 mm, čeprav
so vsi načrtovani pogledi sprejeti in končno umirjanje uspe.

Občutljivost pri izhodiščnih 24 mm/s:

| Scenarij | RMSE [mm] | Najmanj zajemov / 60 |
|---|---:|---:|
| Horizontalni/kotni faktor 0,5/0,7; 250 ms; RC ±20 | 284,08 | 2 |
| Faktor 4,16/1,7; 400 ms; RC ±20 | 37,15 | 3 |
| Faktor 1/1; 100 ms; RC ±10 | 272,16 | 2 |

Nobena preizkušena hitrost ni uspešna v vseh scenarijih. Faktor 4,16
je arhivska ocena občutljivosti, ne kalibracija. Preizkus kaže omejitev
nominalnega modela in nevarnost nasičenja, ne varnega delovnega območja
dejanskega drona. Ne zvišuj fizičnih omejitev na tej podlagi.
Ponovitev: `uv run --locked python -m scripts.simulation.evaluate_orbit_speed`.
Ponovitev je uporabila 72 zagonov `run_trial` iz zaklenjenega okolja projekta.


## Adaptivno napredovanje po trajektoriji

Eksperimentalni offline časovni faktor v `scripts/simulation/adaptive_progress.py`
upošteva položajno napako, kotno napako in filtrirano največjo absolutno
vrednost RC kanalov glede na mejo. Pri napaki 10–22 mm, zasuku 1–3°
ali izkoriščenosti RC 75–100 % se cilj faktorja linearno zmanjša.
Uporabi najmanjši faktor in omejitev [0, 1]. Časovna konstanta zmanjševanja
je 0,15 s, povečevanja 0,8 s; RC obremenitev se filtrira s 0,25 s.
Pri neveljavni ali ponovljeni pozi se faktor ponastavi na nič in
zahteva tri zaporedne sveže poze. Referenčni hitrosti se pomnožita
s faktorjem, čas reference napreduje za faktor krat korak.
PD-regulator in simulacijski model ostaneta enaka. Časovno okno
zajema je zdaj v času reference, zato upočasnitev ne izpusti pogledov
samo zaradi zamude v dejanskem času. Primerjava ni meritev kakovosti slike.

Pri 36 mm/s so bili 14. decembra izvedeni 3 adaptivni zagoni na scenarij
(12 skupaj), primerjani z 12 fiksnimi zagoni iz iste ponovitve.
Položajni RMSE in trajanje sta povprečji, število zajemov je minimum.

| Scenarij | RMSE fiksno → adaptivno [mm] | Zajemi fiksno → adaptivno | Trajanje adaptivno [s] | Uspeh adaptivno |
|---|---:|---:|---:|---:|
| Nominalni | 13,02 → 10,88 | 60 → 60 | 428,82 | 3/3 |
| Šibek odziv | 825,71 → 17,12 | 1 → 60 | 1291,38 | 3/3 |
| RC ±10 | 833,88 → 6,49 | 1 → 60 | 701,48 | 3/3 |
| 4,16× odziv, 400 ms | 55,85 → — | 2 → 39 | zadnji korak pri 1802,55 | 0/3 |

Fiksna referenca traja 360,52 s. Pri neuspešnih adaptivnih zagonih
ni celotnega RMSE. Uspeh 3/12 → 9/12 pomeni dosežen konec s
končnim umirjanjem in vsemi 60 geometrijskimi zajemi. Dolga trajanja
in neuspeh visoko ojačenega modela kažejo omejitev metode. Adaptivni
čas ne nadomesti identifikacije dinamike, ni dokaz stabilnosti in ne
dovoljuje podaljšanja fizičnega leta. Vsi testi ostajajo offline.
Ponovitev: `uv run --locked python -m scripts.evaluate_adaptive_orbit`.
Čas reference miruje že ob prvem izpadu. Petkratnik nominalnega
trajanja omejuje napredovanje. Dodatne 4 s so namenjene le umirjanju
po doseženem koncu poti.


## Offline identifikacija dinamike

`scripts/diagnostics/identify_dynamics.py` prilega model hitrosti K exp(-Ls)/(1+Ts)
na integrirani odziv položaja oziroma zasuka na izoliran RC impulz.
Uporabi mrežo L=0–0,5 s (25 ms) in T=0,05–1 s (50 ms) ter
linearno najmanjše kvadrate za začetni položaj, drift in ojačenja.
Intervali skoraj optimalnih rešitev (do 10 % večja kvadratna izguba)
so diagnostični, ne statistični intervali zaupanja. Opozorila označijo
majhen odziv, šibko določene parametre, neskladen drift in optimum na
robu mreže. Zamik vključuje učinke merilne in komunikacijske poti;
ne loči fizične zakasnitve drona od zakasnitve ure oziroma sprejema.
Predpostavljen je skupen T in L za vse tri translacijske komponente
posameznega izoliranega kanala. Asimetrija zaviranja in mrtvo območje
nista identificirana iz enega impulza.

Sintetični preizkus pri znanih L=0,2 s in T=0,3 s vrne obe vrednosti.
Za LR so predpisana ojačenja X/Y/Z (-2,000; 0,300; 5,000) mm/s/RC,
ocenjena (-1,995; 0,305; 4,992), RMSE 0,256 mm.
Za yaw je predpisano -0,600 in ocenjeno -0,602 °/s/RC.
To je preizkus algoritma na istem razredu modela, ne dokaz
primernosti modela za dron.

Iz priloženih zapisov 10. decembra: flight.csv 89 vrstic in 0 RC
klicev, flight_2.csv 101 in 0, flight_new/flight.csv 19 in 9.
Noben zapis nima popolne ločene časovne osi ukazov ter izoliranega
impulza z nevtralnima intervaloma; ocen ne izračunamo.
Fizični zajem namenskih zapisov še ni integriran, omejitve leta
ostanejo nespremenjene.

## Offline nadzor povezav

14. decembra 2026, Windows, simulirani UDP v pomnilniku, sintetične poze,
brez fizične opreme. Ponovitev iz korena projekta

```powershell
uv run --locked pytest -q -s tests/test_recovery_watchdog.py -k wall_clock
```

Dva zagona po 77 korakov pri cilju 20 Hz. `time.perf_counter()` meri
izvedbo `step()` brez čakanja na naslednji termin in brez priprave vhodov.
Razmiki med začetki korakov vključujejo razporejanje niti.

| Zagon | Razmik min / mediana / maks. (ms) | Korak mediana / p95 / maks. (ms) |
|---|---|---|
| 1 | 49,337 / 50,066 / 50,426 | 0,253 / 0,371 / 0,805 |
| 2 | 48,430 / 50,041 / 50,574 | 0,248 / 0,386 / 0,526 |

| Izpad | Do zaznave (ms), 1 / 2 | Od zaznave do dovoljenja zajema (ms), 1 / 2 |
|---|---|---|
| Blokiran RC in izguba NatNeta | 49,86 / 49,59 | 699,77 / 700,12 |
| Nespremenjen predpomnilnik telemetrije | 300,28 / 300,27 | 400,08 / 449,99 |
| Izgubljen odgovor na `battery?` | 549,84 / 549,74 | 400,20 / 400,01 |

Čas zaznave RC se začne ob vstopu v blokirani klic. Naslednji korak
zazna tudi nedosegljiv NatNet. Po petih dodatnih korakih test sprosti
klic in vrne novo sejo. Pri telemetriji merimo od prvega branja zadnjega
slovarja. Zgornja meja starosti vključuje že prejšnji interval, zato
je zaznava lahko prej kot 350 ms po tem branju. Pri izgubi odgovora
merimo od pošiljanja poizvedbe. Izpad tik po uspešnem preverjanju bi
dodal še čakanje do naslednje poizvedbe. Prvi korak po 500 ms zazna
prekoračitev. Dovoljenje zajema vključuje tri veljavne poze, ponovni
zagon regulatorja in še en zdrav korak. Dejanske slike se ne zajemajo.
Gre za opažene čase teh scenarijev brez jamstva na fizičnem sistemu.
