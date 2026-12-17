# Trenutno stanje projekta

Posodobljeno 15. decembra 2026. Kratek vstopni dokument za nadaljevanje dela.
Navodila uporabe so v [README](README.md), pravila dela v [AGENTS](AGENTS.md).


**[Laboratorijski zapis 15. 12. 2026](docs/context/LAB_2026-12-15.md)** opisuje trk in en zaključen poskus PD od štirih. [Eksperimentalna vrnitev nad vzletišče](docs/HORIZONTAL_HOLD_TEST.md) je preverjena samo s simuliranim SDK. Pred nadaljnjim letom so odprti pregled drona, neodvisno zavarovanje prostora, odziv LR/FB v obeh smereh, zaviranje, varen pristanek in ločena odobritev. Oblet ostaja odložen.

**[Pregled poskusov 17. 12. 2026](docs/context/LAB_2026-12-17.md):** dron je pred ACK za vzlet že 1,7 s oziroma 3,7 s lebdel na višini brez vodenja in odplaval 8–9 cm/s. RC ±4 po edini izmerjeni oceni odziva FB ne premaga tega drifta. Predznaki in transformacija so pravilni. LAND se zdaj zahteva, ko izmerjena hitrost v 2,5 s doseže mejo, tudi že med vzletom. To je preverjeno samo offline.

**[Prvi oblet](FIRST_ORBIT.md):** `physical_orbit fly` nadzira vzlet s projekcijo
dotika, prevzame izmerjeno pozo in hitrost, počaka na umiritev (PID, RC ±20,
izmerjeni odziv FB za obe osi) in izvede en krog. Preverjeno samo offline na
modelu odziva; fizični let ostaja odprt.

## Cilj in trenutna faza

Tello + OptiTrack → zajem statičnega objekta → COLMAP/Gaussian splatting →
metrična vizualna in trkovna geometrija za MuJoCo.

Pripravljena je modularna knjižnica za krmiljenje, zajem in offline analizo.
Pasivni sprejem poz iz OptiTracka je laboratorijsko preverjen. COLMAP je iz domačega
ročnega zajema zgradil redki model prizora. Lastni samodejni oblet s Tellom in
rekonstrukcija objekta iz tega obleta ostajata odprta.

Prednost ima prvi uporaben posnetek v zavarovanem laboratoriju.
[Nadzorovani oblet SDK](docs/UPORABA.md#nadzorovani-fizični-oblet) je
v [fizičnem poskusu](docs/context/MERITVE.md#fizični-poskus-15-decembra-2026)
shranil 493 sličic. Pred začetkom kroga je zamudil termin RC. Operater je
potrdil pristanek. Natančnejši časovnik je preverjen samo s simuliranim SDK.
Preveri prostor in smeri. Brez lokalne preslikave oblet uporabi Janov
model kot oceno. Pri manjši zalogi baterije se čas poskusa skrajša.
Shrani tudi prekinjene poskuse. Napake sledenja in kakovost slik oceni po letu.

## Kaj deluje in kaj ostaja odprto

- SDK status, kratek hover in video ter native originalni JPEG so strojno preizkušeni.
- JPEG low/high:2592×1936; video_frame:960×720. JPEG vizualno ohrani več podrobnosti.
  Firmware zavrača video bitrate/resolution nastavitve. Branje video cachea ni
  primerljivo s celotnim časom zahteve JPEG.
- Zajem/meritve/CSV, primerjava slik, skupni YAML, logging in samodejni Wi-Fi so pripravljeni.
- OptiTrack je v laboratoriju sprejel veljavno pozo TELLO_RB (ID 15).
  Zapis je v 18,094 s zbral 2172 meritev. Os +Y kaže navzgor. Podrobnosti in
  odprta vprašanja o vodoravnih smereh so v [meritvah](docs/context/MERITVE.md).
- `OptiTrackDriver.reconnect()` ponovno odpre pasivni sprejem NatNet. Offline
  primer `examples.drone.simulate_optitrack_hold` preverja držanje točke pri 20 Hz
  ter nadaljevanje proti istemu cilju po kratkem izpadu sledenja z umetnimi pozami.
- Native foto timeout se pojavlja tudi med letom, kljub odgovoru na ukaz in živi
  telemetriji. Premor0.5s ni rešitev; vzrok ostaja neznan.
- Ločena laboratorijska pristanka sta uspela. Foto let183705 je zajel9/15 slik,
  nato timeout; njegov dnevnik ne vsebuje konca pristanka. Let ostaja eksperimentalen.
- V treh [poskusih 10. decembra](docs/context/MERITVE.md#sledenje-10-decembra-2026)
  dron ni dosegel cilja +10 cm znotraj 2 cm. Popravljen SDK preizkus uporablja
  neprekinjeno povratno zanko. Časovno sledenje poti s predkrmiljenjem je
  preverjeno samo v simulaciji. Pred letom preveri kalibracijo in pristajanje.
- [Celoten offline oblet](docs/UPORABA.md#celoten-oblet-brez-strojne-opreme)
  prek `scripts.simulation.acquire_orbit` povezuje dinamiko, watchdog, regulacijo,
  sintetični video, analizo in rekonstrukcijo. [Meritve](docs/context/MERITVE.md#celoten-simuliran-oblet)
  zajemajo oba načina napredovanja. To ostaja ločen sintetični preizkus.
- `capture/video_sync.py` omogoča pasivno branje sličic in offline interpolacijo
  poz, tudi pri ponovljenih lokalnih časih prejema. Zakasnitev kamere in
  ekstrinzična kalibracija še nista izmerjeni. Ločena konteksta SDK ostajata
  izključujoča. `video_flight()` združuje video in povratno zanko.
  `scripts.flight.physical_orbit` uporabi časovno referenco in beleži neprekinjeno.
  Po fizični potrditvi pristanka izbere poglede in poskusi redko rekonstrukcijo.
- Offline primerjava 72 obletov pokaže, da nominalni model pri 36 mm/s
  še sprejme 60/60 pogledov, pri 48 mm/s pa le 2/60. Nobena hitrost ni
  robustna v vseh štirih scenarijih. Fizične meje ostajajo nespremenjene.
- Offline adaptivna referenca pri 36 mm/s izboljša uspeh s 3/12 na 9/12,
  vendar visoko ojačeni model z zakasnitvijo ne zaključi poti. Praktična
  optimizacija zahteva identifikacijo dinamike; fizični let ostaja odprt.
- Offline `scripts.diagnostics.identify_dynamics` oceni odziv na izoliran RC impulz
  iz ločenih časovno usklajenih dnevnikov. Sintetični preizkus je uspešen;
  decembrski zapisi ne zadoščajo. Pasivni snemalnik in časovni callback SDK
  sta povezana z identifikacijo. Laboratorijski meni zbira ločene impulze
  LR/FB s fizično potrditvijo pristanka in po preverjanju ponovitev shrani
  preslikavo za preizkus +10 cm. SDK ročni EMERGENCY in zadržanje povezave
  ob nepotrjenem pristanku sta preizkušena v simulaciji. Fizična validacija
  nove vstopne točke in kalibracija ostajata odprti.
- Offline nadzor povezav `scripts.simulation.recovery_watchdog` pri 20 Hz poveže
  regulator in avtomat obnove s simuliranim UDP. Med izpadom zamrzne
  pot in zajem. Veljajo največ 5 s, trije poskusi SDK in prvotni rok leta.
  [Meritve](docs/context/MERITVE.md#offline-nadzor-povezav) vključujejo
  blokiran klic in sočasni izpad NatNeta. Fizična samodejna obnova ostaja
  izključena. `TelloDriver.reconnect` ostaja ročna sinhrona operacija.
- Na Janovem arhivskem obletu je hibridni izbor z oknom ±2° registriral vseh
  30 slik in glede na izbor po sredini zvišal mediano ostrine za 13 %.
  Razlika v številu 3D-točk v izrezu se je med zagonoma obrnila.
  [Primerjava](docs/LABORATORIJSKI_NACRT_2026-12-03.md#hibridni-izbor-po-kotu-in-ostrini)
- Offline predvajanje Janovih poz beleži odločitve o upočasnitvi in zajemu.
  Ob umetnih izpadih blokira zajem in nadaljuje po treh svežih pozah.
  [Predvajanje](docs/LABORATORIJSKI_NACRT_2026-12-03.md#offline-predvajanje-pravil-prilagodljivega-obleta)
- [Enoten offline workflow](docs/UPORABA.md#enoten-offline-workflow-fizičnega-zajema) je dostopen tudi iz menija Analiza. Poveže fizični zapis z izborom slik, ponovno uporabo COLMAP in nadaljevanjem obdelave; primerjava workflowov izvozi skupen CSV/JSON. Učenje in gosta rekonstrukcija še nista izvedena na realnem objektu.
- [Offline rekonstrukcija](docs/UPORABA.md#offline-rekonstrukcija) povezuje
  COLMAP, Nerfstudio, poravnavo Sim(3) in izvoz za MuJoCo. Na Janovih slikah
  sta preverjena redki model in priprava podatkov. Metrična poravnava in
  trki so preverjeni sintetično. Učenje in gost model objekta ostajata odprta.
  [Podatki in test](docs/LABORATORIJSKI_NACRT_2026-12-03.md#priprava-podatkov-za-splatfacto-in-preizkus-mujoco)

- Horizontalno držanje 17. 12. ni uspelo zaradi lastnega drifta Tella (8-9 cm/s)
  in premajhne avtoritete: LR −4 v session_8 ni imel merljivega odziva
  (največ 34 % FB modela), cap ±4 in PD ne moreta zadržati takšnega drifta.
  Zamik ACK vzleta je faza vzleta v firmware. Ojačenj in limitov ne višaj
  pred identifikacijo LR/FB v obeh smereh.
  [Dinamika](docs/context/DYNAMICS_2026-12-17.md)

## Preberi samo dokument za trenutno nalogo

| Naloga | Dokument |
|---|---|
| API, moduli, protokoli, CSV in pomen nastavitev | [Arhitektura](docs/context/ARHITEKTURA.md) |
| Spremembe leta, pristanka, watchdoga ali cleanupa | **[Varnost letenja in incident](docs/context/VARNOST_LETENJA.md)** |
| Dinamika Tella, odziv RC, zamik ACK vzleta, pot LAND | [Dinamika 17. 12.](docs/context/DYNAMICS_2026-12-17.md) |
| Dokazi kakovosti, hitrosti, timeoutov in poti sej | [Meritve](docs/context/MERITVE.md) |
| Janova rešitev, koordinatni sistem in vprašanja mentorju | [Pregled izhodišča](docs/PREGLED_IZHODISCA.md) |
| Domači poskusi, naslednji koraki in dvourni obisk | [Laboratorijski načrt](docs/LABORATORIJSKI_NACRT_2026-12-03.md) |
| Izvorna navodila paketa | [Začni tukaj](docs/00_ZACNI_TUKAJ_NEJC.md) |

## Naslednji koraki

Simulirani zajem po koncu seje samodejno izvozi interaktivni 3D graf iz
`flight.csv`. [Uporaba analize](docs/UPORABA.md#primerjava-obletov)

1. V laboratoriju preveriti TELLO_RB pri dveh zasukih, preslikavo LR/FB, UD in
   yaw, meje prostora, odmik od predmeta, lebdenje, ročno prekinitev in pristanek.
2. S preverjeno postavitvijo posneti en krog. Analizirati tudi delni zajem.
   Izmeriti časovni zamik videa in odmik kamere za metrično poravnavo.
3. Ločeno primerjati JPEG z video sličicami na podobni poti in osnovni krog z
   izboljšano potjo pri istem načinu zajema. Pred ponovitvijo foto leta preveriti
   dopolnjeno beleženje pristanka po foto napaki.

Seminar zahteva vsaj tri osnovne in tri izboljšane ponovitve na statičnem objektu,
primerjavo sledenja, časa, slik in rekonstrukcije, model Gaussian splatting,
metrični paket MuJoCo, štiristranski članek, PPTX in video do dveh minut.
Janov baseline:150 slik, zaključen oblet19.428s; FAIL je ocena Y/yaw meril,
ne nedokončan let. Končni naučeni checkpoint in uporabna mreža nista priložena.

## Stalne omejitve

Javni API je hardware/tello.py:TelloDriver; en protokol na sejo, po menjavi ponovni
vklop drona. Config vrednosti so uporabnikove (SSID iz YAML, ključ min_baterry).
Pred posegi v let preberi varnostni dokument; ACK ni dokaz fizičnega pristanka.
Testi pytest so simulirani, razen izrecno opisanih strojnih dokazov.
Ohrani _old/, data/, izvorne dokumente, .venv/.uv-cache in uporabnikove premike.

Ta dokument naj ostane kratek. Vsebinske ugotovitve popravljaj v ustreznem
podrobnem dokumentu; ne pripenjaj kronoloških dnevnikov in zastarelih števil testov.
