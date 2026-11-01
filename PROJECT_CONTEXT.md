# Stanje projekta za naslednji pogovor

Posodobljeno: 31. oktober 2026. To je trenutna obnova, ne dnevnik vseh sprememb.

## Namen in uporabnikove odločitve

Projekt predstavlja Seminar iz inteligentnega vodenja 2026/27:
Tello + OptiTrack -> zajem statičnega objekta -> COLMAP -> Gaussian splatting ->
metrična vizualna/trkovna geometrija in MJCF za MuJoCo.

Trenutna podpora:

- Skupne nastavitve so v korenskem config.yaml.
- Vsi primeri uporabljajo isti javni TelloDriver.
- Samodejni preklop Wi-Fi in vrnitev na prejšnje omrežje je zahtevan in potrjen.

## Kje je kaj

- README.md: namestitev, ukazi, javni API, konfiguracija in omejitve.
- config.yaml: drone host/min_baterry/camera_quality/photo_quality ter wifi.
  Trenutni SSID je uporabnik popravil na **TELLO-999B4A**; ne spreminjaj ga nazaj
  na starejši napačni TELLO-99B4A iz pogovora.
- src/drone_capture/: ponovno uporabna knjižnica; models.py hrani podatkovne
  modele, validation.py validacijo, config.py centralno varno branje YAML.
  hardware/tello.py je edini javni TelloDriver, hardware/_sdk.py in _photo.py
  sta notranja adapterja.
- capture/: skupne operacije fotografiranja in serij. storage/: CSV branje/zapis,
  normalizacija starih metapodatkov, odkrivanje posameznih sej in slike.
  analysis/: statistika, slikovni kazalniki, SIFT/RANSAC, transformacije in
  primerjalne slike. ui/: questionary, Rich, ROI in odpiranje izhodne mape.
- config.py: load_drone_config vrne argumente javnega gonilnika;
  load_capture_config loči način zajema od JPEG kakovosti. min_baterry v YAML je
  zgodovinsko ime, Python ga preslika v min_battery.
- hardware/wifi.py: Windows Native WLAN API prek ctypes; profile ali začasna
  povezava na odprto omrežje. Nobenih gesel ali shell ukazov za povezovanje.
- examples/drone/: hover, movement in video. examples/capturing/: status,
  originalne fotografije, serije in statistika. Nastavitve so na vrhu primerov.
- tests/: testi javnega API, obeh adapterjev in Wi-Fi; ne upravljajo pravega drona.
- scripts/analyze_baseline.py: analiza vseh 150 izvornih slik in COLMAP/CSV;
  izhod v tmp/review/baseline se lahko ponovno ustvari.
- docs/PREGLED_IZHODISCA.md: začetni tehnični pregled in vprašanja za mentorja.

- Seminar-IV2627-Simon.pdf: uradni obseg seminarja (2 strani).

- data/photos, data/camera: uporabnikovi domači zajemi; niso v Gitu. Ne briši jih.
- .venv/.uv-cache: pripravljeno okolje/cache, koristno brez interneta na Tello Wi-Fi.

Git je že pred našim delom kazal stare korenske datoteke kot izbrisane zaradi
uporabnikove premestitve v \_old. Izvirniki so ohranjeni. Ne razveljavi tega in
ne vključuj vsega premika v commit brez pregleda. .vscode je uporabnikova nastavitev.

## Arhitektura in pomembna omejitev

Primeri v examples/ so kratki zagonski vmesniki. Podatkovni modeli/validacija,
zapis datotek, strojni zajem, analitika in interaktivni UI so ločeni v ustrezne
podpakete. Analiza sprejema slikovne nize in vrača strukturirane modele; sama ne
bere CSV/slik, ne odpira GUI in ne izpisuje poročil. `storage.load_capture_session`
bere eno izbrano mapo, `iter_capture_images` slike preda analizi, zapis rezultatov
pa je ločena operacija v `storage.comparison`. Primer ponovne uporabe:

```python
from pathlib import Path
from drone_capture.storage import load_capture_session, iter_capture_images
from drone_capture.analysis.statistics import analyze_capture_session

session = load_capture_session(Path("data/photos/series_..."))
results = analyze_capture_session(iter_capture_images(session))
```

`capture.capture_series(drone, output_dir, mode=..., photo_quality=..., count=...,
interval_seconds=...)` je skupna serijska operacija; kliče jo tanek example.
Uvoz teh modulov ali konstrukcija `TelloDriver` ne odpreta omrežja.

Javni TelloDriver je sedaj fasada, ki povezavo odpre šele ob prvem klicu:
status/flight/pulse/land/camera -> DJITelloPy 2.5.0, take_photo/set_photo_quality ->
TelloPy 0.7.0. V isti seji protokola ne menjamo; prehod je izrecno blokiran. Razredov ne dedujemo,
ker imata knjižnici nezdružljivo vzpostavljanje povezave, telemetrijo in potrdila.
Uporabnik uporablja samo TelloDriver in isti slovar konfiguracije povsod.

Menjava na native fotografije med flight() ali camera() je BLOKIRANA. Trenutno
ni podprt hkraten let in polne fotografije v enem protokolu. To je ločena
razvojna naloga; združitev javnega razreda tega še ne rešuje. Stari mock test
prehoda status -> foto ni dokazoval strojne združljivosti. Pri diagnostiki native
handshake po SDK poskusih ni odgovarjal; po uporabnikovem ponovnem vklopu drona
je odgovoril in zajem je uspel. Zato za prehod med SDK in native primeri zahtevamo
novo sejo in ponovni vklop drona, ne tihega samodejnega preklopa.

Sdk adapter ohranja mejo baterije 50 %, RC ±20, impulz do 10 s in 20 Hz, land ob koncu,
napaki/Ctrl+C ali izgubljenem takeoff ACK. Zero RC ne zagotavlja mirovanja.
Ni OptiTrack geofence ali neodvisnega watchdog procesa. SDK ACK ni fizična
potrditev stika s tlemi. Nikoli samodejno emergency.

Photo adapter pošlje binarni ukaz 0x0030 in prejme celotni JPEG. Kakovost je ukaz
0x0037 / tip 0x68 / payload 1=High, 0=Low, preverjeno iz aTello/TelloLib izvorne kode.
Podpora se kaže v različnih kvantizacijskih tabelah prejetih JPEG-ov. Ni petih
JPEG profilov, ni pomanjševanja in ni ponovnega kodiranja. Ob timeoutu je povezava
neuporabna do ponovnega odprtja (pozni paketi ne smejo postati naslednji zajem).
Čas ukaz-do-prejema ni ekspozicijski timestamp.

Photo-only subclass TelloPy preskoči nepotrebno video nit, sprejemno nit ob
quit() join-a do 3 s in zapre socket. Uporablja notranje mangled worker hooks
pripete knjižnice; pri nadgradnji jih moraš ponovno preveriti.

Wi-Fi kontekst obda gonilnik: najprej zapre/pristane dron, šele nato obnovi Wi-Fi.
Obnovi tudi ob napaki/Ctrl+C. Če je že na Tellu, ničesar ne spreminja. Začenši
brez povezave na koncu odklopi Tello. Prisilno ubit proces ne more obnoviti Wi-Fi.
Ne zaganjaj več primerov hkrati.

## Kaj je fizično preverjeno

Prve preizkuse je izvedel uporabnik in posredoval izpise (31. 10. 2026).
Pri zadnji diagnostiki je agent izvedel native handshake in en zajem fotografije
na tleh; nobenega vzleta, premika ali emergency ukaza.

- Status: SDK command->ok, battery?, telemetrija. Prvotni timeout je bil zato,
  ker računalnik ni bil povezan na Tello Wi-Fi.
- Hover 2 s: takeoff->ok, RC=0 približno 2 s, land->ok, brez napake.
- Video: streamon/off->ok, 960x720, shranjenih 5 PNG; začetni 400x300 je placeholder.
- Firmware zavrne setresolution in setbitrate. camera_quality1..5 na tem dronu
  nima učinka; video nadaljuje z opozorilom in izvornimi nastavitvami.
- Originalne fotografije: 2592x1936 (~5 MP), dekodiranje preverjeno v PIL.
- photo_quality high/low: fizično potrjena različna JPEG kompresija. Pri zadnjem
  motivu 4 low:443538–449754B,1.12–1.20s; 4 high:948307–950089B,1.95–2.00s.
  Predhodni motiv: 5 high okoli 1.13 MB, mediana 2.219 s, eden 10.14 s; outlier ohrani,
  vzrok ni dokazan. Ne mešaj različnih motivov v trditev o kakovosti.
- Opozorilo payload too small:00 je dodaten kratek FILE_SIZE paket, omenjen v
  upstream kodi; pri preizkusih ni preprečil popolnega prenosa.
- Izhod Q je po popravku lifecycle čist. Wi-Fi avtomatika po uporabniku deluje.

Ne trdi, da so neničelni RC kanali, prekinitev med letom, samodejni protokolni
preklop ali skupni let+fotografiranje že fizično preverjeni.

## Janovo izhodišče in cilj seminarja

Paket vsebuje 150 slik 960x720, 150 metapodatkovnih vrstic in 386 kontrolnih zapisov, zaključen
oblet 360.255° / 19.428 s / R 0.5 m. Radialni RMS 15.369 mm, Y RMS 28.461 mm,
yaw RMS 11.528°. FAIL pomeni neizpolnjena Y/yaw merila; flight_result=COMPLETED.
Path error je praktično radialna napaka, ne časovna faza trajektorije.
Nazivna hitrost 8°/s se razlikuje od dejanskih približno 18.54°/s.

Motive meri pozo togega telesa v Y-up/XZ ravnini, ID 1, znana postavitev loopback/unicast.
Empirična preslikava XZ in negativni yaw odziv (-0.380°/s/RC) sta pomembna; ne
spreminjaj predznakov po občutku. Poza markerjev ni kalibrirana optična poza kamere.
Slike vsebujejo predvsem laboratorij/mizo/ozadje; objekt in višine moramo izbrati.

COLMAP model vsebuje 150 registriranih slik in 21599 točk. PLY je redki oblak brez
ploskev. Končni checkpoint, obdelane slike, mesh in MJCF niso priloženi.
Splatfacto 30000 iteracij je navedba stare dokumentacije, ne naš ponovni trening.
Izvirna imena slik se razlikujejo od frame\_... poti v transforms.json.
Merilo normalizacije Nerfstudio ni dokaz metrične velikosti.

Naknadni ZIP: 180 datotek je bajtno enakih \_old, README ima le drugačno oblikovanje
dveh tabel; CRC brez napak. Manjkajoča začetna navodila so kopirana v docs.
Omenjena 01_KAJ_JE_BILO_UREJENO.md v ZIP-u ni prisotna.

Naloga zahteva vsaj 3 osnovne in 3 izboljšane ponovitve na vsaj enem statičnem objektu,
več ustreznih višin, primerjavo časa/števila slik/registracije/videza/geometrije.
Na koncu Gaussian model, metrična mreža in ločeni konveksni trkovni deli za
MuJoCo, članek 4 strani, PPTX in video do 2 min. Podrobnosti v PDF in docs.

## Photo/video_frame serijski zajem (31. 10. 2026)

- `capture.mode` v `config.yaml` izbira `photo` ali `video_frame`; `count` in
  `interval_seconds` nastavljata dolžino in tempo serije. `photo_quality` ostaja
  neodvisna nastavitev JPEG kompresije (high/low); trenutna uporabnikova vrednost
  je low. `load_capture_config` ne dodaja argumentov javnemu gonilniku.
- `automate_capture.py` v vsakem zagonu uporablja samo en protokol prek istega
  javnega `TelloDriver`: photo uporablja native TelloPy, video_frame SDK video.
  Samodejnega preklopa ni. Pri menjavi načina zapri program, izklopi/vklopi Tello
  in nato zaženi drugi način. Uvoz in konstruktor gonilnika ne odpreta povezave.
- Photo shrani originalni JPEG 2592 × 1936 brez ponovnega kodiranja. Video_frame
  shrani RGB sličico kot PNG v izvorni ločljivosti (trenutno 960 × 720), brez
  pomanjševanja; pred zajemom počaka, da začetni 400 × 300 placeholder zamenja
  veljavna sličica. Sličica je lahko že v predpomnilniku, zato trajanje branja
  ni primerljivo s prenosom cele fotografije.
- Vsak zagon ustvari novo mapo seje in enotni `capture_metadata.csv` s stolpci
  `capture_mode`, `requested_photo_quality`, `filename`, `width`, `height`, `bytes`,
  `requested_at`, `capture_duration_seconds` in `duration_basis`. Za video je
  kakovost JPEG `not_applicable`. čas ni timestamp ekspozicije. Nedokončana seja
  ob napaki ohrani še shranjene datoteke in vrstice.
- `capture_statistics.py` uporablja `questionary.select` za izbiro ene mape,
  Rich za berljivo primerjalno tabelo, podpira enotni CSV in starejša foto CSV-ja.
  Sej ne združuje. Kontrast in Laplaceov odziv sta opisna kazalnika, ne merilo
  kakovosti rekonstrukcije.
- Wi-Fi avtomatika počaka na IPv4 pot do Tella in po zaprtju gonilnika obnovi
  prejšnje omrežje; to vedenje ohrani tudi nova serija. Serijski video zajem je uporabnik nato fizično preizkusil; podrobna primerjava
  spodaj beleži uspešen zajem in poškodovano prvo video sličico.

## Ogrevanje in pripravljenost video toka (1. 11. 2026)

`capture.warmup_seconds` (privzeto 2.0) doloca najmanjse ogrevanje,
`capture.readiness_timeout_seconds` (privzeto 20.0) pa skupno casovno omejitev
pripravljenosti. Po zagonu SDK toka mora reader najprej dati novo dekodirano
slicico veljavne velikosti, nato pa se mora po ogrevanju pojaviti se nova slicica.
Vsak shranjeni video posnetek mora biti nov objekt `frame` glede na prejsnjega.
DJITelloPy 2.5.0 v `BackgroundFrameRead` zamenja objekt numpy matrike pri vsaki
dekodirani slicici; zato spremljamo identiteto, ne vsebine. Pri staticnem prizoru
so piksli lahko enaki, vendar je dekodirani objekt nov. Timeout zapre camera
context, ustavi reader in video tok; ze shranjeni posnetki ostanejo.

To je preverjanje napredka dekoderja, ne preverjanje pravilnosti slike. Ce dekoder
vrne novo matriko s sivimi ali blokovnimi piksli, je ne zaznamo samodejno; ogrevanje
zmanjsa tveganje zacetnih napak, ne zagotavlja neoskodovanih slicic. Ohranjamo
izvorno locljivost in ne dodajamo ostrenja ali spreminjanja kakovosti. Izpis primera
loceno prikaze trajanje ogrevanja in zajema serije. Obstojeca CSV shema za trajanje
posamezne slicice ostane zdruzljiva.

Pred spremembo je bila pregledana uporabnikova serija
`series_20261101_151932_463919_video_frame`: vseh 10 vrstic navaja 960x720; prva
je trajala 0.063 s, ostalih 9 ima v CSV 0.000 s. Prva dva PNG vizualno ne kazeta
opisanega sivega/blokovnega artefakta, vendar podatki ne potrjujejo, da so bili
posneti iz razlicnih dekodiranih slicic. V tej predhodni strojni primerjavi je bil
photo low 2592x1936, mediana 613939 B / 1.875 s; video mediana 471692 B, poravnava
138/164 znacilnic. Firmware je zavrnil setbitrate, zato camera_quality=1 ni bil
uporabljen. Uporabnik je nato izvedel strojni preizkus novega vedenja; rezultat je spodaj.

Rocni preizkus: v `config.yaml` izberi `video_frame`, nastavi 10 slik, 2 s
ogrevanja in timeout 20 s; povezi dron in zazeni
`uv run --locked python examples/capturing/automate_capture.py`. Preveri izpis, CSV
in zacetne PNG-je. Uporabnik je ta preizkus že izvedel; pytest testi so
simulirani in ne povezujejo drona ali Wi-Fi.

## Preverjanje in nadaljnje delo

Ciljni pytest nove video pripravljenosti: `uv run --locked pytest -p no:cacheprovider -q tests/test_capture_series.py tests/test_config.py` - 17 testov in 10 podtestov prestane. Vsi so simulirani; video potek in ogrevanje je uporabnik nato preveril na dronu (spodaj).

Obstoječa foto serija `series_20261031_193630` (10 high + 10 low) in njene slike/analize so ohranjene. V tisti ločeni seriji je bila mediana high 1,058,254.5 B / 2.1095 s in low 496,532 B / 1.2735 s; low je imel približno 53 % manj bajtov in 40 % krajši prenos. Vidne razlike na statičnem detajlu so bile zmerne; gibanje osebe preprečuje pixelwise ground truth. To ni meritev video_frame in ni dokaz kakovosti rekonstrukcije. Naslednja fizična primerjava je isti statični motiv v načinu photo z low JPEG in ločeni seji video_frame. Med načinoma je potreben ponovni vklop drona; statistika analizira izbrano sejo in ne združuje map.

AGENTS.md naj ostane kratek. README opisuje trenutno uporabo, ta dokument pa trenutno stanje in dokaze; zastarele trditve zamenjaj, ne dodajaj protislovnih dopolnil.


## Primerjava fotografij in video sličic: potrjene ugotovitve

Primerjana sta seta `series_20261031_200420_917483_photo` in
`series_20261031_200105_420050_video_frame`, vsak po 10 slik. Uporabnik potrjuje,
da med zajemoma drona ni premikal. Fotografije so JPEG low 2592 × 1936,
video sličice PNG 960 × 720. Mediana velikosti: 509675 B proti 520809 B; čas v CSV:
1.281 s za zahtevo/prenos fotografije proti 0 s za branje video predpomnilnika.
To nista primerljivi meritvi latence in nobena ni čas ekspozicije.

Vseh 20 datotek se dekodira. Prva video sličica ima spodaj sivino/bloke in je
vidno poškodovana; primerjava uporablja šesto sličico vsakega seta. Video ima
kljub isti postavitvi ožji efektivni izrez. Skupno območje je bilo poravnano s
homografijo: 152 od 171 ujemanj SIFT je skladnih. Poravnava globinske scene je
približek, zato jo je treba preveriti na predmetu, ne samo zaupati številu ujemanj.

Fotografija ohrani več teksture prta in čistejše robove. Video izgubi drobne
podrobnosti in vsebuje blokovne/barvne artefakte. Oba prikazana izreza uporabljata
Lanczos interpolacijo brez ostrenja. To podpira primerjavo strategij photo/JPEG low
(kakovostni zajem) in video_frame (hitri zajem). Ni še dokaz izmerjene kakovosti
rekonstrukcije. PNG velikost ni neposredno primerljiva z JPEG velikostjo.

Ročna analiza je v `data/analysis/photo_vs_video_20261031_2004/` (slike in JSON).
Ogrevanje videotoka je dodano; samodejno zaznavanje poskodovanih zacetnih slicic ostaja prihodnja naloga.


## Lokalna analiza brez pogovora ali API stroškov

Interaktivni vmesnik je `examples/capturing/compare_captures.py`:
`uv run examples/capturing/compare_captures.py`. Zagonska skripta zdaj samo
pokliče `drone_capture.ui.run_comparison`; CSV normalizacija, nalaganje sej,
statistika, SIFT/RANSAC, transformacije in izgradnja slik so v `storage/` in
`analysis/`, zapis rezultatov pa v `storage.comparison`. Za neinteraktivno rabo
so ti postopki na voljo kot funkcije, ki sprejemajo poti oziroma slikovne nize in
vrnejo strukturirane podatke.

S questionary izberi mapi A/B (priporočeno photo/video_frame), nato predstavnika
obeh sej. Privzeto je sredinski posnetek, za 10 slik torej #6. Izogni se poškodovanim
sličicam. Nato lahko z miško izbereš območje detajla na B; ENTER potrdi, Esc
uporabi sredinski izrez. Če izbire ne želiš, se uporabi sredinska tretjina slike.
Skripta nikoli ne povezuje Wi-Fi in ne upravlja drona; uporablja samo lokalne datoteke.

Nova mapa `data/analysis/comparison_<čas>/` vsebuje:
- overview.png: oba izbrana posnetka pri isti prikazni širini, brez poravnave;
- all_images.jpg: do 20 sličic vsake seje za pregled artefaktov;
- aligned_view.png: A poravnan v kader B in označen detajl;
- detail.png: isto skupno območje pri enaki prikazni velikosti, Lanczos brez ostrenja;
- summary.json: meritve vseh posnetkov sej, izbran par, transformacija, ROI in opozorila;
- README.md: razlaga datotek in omejitev primerjave.

Pri premajhnem številu značilnic ali izrezu zunaj skupnega vidnega območja
poravnave ne prikazuje kot uspešne: v JSON zapiše alignment_error in ohrani
pregledne slike. Poškodovanih video sličic ne zaznava samodejno. Ne računa
zavajajočega SSIM ali avtomatske ocene kakovosti brez ustrezne reference.
Originali ostanejo nespremenjeni. Tabela povzema vse datoteke, detajl samo izbrani par.

Ciljno preverjeno na zgornjih dveh setih in ROI prta (370,390,180,140 v B):
poravnava 152/171, vseh 6 izhodnih datotek ustvarjenih, meritve ustrezajo CSV.
Celotna zbirka testov in strojni preizkusi za to skripto niso bili zagnani.


## Strojni preizkus po ogrevanju in nadaljnja implementacija (1. 11. 2026)

Pregledana analiza `data/analysis/comparison_20261101_153538_679891/`:
photo `series_20261101_153428_563146_photo` in video
`series_20261101_153242_232050_video_frame`, po 10 posnetkov. Uporabnikov izpis
potrjuje ogrevanje 2.05 s, video serijo 9.66 s in obnovitev Wi-Fi pri obeh načinih.
JPEG low: mediana 723750 B / 2.047 s; video PNG 503243.5 B, branje predpomnilnika
0 s (ni zakasnitev prenosa/ekspozicije). Poravnava 159/176 skladnih značilnic.
Vizualno pregledana all_images.jpg in detail.png: JPEG ohranja več teksture sadja
in prta. Začetnega sivega pasu ni videti, vendar imajo tudi poznejše video sličice
blokovne/pikaste artefakte na prtu. Ogrevanje ne zagotavlja pravilne slike;
natančnega vzroka artefaktov iz slik ne moremo določiti. To ni test rekonstrukcije.

Nova implementacija: `capture_series` interpretira interval_seconds kot najmanjši
razmik začetkov zahtev, brez dodatnega premora po počasnem prenosu in brez
nadomeščanja zamud. CSV shema ostane enaka; čas serije je v CaptureResult tudi za
photo. `stop_event` omogoča ustavitev med zahtevami, trenutno fotografijo dokonča.
`capture.BackgroundCapture` je ponovno uporabna, eksplicitno zagnana delovna nit:
start/context, done, stop, wait. Konstruktor je brez stranskih učinkov; napake
se prenesejo v wait/izhod, izhod počaka na delovno nit pred cleanupom drona/Wi-Fi.
Primer automate_capture jo uporablja za oba načina. Privzeto je zapis inline; dodatni write_mode background prekriva zapis
z naslednjim zajemom. Foto zahteve ostanejo serijske. Ne kliči drugih
metod istega gonilnika sočasno. Native vodenje med fotografiranjem še ni razvito;
obstoječa prepoved mešanja protokolov ostaja.

Preverjanje nove implementacije: 13 ciljnih simuliranih pytest testov v
`tests/test_background_capture.py` in `tests/test_capture_series.py` prestane.
Preverjeni razmiki ob hitrem/počasnem prenosu, neblokirajoči začetek, ustavitev po
aktivnem prenosu, ohranitev datoteke in prenos napake. Brez povezovanja ali letenja.
Uporabnik je nato potrdil uspešen zajem v ozadju na dronu:
`series_20261101_153955_665350_photo`, 10 slik, izpis časa serije 24.12 s,
Wi-Fi obnovljen. Primerjava CSV s prejšnjo foto serijo 153428:
mediana razmika zahtev 3.045 -> 2.360 s; mediana trajanja JPEG 2.047 -> 2.3515 s;
mediana bajtov 723750 -> 890426. Čas od prve zahteve do ocenjenega zaključka
zadnje 29.798 -> 24.127 s (približno 19 % krajše). Novi JPEG so večji in počasnejši,
zato to ni nadzorovana primerjava prenosa; CSV pa potrjuje odstranitev dodatne
sekunde premora. Uspešna serija ne potrjuje še strojnega obnašanja ob Ctrl+C ali
napaki prenosa, niti sočasnega vodenja. Naslednji korak: razvoj native vodenja in
laboratorijski preizkus ostrine med počasnim gibanjem; brez avtomatskega vzleta doma.


## Merjenje hitrosti JPEG (1. 11. 2026)

`examples/test_speed/photo_speed.py` je en sam zagonski program, reusable logika
v `capture/speed.py:run_photo_speed_test`. En native protokol in Wi-Fi kontekst,
brez letenja ali SDK ukazov. Privzeto randomizirana matrika low/high × interval
0/1 s × write_mode inline/background × 2 ponovitvi × 3 merjene fotografije;
ogrevalna fotografija pred vsakim blokom pomeni skupaj 64 JPEG. Konstante v
primeru, uporabnikove nastavitve se ne prepišejo. Rezultati data/speed_tests/:
meritve CSV sproti, načrt, bloki in povzetek JSON, recommended.yaml po kakovostih.
Priporočilo uporablja mediano časa/sliko po blokih z vključenim zapisom/dekodiranjem;
razpon blokov pokaže nihanje, ni dokaz statistično pomembne razlike ali ostrine.
Wi-Fi pogoje primerja uporabnik z novo postavitvijo in ponovitvijo celotne matrike.

Photo ima dodatna privzeto opcijska merilna polja. PhotoBackend pasivno opazuje
recv_file_data: čas prvega/zadnjega fragmenta, število podatkovnih fragmentov in
ponovljene identifikatorje file/chunk/fragment. Originalno sestavljanje/ACK ostane
nedotaknjeno. Ni meritve celotne izgube paketov ali časa ekspozicije. Adapter
beleži tudi čas pregleda JPEG. Test shranjuje izvorne bajte, polno dekodira JPEG
in beleži povprečje kvantizacijskih tabel; nastavitev kakovosti ni potrjena z ACK.

capture.write_mode (privzeto inline, dodan v config.yaml brez spremembe drugih
vrednosti) je podprt v capture_series/automate_capture. background uporablja eno
zapisovalno nit, eno čakajoče zapisovanje in prekrivanje z naslednjo foto zahtevo.
Ne poveča števila sočasnih foto zahtev. Cleanup počaka na zapise in posreduje
napake. Hitrost diska je write/close brez fsync, vključuje lahko OS predpomnilnik.

29 ciljnih pytest testov + 14 podtestov prestane (speed, config, capture_series,
tello_photo, photo_connection). Vsi simulirani, brez Wi-Fi/drona. Timeout test
potrjuje zapis predhodne čakajoče meritve in ustavitev brez ponovitve. Strojni
merilni preizkus in uporabnost novih priporočil še nista preverjena. Pri napaki
matrike ni priporočila; delni CSV/slike/končani bloki ostanejo.


## Prvi strojni speed test: delni rezultat (1. 11. 2026)

`data/speed_tests/photo_20261101_154927_924434`: 8/16 celih blokov, v devetem
1 uspesna merjena fotografija in nato timeout; skupaj 25 merjenih JPEG v CSV.
Test je pravilno ustavil nove zahteve in obnovil Ropic; priporocila ni ustvaril.
Low: mediana zahteva 1.9455 s, prvi podatek 1.047 s, podatkovni prenos 0.891 s,
642722.5 B, 0 podvojenih fragmentov (razpon 0-60). High: 2.906 s, prvi podatek
1.141 s, podatkovni prenos 1.750 s, 1273292 B, mediana 6 duplikatov (0-52).
Low/high kvantizacija dosledno 14.421875/4.9140625: nastavitev je imela ucinek.
Disk write/close mediana 0 s, max 0.016 s; nicla je pod locljivostjo uporabljenega
casovnika/OS, ne dokaz brezplacnega zapisa. Low inline bloka pri intervalu 0/1 s:
1.969/1.974 s na sliko. Interval pod trajanjem prenosa ne omejuje hitrosti.
Background ni pokazal jasnega prihranka; low background ima pocasni osamelec.
High ima en prenos 5.641 s. Tezave se pojavljajo tudi pri inline; timeout v
background sam po sebi ne dokazuje vzroka. Razlog timeouta ostaja neznan; aktivni
neuspesni prenos nima shranjenih diagnostik in delna matrika ne doloci zmagovalca.
Prakticna zacasna izbira: JPEG low, write_mode inline, interval 1 s (ali 0 za
najhitrejse zaporedne zahteve; tukaj ni pomembne razlike). Uporabniske konfiguracije
nismo samodejno spremenili. Za naslednjo izboljsavo najprej shraniti diagnostiko
neuspesnega prenosa, ne zmanjsevati timeouta ali slepo ponavljati zahteve.
