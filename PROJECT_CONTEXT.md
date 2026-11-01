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

Menjava protokola med SDK `flight()`/`camera()` in native fotografijami je BLOKIRANA.
Po nadzorovani laboratorijski seji `native_landing_20261101_182222_459968` je
`photo_hover()` ponovno omogočen kot eksperimentalni native primer z izrecno
potrditvijo operaterja, svežo telemetrijo, baterijsko mejo, watchdogom in
pristajalnim/operaterskim potrditvenim postopkom. Sama foto operacija še ni
strojno preizkušena; uporabljaj jo samo v zavarovanem laboratoriju. En uspešen
pristajalni potek ne potrjuje obnašanja ob vseh napakah ali izgubi zveze.
Protokol ostaja en sam na sejo; za preklop zahtevamo novo sejo in ponovni vklop.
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

Wi-Fi kontekst obda gonilnik: po potrjenem cleanupu obnovi Wi-Fi. Ob
nepotrjenem native pristanku ohrani povezavo in ne zapre WLAN ročaja; operater
mora fizično preveriti dron in znotraj kontekstov poklicati
`confirm_native_landed()`. Če je že na Tellu, ničesar ne spreminja. Prisilno ubit
proces ne more obnoviti Wi-Fi. Ne zaganjaj več primerov hkrati.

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

## Incident native photo_hover (1. 11. 2026)

Uporabnik je prijavil, da je Tello po vzletu ostal v zraku, ker je test po
fotografiranju javil `Mapa rezultatov ni prazna`; program je nato obnovil prejšnji
Wi-Fi, čeprav pristanek ni bil potrjen. Uporabnik je dron fizično spravil na tla.

Dokazi v `data/speed_tests/photo_hover_20261101_174906_675682`:

- `preflight.json` je bil shranjen neposredno v korensko mapo, ki je hkrati bila
  določena kot izhod foto testa. Nato je `run_photo_reliability_test()` poklical
  `ensure_empty_output_dir()`; zato je `FileExistsError` nastal šele po vzletu.
  To je potrjen programski vzrok.
- `failure.json` ima `land_send_result: true`, tri telemetrijske vzorce po ukazu,
  zadnji svež vzorec pa `height=9`, `em_sky=1`, `em_ground=0`, `fly_mode=11`.
  Pristanek ni bil potrjen; podatki ob zadnjem vzorcu so še kazali stanje v zraku.
- V failure reportu ni seznama odhodnih ukazov ali njihovih zaporedij. Zato se
  dejansko število/vrstni red UDP pošiljk za to sejo iz dnevnikov ne da dokazati.
  Programska pot po napaki je šla enkrat skozi `flight()` `finally` v `land()`;
  watchdog je imel svežo telemetrijo, baterijo 82 % in ni dosegel časovne meje,
  zato dodatni watchdog klic pristanka iz tega reporta ni razviden.
- TelloPy 0.7.0 `land()` pošlje `LAND_CMD (0x0055, type 0x68, payload 00)` z
  zaporedno številko. `send_packet()` vrne lokalni rezultat `socket.sendto`, ne
  potrditve fizičnega pristanka. Generični ACK se lahko korelira po ukazu/seq,
  vendar za pristajalni uspeh nima v kodi potrjenega semantičnega statusa.
- Med `STATE_CONNECTED` sprejemna nit pred vsakim `recvfrom()` pošlje
  `STICK_CMD (0x0050, type 0x60)`. Vrednosti palic so bile privzeto nevtralne,
  vendar jih report ne beleži, zato med land ukazom in zadnjim paketom ni mogoče
  dokazati dejanskega vrstnega reda ali vpliva. To ostaja tveganje/hipoteza, ne
  ugotovljen vzrok incidenta.
- Povezava se je zaprla, ker je `_PhotoDriver.hover_for_photos()` v `finally`
  zavrgel guard, `TelloDriver.photo_hover()` počistil `_active_operation`, nato
  pa je `TelloDriver.__exit__()` poklical adapter `close()/quit()`. Zunanji
  `drone_wifi()` vedno obnovi prejšnji profil v `finally`. To je potrjen cleanup
  vzrok.

Popravki in varovala:

- Po incidentu sta bila `photo_hover.py` in javni `TelloDriver.photo_hover()`
  blokirana. Blokada je odstranjena po pregledu nadzorovane laboratorijske seje
  `native_landing_20261101_182222_459968`; foto let ostaja eksperimentalen in
  zahteva obstoječe varovalke ter izrecen vnos `VZLET`.
- `prepare_photo_hover_output()` ustvari neprekrivajoče se `preflight/` in
  `capture/` podmape ter preizkusi zapisljivost; obstoječih rezultatov ne briše.
  Izhodni preflight mora nastati pred morebitnim letalnim ukazom.
- Foto backend pasivno beleži dejanske `TAKEOFF_CMD`, `LAND_CMD` in `STICK_CMD`
  pakete, zaporedne številke, payload, čas in `send_result`; nadzira iste bajte
  pred nespremenjenim TelloPy pošiljanjem. Odgovor beleži kot povezan samo ob
  ujemanju command ID + sequence ID; parser sprejem je generični ACK, ne dokaz
  uspešnega pristanka. Lažni transport testira obliko paketa in korelacijo ACK.
- Ob nepotrjenem pristanku se sprejemna nit/adapter ohranita, `TelloDriver` zavrne
  eksplicitni close, Wi-Fi kontekst pa preskoči obnovo in zaprtje WLAN ročaja.
  Operater po fizičnem pregledu znotraj obeh zunanjih kontekstov pokliče
  `drone.confirm_native_landed()`; to je dovoljenje za cleanup, ne senzorska
  potrditev. Klic ne pošlje novega land ukaza. Brez fizične potrditve mora klicatelj
  ostati živ in povezavo ohraniti; prisilna ustavitev procesa bo socket zaprla.
- Primarna napaka ostane primarna; pristajalna napaka je ločeno pripeta. Če je
  `failure.json` že shranjen, se pristajalna diagnostika dopiše po najboljših močeh;
  napaka zapisovanja JSON ne zamenja izvirne napake.

TelloPyjev heartbeat med pristajanjem ni bil spremenjen, ker vpliv nevtralnega
`STICK_CMD` na ta firmware ni potrjen. V času incidenta native land še ni bil
strojno preverjen; kasnejša seja 182222 je pokazala en uspešen nadzorovan
pristajalni potek, opisan spodaj. To ne potrjuje odpovednih primerov in ne
odobri domačega leta. Native foto let ostaja eksperimentalen, uporabi ga samo v
zavarovanem laboratoriju z opazovalcem in fizičnim obvladovanjem. Ob izgubi zveze
pristanek ni zagotovljen; firmware failsafe ni potrjen. Nikoli samodejni emergency
ali SDK/native preklop.

Testi `tests/test_photo_hover_safety.py` in ciljni testi `test_native_hover.py`
uporabljajo samo simuliran backend/fake transport. Potrjujejo serializacijo paketa,
predvzletne pogoje in izrecno potrditev, ravnanje s cleanupom in ročno potrditev. Pytest ni strojna
potrditev pristanka.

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
background sam po sebi ne dokazuje vzroka. Razlog timeouta ostaja neznan;
structured `TimeoutError` z diagnostiko zdaj shrani `failure.json` pred cleanupom.
Prakticna zacasna izbira ostaja JPEG low, write_mode inline, interval 1 s (ali 0 za
najhitrejse zaporedne zahteve; tukaj ni pomembne razlike). Uporabniske konfiguracije
nismo samodejno spremenili. Ne spreminjaj timeouta ali ne ponavljaj zahteve na slepo.

## Native JPEG diagnostika in preizkus zanesljivosti (1. 11. 2026)

`PhotoConnectionTimeout` in `PhotoCaptureTimeout` razsirita `TimeoutError` in nosita
strukturiran slovar `diagnostics`. Razredi locijo native connection timeout, zahtevo
brez podatkov, file-size obvestilo brez fragmentov in zacet prenos brez dokoncanja.
Na zahtevo se shranijo request ID, host/kakovost/timeout/protokol, dejansko trajanje,
FILE_SIZE obvestilo in velikost, cas prvega/zadnjega fragmenta, odmik zadnjega pred
timeoutom, stevilo/podvojitve fragmentov in bajti, ki jih je sprejel TelloPyjev bitmap.
Manjkajoci fragmenti/bajti ostanejo null: observer nima zanesljivega seznama lukenj.
ACK, sestavljanje, ponavljanje in timeouti protokola se niso spremenili. Native timeout
onemogoci naslednji zajem v isti gonilniski seji; ne ponavljamo zahteve.

Timeout diagnostika zdaj pasivno belezi tudi odhodni native foto ukaz in sequence ID,
pakete, ki prispejo med zahtevo, pakete, ki jih TelloPyjev parser sprejme, FLIGHT_MSG
telemetrijo, zadnje case prometa/telemetrije, stanje sprejemne niti, ujete izjeme in
TelloPyjeva EVENT_CONNECTED/EVENT_DISCONNECTED dogodka. Hooki delegirajo originalni
paket natanko enkrat in ne spreminjajo odzivov/ACK. Dohodni paket se z odhodnim ukazom
poveze le, ce se ujemata command/sequence ID; to je samo opažen paket, status uspeha
foto ukaza je neznan. TelloPy ne preverja neodvisno izvora UDP vrstnika, zato polje
veljaven paket pomeni le, da ga je njegov parser sprejel. Izpis poroca simptome, ne
sklepa vzroka. Ce TelloPy ne izpostavi zanesljivega podatka, ostane vrednost null.

`photo_speed.py` ob timeoutu shrani `failure.json` pred izhodom iz runnerja, vkljucno
s kontekstom bloka ter ohrani prej uspesne CSV vrstice/slike. Ob connection timeoutu
diagnostiko zapise zagonski primer po cleanupu; exception jo je sestavil pred cleanupom.
`examples/test_speed/photo_reliability.py` uporablja reusable
`capture.reliability.run_photo_reliability_test`: ena native seja, samo low, inline,
15 fotografij privzeto, 1 s med zacetki zahtev, sprotni CSV/JPEG in prva napaka
v `failure.json` + `summary.json`. Ne uporablja SDK statusa/videa, ne leti in ne retry-a.

Simulirani ciljni testi: `uv run --locked pytest -p no:cacheprovider -q
tests/test_photo_timeout_diagnostics.py tests/test_photo_reliability.py
tests/test_photo_speed.py tests/test_tello_photo.py tests/test_photo_connection.py
tests/test_driver.py` (33 tests, 4 subtests). Strojni zanesljivostni test po
spremembi ni bil izveden. Po ponovnem vklopu drona ga uporabnik lahko izvede z ukazom
`uv run --locked python examples/test_speed/photo_reliability.py`; timeout ostaja
nepojasnjen, cilj je pridobiti diagnozo in preveriti ponovljivost.

Novejse strojne meritve uporabnika (pred razsirjeno pasivno diagnostiko): ena
photo_reliability seja je uspela 15/15, naslednja 9/15 in timeout na 10. zahtevi po
30 s; `failure.json` je kazal `photo_request_without_data`, brez FILE_SIZE obvestila
ali fragmentov. Vzrok ni znan. Nove opazovalne meritve so se preverile samo
simulirano, brez drona, Wi-Fi ali aktivnih diagnostičnih ukazov.


## Preizkus premora po prenosu (1. 11. 2026)

Strojna seja photo_reliability_20261101_161825_919808: 3/15 uspehov, zahteva 4
brez objave/fragmentov. Med 30 s je bilo 297 telemetrijskih paketov, sprejemna
nit živa, brez potrditve foto ukaza. To izključuje popolno odsotnost prometa med
timeoutom, ne dokazuje izgube ukaza ali razloga foto napake.

Dodana nastavitev capture.post_transfer_delay_seconds, privzeto 0.0 (brez spremembe
uporabnikovega dosedanjega tempa); podprta v config loaderju, capture_series in
primeru automate_capture. Za photo naslednji začetek >= max(prejšnji začetek +
interval, vrnitev prejšnjega take_photo + premor); stop_event prekine čakanje.
Video ostane brez tega premora. V reliability CSV/summary/failure context je
premor zabeležen, CSV beleži tudi razmik začetkov.

`examples/test_speed/photo_cooldown.py` kliče reusable run_photo_cooldown_test:
ena native seja, JPEG low inline, po 15 slik za 0.5/0.25/0 s, ob prvi napaki konec
brez reconnect/retry. Shrani vsako podsejo in skupni cooldown_summary.json.
Začne z večjim premorom, da se najprej preveri konzervativnejša možnost; vrstni
red in starost iste seje sta omejitvi primerjave. Uspešen blok ni dokaz odprave
napake. Config se s testom ne prepiše. Hipoteza potrebe po premoru še ni potrjena.
22 ciljnih simuliranih testov + 10 podtestov prestane: cooldown, reliability,
series, config. Brez strojne povezave; naslednji korak je uporabnikov photo_cooldown.


## Strojni cooldown rezultati in popravek diagnostike (1. 11. 2026)

Seji photo_cooldown_20261101_162211_253748 in 162421_065735: obe 15/15 pri 0.5 s;
pri 0.25 s prva 8 uspesnih pred zahtevo 24, druga 4/15 pred timeoutom. Blok 0 s
ni bil izveden. 0.5 s je kandidat, ne dokazana odprava: vedno je bil prvi blok.
Prvi neuspeh je vkljucil izgubo prometa/odklop (le 2 telemetrijska paketa v zacetku,
zadnji pri 0.141 s), drugi je imel se zivo telemetrijo. Vzrok ni nujno enak.
Prvi failure.json je ostal odrezan pri objektu stanja: json.dump ni znal
serializirati TelloPy State in nadaljnji poskus branja je prikril prvotno napako.
Izvorne poskodovane datoteke nismo spreminjali. Popravek: state je niz,
write_failure_report najprej serializira v pomnilniku z varnim prikazom neznanih
objektov in sele nato odpre failure.json. Izpis odklopa uporablja pravilni kljuc
connection_events_during_request (z zdruzljivostjo starega). 2 ciljna pytest testa
prestala; brez drona. Za naslednji strojni preizkus priporocen izoliran daljsi
low/inline blok s premorom 0.5 s; uporabniski config za zdaj ni samodejno spremenjen.


## Pregled zaključnih potrditev in popravek opazovanja (1. 11. 2026)

Pregled lokalne TelloPy recv_file_data: po sestavljeni datoteki pošlje 0x0063
flag=1, nato 0x0064 z file ID/size, šele nato EVENT_FILE_RECEIVED in odstrani
file_recv. Očitno manjkajočega zaključnega paketa v zaporedju ni; UDP send_result
ne dokazuje dostave. ACK ne ponavljamo ali spreminjamo. Pasivni send hook zdaj
shrani zadnja dva zaključna paketa; naslednji failure.json vsebuje
previous_file_completion (vrsta, file number, size/chunk, čas, send_result).

Najdena napaka diagnostike: korelacija foto odgovora je bila pogojena z
result=True iz originalnega parserja. Parser 0x0030 ne obravnava in lahko vrne
False tudi ob ujemajočem se paketu. Korelacija zdaj opazuje header/sequence tudi
ob False, ohrani izvorni rezultat parserja, zabeleži parser_accepted in payload_hex.
To ni validacija CRC/peer ali razlaga uspešnosti ukaza; status ostaja neznan.
Tudi odsotnost odgovora v starih zapisih zato ni dokončen dokaz odsotnosti paketa.

Zadnja strojna seja photo_cooldown_20261101_163026_933833: 15/15 pri 0.5 s,
15/15 pri 0.25 s, 6/15 pri 0 s. Zahteva 37 brez foto podatkov, telemetrija je
prihajala do +16.891 s, odklop pri +18.891 s, timeout pri +30 s. Odklop je sledil
začetku foto napake in sam ne pojasni začetne odsotnosti datoteke.

Adapter zdaj uporablja perf_counter_ns: monotonic_ns na Windows/Python 3.11
ni zagotavljal dovolj fine ločljivosti (5 ms test je meril 0 s). 13 ciljnih testov
timeout_diagnostics/photo_connection prestane, tudi parser=False in nespremenjeno
posredovanje zaključnih paketov. Brez drona. photo_cooldown.py pripravljen na en
izoliran blok DELAYS=(0.5,), COUNT=30; izpis načrta dinamičen. Uporabnikov config
ni spremenjen. Naslednji korak ponovni vklop drona in ta en sam test; timeout še
ni odpravljen, poln interni buffer ni dokazan.


## Spletni pregled in strojni neuspeh kljub 0.5 s (1. 11. 2026)

photo_cooldown_20261101_170404_214452/block_01_delay_0.5: 11/30, neuspesna
zahteva 12. Obe zakljucni potrditvi prejsnjega JPEG sta bili poslani (file 0,
561485 B); naslednja zahteva ima ujemajoc odgovor 0x0030 seq9597, payload 00 pri
+0.451542 s, brez objave/fragmentov, telemetrija 272 paketov do +29.916 s,
brez odklopa. Premor 0.5 s ni odprava. Ujemanje podpira prejem foto ukaza na
oddaljeni strani, status 00 pa brez potrjene semantike ne pomeni nujno uspeha.

Pregledani spletni viri:
- https://tellopilots.com/threads/python-not-working-with-tello.6853/
  Tema o SDK vzletu/pristanku in primer UDP tekstovnih ukazov; ni resitev native
  JPEG. Beseda websockets v odgovoru ni skladna s prikazano SOCK_DGRAM kodo.
  Povezava cozmobotics/tellTello in podobne teme niso dokaz za nas timeout.
- https://pkg.go.dev/github.com/SMerrony/tello#Tello.TakePicture
  Avtor native knjiznice izrecno opozarja na obcasno neizvedeno foto zahtevo in
  zamrznitev videa med fotografiranjem. Ni opisana potrjena odprava.
- https://github.com/Kragrathea/TelloLib/blob/master/TelloLib/Tello.cs
  sendAckFilePiece(1,..) + sendAckFileDone(size) v receive handlerju ustrezata
  nasi vrsti final ACK/file-complete. ACK file-size pa uporablja drugacen paket
  kot TelloPy (0x50/payload00 namesto echo); to je razlika, ne dokaz napake.
- https://tellopilots.com/threads/tello-whats-possible.88/page-12
  Prvotni reverse engineering pojasni kratko FILE_SIZE payload00 poleg normalne
  objave datoteke: pogosto opozorilo payload too small samo zase ni nova napaka.
- https://www.mathworks.com/help/matlab/supportpkg/ryze-tello-shuts-down-when-idle.html
  Primarni ponudnik podpore opisuje toplotni izklop pri mirovanju na tleh zaradi
  odsotnosti pretoka zraka; relevantno za nase dolge zemeljske preizkuse.
- https://tellopilots.com/threads/system-overheating-on-landing.2747/
  Uporabniki pri razvoju na tleh uporabljajo zunanji ventilator; anekdotalno,
  ne dokaz vzroka nase napake. Brez predlogov za razstavljanje ali zagon motorjev.
- https://github.com/hanyazou/TelloPy/issues/95
  Razprava o SDK/native konfliktu; ostajamo pri eni vrsti protokola na sejo.

Naslednji smiselni kontrolni preizkus: ohlajen dron, zunanji ventilator z dostopom
zraka do spodnje strani, isti 30-photo low/inline/0.5s test. Hlajenje je hipoteza,
ker zadnja napaka ni povzrocila izklopa; ne trdimo da je to resitev. Ce se ponovi,
primerjati serijske fotografije v uradni aplikaciji v loceni svezi seji in po
moznosti zabeležiti omrezni promet za primerjavo zakljucnega handshakea. Brez
samodejnega firmware update, menjave knjiznice ali novih ponovitev ukazov.


## Priprava laboratorijskega native hover/landing preverjanja (1. 11. 2026)

Uporabnik je v laboratoriju izrecno potrdil zavarovan prostor in pripravljeno
neodvisno obvladovanje ter zahteval pripravo ponovitve. Takrat je foto hover
blokada ostala do pregleda naslednjega laboratorijskega pristanka.
Dodano ločeno TelloDriver.laboratory_hover(), skripta
examples/test_speed/native_hover_landing.py. En vzlet po svežem guard preflightu
in fizični potrditvi VZLET; 2 s settle + 2 s hover, brez foto/SDK/RC/emergency.
Watchdog max20s/stale2s. Podatkovne mape in začetni zapis pred vzletom.
Lab guard pošlje normalni LAND do12s približno vsako1s; legacy guard ostane pri
starem enem ukazu. Nobene samodejne senzorske potrditve pristanka. Nevtralni
stick heartbeat ostaja nespremenjen, hipoteza vpliva še ni potrjena.

Ključna operaterska pot je znotraj obeh kontekstov: po napaki/land poskusu ohrani
adapter in Wi-Fi, shrani report ter čaka LAND ali PRISTAL. LAND ponovno pošlje
native land v isti seji, PRISTAL fizično potrdi tla in motorje ter šele nato
omogoči cleanup. Ctrl+C/EOF v tej zanki pošljeta dodatni LAND in ne dovolita
cleanup. Javni native_landing_pending, native_landing_report(), retry_native_land().
land() tudi ob pending usmeri na native adapter, ne poskuša SDK preklopa.
Diagnostika: časovna zgodovina telemetrije (zadnjih2000), flight command packets
in responses; flight.json pred vsakim input, brez obljube PCAP ali sprotnega zapisa
med nenadno smrtjo procesa. UI in watchdog nista zagotovilo ob popolni izgubi zveze.

Wire review primarnih virov: SMerrony/tello flightCommands.go Land payload0,
StopLanding payload1; Kragrathea/TelloLib Tello.cs land0x55/type0x68/payload00.
Ujemata se s TelloPy; ne uvajamo drugega payload ali blokade STICK brez dokazov.
Viri https://raw.githubusercontent.com/SMerrony/tello/master/flightCommands.go
in https://raw.githubusercontent.com/Kragrathea/TelloLib/master/TelloLib/Tello.cs .
47 ciljnih simuliranih testov prestane (laboratory_landing/native_hover/
photo_hover_safety/driver). Brez strojne povezave ali leta s strani agenta.
Naslednji korak je bil ločen laboratorijski test in pregled njegovega `flight.json`,
opisan spodaj; sam foto let ostaja nepreizkušen na stroju.


## Pregled strojnega native pristanka 181357 (1. 11. 2026)

Seja `data/speed_tests/native_landing_20261101_181357_386153` je izvedla vzlet,
kratko lebdenje in pristajalni postopek. Operater je po fizičnem preverjanju
vpisal `PRISTAL`; program je nato zaprl povezavo in obnovil Wi-Fi. `flight.json`
še ni pregledan, zato ta rezultat ni popolna validacija pristanka ali vseh
odpovednih scenarijev. Ne odklepaj `photo_hover` na podlagi tega izida.

## Pregled strojnega native pristanka 182222 (1. 11. 2026)

Seja `data/speed_tests/native_landing_20261101_182222_459968` je izvedla en vzlet,
kratko lebdenje, 12 native LAND paketov in 575 nevtralnih STICK paketov. `flight.json`
vsebuje 168 telemetrijskih vzorcev: po LAND višina pade z 10 na 0, nato `em_sky=0`,
`fly_mode=6` in hitrost 0 ostanejo do zadnjega vzorca. Vseh 13 ujemajočih odgovorov
je generični ACK z neznanim semantičnim pomenom, ne potrditev pristanka. Operater
je ločeno fizično potrdil tla in mirujoče motorje z `PRISTAL`, nato sta se povezava
in Wi-Fi pravilno očistila. To je dokaz enega nadzorovanega pristajalnega poteka,
ne vseh odpovednih poti ali izgube povezave. Zato je eksperimentalni `photo_hover`
dostopen za nadzorovan laboratorijski preizkus; foto let še nima strojnega rezultata.

## Projektno logiranje

Ponovno uporabljeni moduli imajo `logger = logging.getLogger(__name__)`.
`src/drone_capture/logging_config.py` vsebuje izrecno nastavitev logiranja,
ki jo zagonski primeri kličejo ob zagonu. Sam uvoz paketa ne nastavlja root
loggerja in ne dodaja handlerjev. Privzeti nivo je INFO; običajen potek je INFO,
negotovost WARNING, napaka ERROR, podrobna telemetrija in polni snapshoti pa
DEBUG. Diagnostični JSON ostane shranjen kot prej, terminal dobi kratek povzetek.
Nastavitev preprečuje podvajanje DJITelloPy izpisov, TelloPy opozorila pa ostajajo
vidna. `input()`/questionary pozivi in Rich tabele niso pretvorjeni v logiranje.


## Pregled photo_hover 183705 (1. 11. 2026)

Pregledana seja data/speed_tests/photo_hover_20261101_183705_132597: 9/15
uspesnih JPEG2592x1936, vse9 polno dekodirane. Mediana zahteve1.422s, prvi
podatek0.614s, prenos0.813s, velikost593838B. Zahteva10 brez objave/fragmentov
po6.018s; ujemajoc odgovor00 pri0.485s, telemetrija60paketov, brez odklopa.
Timeout se torej pojavi tudi med letom; hlajenje/premor0.5s ne odpravita tezave.
Pregledan kontaktni list vseh9 in slika5 v polni locljivosti: brez ocitne
korupcije JPEG, prisotni sum/mehkoba, izguba finih detajlov in svetli presvetljeni
deli mize. Kadriranje se precej spreminja, scena vsebuje premikajocega cloveka;
ni kontroliran zajem staticnega objekta ali dokaz uspesne rekonstrukcije.
Kontaktni list tmp/review_hover_183705/contact.jpg, izvorni podatki ohranjeni.

flight.json:1takeoff,1land,6509stick,286telemetrijskih vzorcev. Po LAND nacin12,
a zadnji vzorec je samo +0.875s: height10/em_sky1. Ta zapis ne potrjuje koncnega
pristanka in ne dokazuje, da je ta kasneje odpovedal; dnevnik se prehitro konca.
Prejsnji samostojni laboratorijski pristanek ostaja locen dokaz. Pripravljenost:
DA za postopno integracijo OptiTrack in pasivne meritve, NE za zanesljiv
samostojni oblet. Pred foto obletom odpraviti/obvladati foto timeout, belezenje
celotnega pristanka in povezati polozaj/orientacijo z zahtevami zajema.
