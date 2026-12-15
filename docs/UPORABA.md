# Navodila za uporabo

Za namestitev in menija glej [README](../README.md). Spodnje ukaze zaženi iz
korena repozitorija. Skupne nastavitve so v [config.yaml](../config.yaml).

## Povezava s Tellom

Na Windows `wifi.enabled: true` samodejno vzpostavi povezavo z nastavljeno
mrežo. Program počaka na ustrezno IPv4 pot do drona in po zaprtju gonilnika
poskusi obnoviti prejšnje omrežje. Če native pristanek ostane nepotrjen, povezavo
ohrani za operaterja. Za dron z geslom vnaprej shrani profil v Windows. Če se
ime profila razlikuje od imena omrežja, nastavi `wifi.profile`. Za ročno
povezavo uporabi `wifi.enabled: false`. Primerov za isti dron ne zaganjaj
sočasno. Ob timeoutu preveri Wi-Fi, druge odjemalce, VPN in požarni zid.

`photo` uporablja native TelloPy, stanje drona in `video_frame` pa SDK.
Pred menjavo protokola končaj program in ponovno vklopi Tello. Če je cilj
originalni JPEG, začni native sejo neposredno. Pred dejanskim vzletom
preberi [varnost letenja](context/VARNOST_LETENJA.md).

## Nadzorovani fizični oblet

Odpri `run_physical_orbit.bat`. Izberi **1** za načrt brez povezave,
**2** za preverjanje videa in poz na tleh ali **3** za oblet. Mapa pod
`tmp/` nastane samodejno. Lastna kalibracija in zastavica v YAML nista potrebni.

Eksperimentalni SDK postopek za Windows. Najprej preberi
[varnostne pogoje](context/VARNOST_LETENJA.md#nadzor-enega-kroga-sdk).
Privzeta simulacija `scripts.acquire_orbit` ostaja ločena. Brez opreme
lahko preveriš načrt in vnaprej pripraviš PyCOLMAP, dokler je dostopen internet.

```powershell
uv run --locked python -m scripts.physical_orbit plan
uv run --locked --with pycolmap==4.2.1 python -m scripts.physical_orbit plan
```

1. V `config.yaml` preveri SSID, naslov Tella, Motive in ID telesa. V
   `physical_orbit` vpiši izmerjeno središče XZ in polmer predmeta s stojalom,
   odmik, dovoljene meje središča drona,
   višino kroga in polmer poti. Pri `height_reference: launch` se višina
   in obe meji Y merijo od položaja markerjev na vzletišču. Pri začetnem
   Y = 1,25 m je cilj 2,10 m in dovoljeni interval 1,60–2,75 m v Motive.
   Pred VZLET preveri izpisane absolutne višine, posebej prostor do stropa.
   Če imaš izmerjene absolutne meje Motive, uporabi `height_reference: absolute`
   in vnesi tudi absolutni cilj. To velja tudi za stare datoteke brez tega ključa.
   X in Z ostajata absolutna. Preveri kader na tej višini. Vzletno mesto
   naj bo blizu kroga, nos obrnjen proti središču. Prihod do kroga je radialen.
   V trenutni postavitvi je središče predmeta pri X = −0,7309 m, Z = −1,6242 m
   (povprečje 295 poz telesa na mestu predmeta). Potrjeni vodoravni meji sta
   ±1,25 m od središča po obeh oseh. Za začetek na strani −Z postavi dron pri
   X = −0,7309 m, Z = −2,2242 m z nosom proti +Z. Ob spremembi izhodišča
   Motive ali premiku predmeta ponovno preveri središče in meje.
2. Brez `data/optitrack_calibration/mapping.json` ob konfiguraciji program
   uporabi Janov model kot oceno. Če datoteka obstaja, preveri pripadnost
   dronu in telesu. Vir je v `response_source`. Pred VZLET preveri osi,
   prikazano lokacijo in prostor. Za preverjanje na tleh nastavitve kroga
   in preslikava niso potrebne.
   Pri TELLO_RB je `nose_axis: "-Z"` ocena iz prvega leta. Z mirujočimi
   motorji usmeri nos v središče in izberi 2. `heading_error_deg` naj bo
   blizu nič. Nato na istem mestu ročno obrni nos za četrt obrata v desno
   in ponovi preverjanje. `ground_yaw_deg` se mora zmanjšati za približno
   90° ob upoštevanju prehoda čez ±180°. Vrni nos proti središču.
   Če smeri ne ustrezajo, ne vzleti. Stare nastavitve brez ključa uporabljajo +X.
3. Vzorčni krog s polmerom 0,60 m pri 0,015 m/s in omejitvi zasuka 3°/s
   traja približno 252,3 s. Od 300 s ostane približno 47,7 s za vzlet,
   prihod in prekinitve. Pri načrtovanju se za vzlet odšteje 10 s.
   Z vzorčno porabo 8 odstotnih točk/min in spodnjo mejo 50 % pri
   60 % baterije dobiš do 75 s za delni poskus. Pri 90 % je na voljo vseh
   300 s. To so ocene. [Decembrski zapisi](context/MERITVE.md#sledenje-10-decembra-2026)
   ne določajo zanesljive hitrosti kroga ali porabe. Pri drugačni postavitvi
   prilagodi načrt izmerjenim odzivom in prostoru.

**Preverjanje na tleh** uporablja Tello, NatNet, video in zapis brez vzleta.
Če so na voljo nastavitve kroga, preveri tudi izmerjeno vzletišče.
Pri `geometry_warning` preveri `ground_xyz_m` in meje v koordinatah Motive.
`outside_flight_volume (launch)` navede os, meritev in interval za vzletišče,
`planned orbit` pa označuje odstopanje načrtovane poti. Uspešen preizkus
snemanja na tleh je mogoč tudi z opozorilom. Iz ene poze drona ni mogoče
določiti središča predmeta ali varnih meja prostora.
Za vsako sejo izberi novo mapo zunaj zaščitenih map. Za primer je potrebnih
približno 2,9 GB prostega prostora, dejanska velikost je odvisna od prizora.

```powershell
uv run --locked python -m scripts.physical_orbit preflight --physical
```

**Let** zahteva zavarovan laboratorij, opazovalca in neodvisno fizično
obvladovanje. Zaženi v interaktivni konzoli. Preglej prikazane podatke in
vnesi `VZLET` samo na tleh z mirujočimi motorji in prostim območjem.

```powershell
uv run --locked --with pycolmap==4.2.1 python -m scripts.physical_orbit fly tmp/lab-orbit-01 --physical
```

Preslednica ali Esc zahteva pristanek. **E takoj izklopi motorje in dron lahko pade.**
Po letu so na voljo LAND, RECONNECT in ročni EMERGENCY. Vnesi `PRISTAL`
šele po fizični potrditvi tal in mirujočih motorjev. Do takrat ne zapri
konzole. Dnevnik in slike ob prekinitvi ostanejo v isti mapi.
`run_physical_orbit.bat` sprejme enake argumente za modul. Brez argumentov
odpre meni. Zaganjalnik ne namesti izbirnega PyCOLMAP.

**Analiza** po potrditvi pristanka samodejno ustvari `analysis/`.
Za ponovno obdelavo, tudi če prvotna analiza ni uspela, izberi novo mapo.

```powershell
uv run --locked --with pycolmap==4.2.1 python -m scripts.analyze_physical_orbit tmp/lab-orbit-01 tmp/lab-analysis-02
```

Ohrani `frames/`, `frames.csv`, `poses.csv`, `flight.csv`, `rc.csv`,
`events.csv`, načrt in `result.json`. Pri ponovitvi lahko dodaš
`--delay` z izmerjeno razliko zakasnitev videa in poz v sekundah.
Privzeta ničla je delovna predpostavka. Azimut temelji na položaju telesa.
Čas opazovanja slike ni čas ekspozicije.

V `analysis/summary.json` ločeno preglej konec reference, izmerjeni
obhod, pristanek, RMSE, pokritost in izid COLMAP. `trajectory.html`
prikaže izmerjeno pot, `views.csv` ocene ostrine in ujemanja, `images/`
izbrane poglede, `colmap/` poskus redke rekonstrukcije. Ob vsaj treh
izbranih slikah se poskus izvede tudi po prekinitvi. Če PyCOLMAP manjka,
se izbor vseeno shrani. Za nadaljnje faze lahko na izbranih slikah uporabiš
[obstoječi postopek](#offline-rekonstrukcija) z `--images`.

## Zajem na tleh

| Skripta | Uporaba |
|---|---|
| [check_drone_status.py](../examples/capturing/check_drone_status.py) | Preveri baterijo in telemetrijo prek SDK. |
| [drone_camera.py](../examples/drone/drone_camera.py) | Prikaže video. S shrani PNG v `data/camera/`, Q ali Esc konča. |
| [drone_photo.py](../examples/capturing/drone_photo.py) | Enter zajame originalni JPEG v `data/photos/`, Q + Enter konča. Meritve so v `capture_metrics.csv`. |
| [automate_capture.py](../examples/capturing/automate_capture.py) | Izvede serijo iz `config.yaml` in shrani slike ter `capture_metadata.csv` v novo mapo pod `data/photos/`. |

```powershell
uv run --locked python examples/capturing/automate_capture.py
```

Pod `capture` določi način, število slik in razmik začetkov zahtev.
`photo` shrani izvorni JPEG. Z `drone.photo_quality` nastaviš kompresijo
(`low` ali `high`). `video_frame` počaka na pripravljene sličice in izvede
ogrevanje, nato jih shrani kot PNG v izvorni ločljivosti. Po zajemu preveri
prve PNG-je in v izpisu primerjaj trajanje ogrevanja in serije. Pomen
časov in načina zapisovanja opisuje [arhitektura zajema](context/ARHITEKTURA.md#zajem-in-časovne-meritve).

## Načrt večvišinskega zajema

Pod `trajectory` nastavi središče predmeta `center_xz_m`, vodoravni
`radius_m` in absolutne višine `heights_y_m` od najnižje do najvišje.
`view_count` določa skupno število pogledov, tudi med višinami. Mere
prilagodi prostoru in preveri kader na vseh višinah.

- `stacked_circles` naredi krog na vsaki višini in preide med višinami pri istem XZ.
- `vertical_zigzag` razdeli en obrat na loke, med njimi napreduje navzgor in
  navzdol ter konča na začetni višini. Pri eni višini obe poti naredita en krog.

```powershell
uv run --locked python -m examples.drone.plan_capture_trajectory > trajectory.csv
```

CSV ima koordinate X/Y/Z in vodoravno smer pogleda proti predmetu
(`look_x`, `look_z`). `capture=1` označuje načrtovane posnetke,
`capture=0` pa zaključne točke. Načrt je namenjen pregledu in ročnemu
zajemu brez povezave z dronom.

Za simuliran premik med prvima dvema točkama in prekinitev ob zastareli
pozi uporabi:

```powershell
Get-Content trajectory.csv | uv run --locked python -m examples.drone.simulate_trajectory_segment
```

Primer začne na prvi točki in ohrani začetni zasuk iz načrta. Odziv na
ukaze izračuna z idealnim hitrostnim modelom, ki uporablja iste
kalibracijske koeficiente kot krmilnik. V drugem zagonu ponavlja isto staro
pozo. Ob zaključku izpiše simulirano zahtevo za pristanek. Ne povezuje se
z dronom ali Motive.

Za simulacijo vseh točk v zaporedju uporabi:

```powershell
Get-Content trajectory.csv | uv run --locked python -m examples.drone.simulate_waypoints
```

Simulacija obdrži začetni zasuk in preklopi na naslednjo točko pri
napaki največ 2 cm. Čas in napako izpiše za vsako doseženo točko.

### Primerjava vodenja brez strojne opreme

V korenu repozitorija zaženi

```powershell
uv run --locked python -m scripts.evaluate_tracking
```

Program primerja sledenje s hitrostnim predkrmiljenjem in brez njega na
ravnem odseku in poti iz `config.yaml`. Če so na voljo datoteke pod
`data/lab`, prebere tudi decembrske poze in pot iz `trajectory.csv`.
Upošteva spreminjajoči se zasuk proti predmetu. Ne odpira vtičnic, ne
zajema slik in ne spreminja podatkov. [Merila in omejitve](context/MERITVE.md#sledenje-10-decembra-2026)

### Simulacija obleta z zajemom

```powershell
uv run --locked python -m scripts.simulate_orbit
```

Uporabi pot iz `config.yaml` in obstoječi model regulatorja pri 20 Hz.
Za vsako označeno točko zajema išče svežo pozo znotraj časovnega okna
±0,25 s, položajne tolerance 20 mm in tolerance zasuka 3°. Ob izpadu
sledenja zahteva tri zaporedne sveže poze; daljši izpad prekine simulacijo.

Rezultati so ločeni od fizičnih meritev v
`data/simulated_orbits/session_*/`: `flight.csv`,
`capture_metadata.csv`, `result.json` in označene sintetične slike
v `images/`. Vsaka načrtovana točka ima zapis uspeha ali razlog
za izpuščeni zajem. Čas vzorca poze in čas odločitve o zajemu sta
ločena; sintetična slika predstavlja čas vzorca, ne potrjene
časovne sinhronizacije fizične kamere. Slike niso primerne za
COLMAP ali Gaussian splatting. Izvoza ne mešaj z dejanskimi obleti.

Program ne vzpostavlja povezav, ne leti in ne spreminja varnostnih
omejitev. Fizična integracija ostaja odprta.

### Primerjava hitrosti obleta

```powershell
uv run --locked python -m scripts.evaluate_orbit_speed
```

Offline preizkus ponovi 6 referenčnih hitrosti v 4 scenarijih modela
s semeni 0–2. Uporabi pot iz `config.yaml` in obstoječi simulator ter
enaka merila zajema. Shrani `runs.csv` in `summary.csv` v novo sejo
pod `data/simulated_orbit_speed/`. Začasni sintetični zajemi se odstranijo.
`rc_limit_fraction` je delež opazovanih korakov, ko je vsaj en zaokrožen
RC kanal dosegel mejo; ni neposredna meritev zasičenja aktuatorjev.
Uspešno umirjanje na koncu (`settled`) še ne pomeni vseh uspešnih zajemov.
Pri prekinjenih simulacijah so nedoločene metrike prazne, neuspehi pa
ostanejo v povzetku.

Rezultati so občutljivi na model in niso priporočilo za dejanski let.
Fizičnih nastavitev, kalibracije in varnostnih omejitev preizkus ne spreminja.
Glej [primerjavo hitrosti](context/MERITVE.md#offline-primerjava-hitrosti-obleta).

### Adaptivno napredovanje po trajektoriji

```powershell
uv run --locked python -m scripts.evaluate_adaptive_orbit
```

Primerja fiksno in adaptivno referenco pri 36 mm/s za štiri scenarije
in semena 0–2. Rezultati so v `data/simulated_adaptive_orbit/`.
Adaptivni način je eksperiment, ni privzet v `simulate_orbit`.
Zastarela poza blokira napredovanje do treh novih kontinuiranih poz.
Okno zajema uporablja čas reference, dejanski čas zapisa pa ostane
v stolpcu `elapsed`. Dodatna stolpca `trajectory_time_s` in
`speed_scale` ločita oba časa. `actual_duration_s` pri obeh
načinih pomeni trenutek doseženega konca reference (prazno pri
prekinitvi pred koncem); `elapsed_s` je čas zadnjega zapisanega koraka.

Adaptivna referenca ima na voljo petkratnik nominalnega trajanja
in po zaključku še 4 s za umirjanje. To ni dovoljen fizični čas leta. Fizični regulator,
varovala in kalibracija ostajajo nespremenjeni.
[Rezultati](context/MERITVE.md#adaptivno-napredovanje-po-trajektoriji).

### Offline identifikacija dinamike drona

```powershell
uv run --locked python -m scripts.identify_dynamics inspect-legacy data/lab/flight.csv data/lab/flight_2.csv data/lab/flight_new/flight.csv
uv run --locked python -m scripts.identify_dynamics fit measurements.csv commands.csv fit.json --source-clock
```

Drugi ukaz zahteva namenske meritve. Pasivna podpora za snemanje je
pripravljena, obstoječi fizični preizkus pa še ne zapisuje teh dveh datotek. `measurements.csv` je izvorni OptiTrack CSV,
`commands.csv` ima stolpce
`dispatch_monotonic_seconds,completed_monotonic_seconds,rc_lr,rc_fb,rc_ud,rc_yaw,rc_dispatch`.
Pri starejših datotekah je čas zaključka neobvezen. Klici se ne smejo
prekrivati. Pri ritmu 20 Hz je največji sprejeti razmik začetkov 75 ms.
Zapis naj vsebuje ločeno lokalno časovno oznako vsakega SDK klica,
vključno z nevtralnimi ukazi; `completed` ni potrditev prejema drona.
Oba dnevnika morata uporabljati isto lokalno monotono uro. En vhodni
zapis predstavlja en izoliran impulz enega kanala s konstantno
amplitudo in nevtralnima intervaloma. Pri `--source-clock` je preslikava
izvornega časa ocenjena z mediano razlike, ne strojno sinhronizirana.

Analizator ne izvaja leta in ne spreminja kalibracije. Zahteva najmanj
0,5 s nevtralnih opazovanj pred in po impulzu; to je pogoj analize,
ne navodilo za trajanje fizičnega leta. Zavrnitev zaradi nepopolnega
zapisa, izgube sledenja ali sklopljenih ukazov je namerna.
Pred zbiranjem podatkov veljajo [varnostni pogoji](context/VARNOST_LETENJA.md#preizkus-sdk-z-optitrackom).
Pasivni snemalnik `storage.calibration.record_calibration` je na voljo
za prihodnji varovani preizkus. Pripravi novo mapo in odpre datoteke pred
zajemom. OptiTrack vrsto prazni samo ena namenska nit; drugi snemalnik
iste vrste med tem ne sme teči. `on_dispatch_timed` v `TelloDriver.rc_feedback`
lahko prejme `recorder.on_dispatch`, ki zabeleži začetek in konec SDK klica
brez zapisovanja na disk v krmilni zanki. Pred naslednjim ukazom lahko
izvajalnik preveri `recorder.check()`. Kontekst snemanja naj ostane odprt
prek zaključevanja leta, pred zaprtjem OptiTracka pa se nit združi.
Callback zajema samo klice feedback, ne samodejnih RC=0 v cleanupu in ne LAND.
Izpis `recording.json` vsebuje število napak, izpadov in zapisov; stanje
`recorded` pomeni zaključen programski zapis, ne potrjene kalibracije.
RC vrstice se zapišejo ob normalnem ali obravnavanem izhodu, ob prisilni
ustavitvi procesa pa se lahko izgubijo. `started`, `failed` in
`review_required` zahtevajo pregled. Če je ob ukazih `recording.json`,
identifikator zahteva stanje `recorded` in oba CSV v isti mapi.
Jedro `examples/drone/optitrack_calibration.py` poveže obstoječi varovani
preizkus s snemalnikom. Posamezen izoliran impulz je obdan z nevtralnima
intervaloma, zapis pa vključuje `trial.json`. Uporabi obstoječe meje
odmika, zasuka, svežine poze, RC in časa. Uspešen izid `sdk_landing_ack`
ni dokaz fizičnega pristanka; preveri tudi `recording.json`.
Za zdaj ni žive vstopne točke ali menija. Postopek ob nepotrjenem
pristanku je preverjen v simulaciji. Pred fizičnim izvajanjem je potrebna
ločena laboratorijska potrditev varnostnih pogojev.

Izhodni JSON vsebuje efektivni zamik, časovno konstanto, vektor
ojačenj, drift, RMSE in opozorila. Oznaka `candidate_only` ni potrditev
kalibracije; `review_required` pomeni zaznane omejitve. Pri translaciji
se uporablja začetni horizontalni okvir telesa (predpostavka +X nos),
Y ostane navzgor; pri yaw se oceni le kotni odziv. Mrtvo območje zahteva
ločene meritve pri različnih amplitudah, ponovitve in primerjavo.
Ne uvažaj ocen samodejno v regulator.

### Celoten oblet brez strojne opreme

Iz korena uporabi za vsak zagon novo mapo zunaj `data/` in arhiva.
Noben ukaz za simulacijo ne odpre povezave z opremo. Prvi ukaz izvede
en oblet, naslednja dva primerjata obe strategiji na celotni poti.

```powershell
uv run --locked python -m scripts.acquire_orbit tmp/oblet
uv run --locked python -m scripts.acquire_orbit tmp/orbit-pair --compare
uv run --locked python -m scripts.acquire_orbit tmp/orbit-recovery --scenario recover --compare
uv run --locked python -m scripts.acquire_orbit tmp/orbit-outage --scenario outage
```

`--config` sprejme drugo pot do YAML. `trajectory` določi geometrijo in število
pogledov. `offline_orbit` določi hitrost, hitrost zasuka, trajanje rampe, način
`adaptive`, seme šuma in absolutni rok simulacije. Primerjava preglasi samo
način in zapiše `fixed/`, `adaptive/` ter `comparison.json`. Vir je vedno
sintetični video, tudi ko je za ločeno serijo na tleh izbran `capture.mode: photo`.

Privzeti scenarij je `healthy`. `recover` prekine Wi-Fi, NatNet in veljavnost poz.
`outage` izgubi Wi-Fi do konca, `no_sdk` ne odgovarja na poizvedbe, `no_tracking`
ne objavlja poz. `unsafe`, `battery` in `camera` sprožijo odmik iz dovoljenega
območja, prazno baterijo in napako kamere. Pri nepopolnem zajemu ali napaki
je izhodna koda neničelna. Nepotrjen pristanek označuje `simulated_landed=false`.

Preveri `preflight.json`, `result.json`, `flight.csv`, grafe v `analysis/` in
sinhronizirane poze v `reconstruction/sync/camera.csv`. Seznam `missed` vsebuje
indekse manjkajočih pogledov. [Rezultati in omejitve](context/MERITVE.md#celoten-simuliran-oblet).
Za dodatne faze pri vsaj treh shranjenih slikah uporabi prvi ukaz spodaj. Za obstoječo
sejo iz primerjave uporabi drugega. Faze v isti mapi izvajaj samo enkrat.

```powershell
uv run --locked --with pycolmap==4.2.1 python -m scripts.acquire_orbit tmp/model --reconstruct sparse dataset align
uv run --locked --with pycolmap==4.2.1 python -m scripts.reconstruct tmp/orbit-pair/fixed/reconstruction sparse dataset align --session tmp/orbit-pair/fixed
```

Za druge faze veljajo [odvisnosti offline rekonstrukcije](#offline-rekonstrukcija).
Sinhronizacija se izvede samodejno. Ob napaki poznejše faze ostanejo zajem,
njegova statistika in poročilo `reconstruction/quality.json`.

### Sočasni zajem v simulaciji

Uporabi nove izhodne mape. Ukaza ne odpirata omrežnih povezav.

```powershell
uv run --locked python -m scripts.benchmark_video tmp/arc-recover --scenario recover
uv run --locked python -m scripts.reconstruct tmp/arc-work sync --session tmp/arc-recover
```

Privzeti `healthy` prevozi lok s 8 pogledi. `recover` prekine Wi-Fi in NatNet,
nato še veljavnost sledenja. `outage` simulira trajno izgubo Wi-Fi.
Opcija `--orbit` uporabi celotno pot iz config.yaml v realnem času pri
14 mm/s. Pri privzetih merah lahko simulacija traja več kot 15 minut.
Fizične izvedbe ni. Sintetična tekstura s številko sličice preizkuša prenos
in sinhronizacijo. Za geometrijsko rekonstrukcijo potrebuješ poglede
dejanskega prizora s paralakso.

`--session` prebere `images/`, `poses.csv`, `frames.csv` in `calibration.json`.
Izrecni argumenti rekonstrukcije imajo prednost. Imena slik v `frames.csv`
so relativna na `images/`, v `capture_metadata.csv` pa na mapo seje.
`control.csv` beleži odločitve in RC, `observations.csv` prevzete sličice,
`result.json` pa [meritve](context/MERITVE.md#sočasni-video-in-krmiljenje).

### Offline sinhronizacija video sličic

`scripts.synchronize_video` prebere izvorni OptiTrack CSV in ločen CSV
z naslovoma `filename,observed_monotonic_seconds`. Čas opazovanja slike
mora biti iz iste lokalne monotone ure kot OptiTrack sprejem. Video
sličice iz že odprtega SDK readerja lahko pozneje beleži
`capture.video_sync.VideoFrameSampler`; ta ne odpira drona in ne zapisuje
slik. Nove slike kopira v svoji niti, `latest()` pa zavrne podvojene
(glede na podano zaporedno številko) in zastarele sličice.

Primer zgolj za offline preizkus z domnevno zakasnitvijo 0,10 s:

```powershell
uv run --locked python -m scripts.synchronize_video measurements.csv frames.csv matched.csv --relative-delay-seconds 0.10 --source-clock
```

Zakasnitev mora biti izmerjena, ne privzeta. Pri `--source-clock` je čas
NatNet preslikan z mediano razlike med prejemom in izvornim časom, le za
eno telo/sejo. To ni strojna sinhronizacija ur in ne ocenjuje drifta ur.
Brez te možnosti se zahteva strogo naraščajoč čas prejema.
Med neveljavnima pozama, prek menjave seje/telesa ali pred/za zapisom ni
interpolacije. Privzeti največji interval med sosednjima pozama je 50 ms.

Brez obeh eksplicitnih parametrov `--translation-body-m X Y Z` in
`--quaternion-body-from-camera-xyzw X Y Z W` je rezultat poza rigid bodyja,
ne kamere. Z obema je rezultat camera-to-world. `pose_matched=True`
pomeni uspešno interpolacijo, ne potrjenega časa ekspozicije.
Kontekst SDK `video_flight()` je pri prvem fizičnem poskusu zabeležil tudi prekinjeni prihod.
Za nadzorovan fizični poskus uporabi [ločeni postopek](#nadzorovani-fizični-oblet).

### Kratek preizkus na dronu

Pred ponovitvijo preveri [kalibracijo in pristajanje](context/VARNOST_LETENJA.md#preizkus-sdk-z-optitrackom).

V meniju **Meritve in zajem** (`run_measurement.bat`) izberi **Kalibriraj
OptiTrack – odziv FB in LR (SDK LET)**. Pred prvim zagonom preveri predpogoje
iz varnostnega postopka. Meni pokaže zahtevani kanal, predznak in začetni
zasuk. Vsak zagon izvede en impulz in pristanek. Fizično preveri tla in
mirujoče motorje ter vpiši `PRISTAL`. Za naslednji impulz ponovno izberi
kalibracijo. Za drugi sklop obrni nos za približno 90° in znotraj vsakega
sklopa uporabljaj enak zasuk. Za kalibracijo je potrebnih 24 sprejetih
meritev. Seja, ki jo analiza označi za pregled, se v zbirko ne šteje.

Zapisi, diagnostični rezultati in končna `mapping.json` so v
`data/optitrack_calibration/`. Za novo kalibracijo arhiviraj celotno mapo.
Poskrbi, da so oznake in definicija telesa v Motive med kalibracijo in
preizkusom enake. Ob neskladnih odzivih preglej zapise; matrika se objavi
šele po uspešnem preverjanju celotne zbirke.

V meniju **Meritve in zajem** (`run_measurement.bat`) je **Preizkus
OptiTrack – premik 10 cm in pristanek (SDK LET)**. Uporabi ga v zavarovanem
laboratoriju z možnostjo neodvisnega fizičnega obvladovanja drona. Po
native seji pred prehodom na SDK dron ponovno vklopi. OptiTrack mora
ostati dosegljiv tudi po povezavi na Wi-Fi Tella. Pred vzletom skripta
zahteva ročni vnos `VZLET` in svežo veljavno pozo. Pred povezavo prebere
preslikavo za isti SSID, strežnik in ID telesa. Brez nje se zagon ustavi.

Po vzletu ima do dve sekundi za umirjanje. Izhodišče določi šele po
vsaj 0,5 s sledenja z odmikom največ 2 cm in razliko zasuka največ 3°
od začetka tega intervala. Med umirjanjem ne pošilja popravkov RC.
Nato določi cilj 10 cm v smeri +X v Motive ter ohrani višino in zasuk.
Vsakih 50 ms iz zadnje poze izračuna nov ukaz do ±10 RC.
Krene nazaj, ko pride na 2 cm od cilja ali ko minejo štiri sekunde
od konca ukaza za vzlet. Pristane po vrnitvi na 2 cm od izhodišča ali
po največ osmih sekundah skupaj z umirjanjem. Prekinitev sledenja, presežen
odmik ali napaka sprožijo obstoječi postopek pristanka SDK.
Med umirjanjem in RC vodenjem Windows konzola sprejme tipko E za
ročni EMERGENCY (takojšen izklop motorjev, dron pade). Pri nepotrjenem
pristanku ali EMERGENCY ostane SDK povezava odprta: LAND ponovi
pristanek, EMERGENCY izklopi motorje, PRISTAL zahteva fizično potrditev
mirujočih motorjev na tleh. Ponovni vzlet v isti instanci je blokiran.
Tipka ne deluje neodvisno od blokiranih SDK klicev ali Wi-Fi.

Vsak zagon shrani ciljne in prejete poze med vodenjem v
`data/optitrack_step/session_*/flight.csv`. Vrstice z izpolnjenim
`rc_dispatch` vsebujejo štiri kanale, predane izvajalniku SDK. Vrednost
`completed` pomeni uspešen povratek iz izvajalnika. RC prek SDK je brez
potrditve prejema posameznega ukaza. `result.json` zabeleži izid ali
izjemo in morebitne opombe o napakah pri pristajanju. Pri uspešni vrnitvi
`outbound_reached` pove, ali je dosegel tudi cilj na poti tja. Vrnitev po
izteku časa za premik ne pomeni uspešnega sledenja celotni poti.
Za ponovljivost primerjaj
doseženi odmik in napako vrnitve v več sejah pri enakem začetnem zasuku.
Zapis se konča pred pristajanjem. Za neprekinjen zapis vzleta in
pristanka lahko dodatno zaženeš pasivni snemalnik OptiTrack.

## OptiTrack in Motive

V Motive omogoči NatNet streaming rigid bodyjev. V odseku `optitrack` nastavi
`server_address` na naslov računalnika z Motive, `client_address` na naslov
lokalnega vmesnika ter uskladi `use_multicast` in `rigid_body_id`.
Loopback `127.0.0.1` uporabi, če sta Motive in Python na istem računalniku.
Uskladi `command_port`, pri multicastu pa še `data_port` in `multicast_address`. Unicast
sprejemnik za podatke uporabi prosta lokalna vrata. Preveri še dostop prek
UDP požarnega zidu. [Laboratorijsko preverjene nastavitve](context/MERITVE.md#optitrack--laboratorijsko-preverjanje-5-11-2026)

```powershell
uv run --locked python examples/optitrack/check_optitrack.py
uv run --locked python examples/optitrack/record_optitrack.py
```

Najprej preveri veljavno pozo mirujočega telesa. Nato ločeno premakni telo
po X, Y in Z ter preveri predznake, merilo in zasuk. Pred zajemom preizkusi še
izgubo in vrnitev sledenja. Snemalnik privzeto 30 sekund zapisuje ciljne
okvire, tudi neveljavne vzorce, v `data/optitrack/session_*/measurements.csv`.
Na začetku naj bo dron pri miru, da prva veljavna poza predstavlja izhodišče.
Po snemanju terminal izpiše število veljavnih poz in največji odmik od te poze.
Pri odmiku vsaj 5 cm izpiše »premik zaznan«. Za oceno potrebuje vsaj dve
veljavni pozi. Ta pregled preverja zaznavo spremembe položaja.

Za interaktivni 3D graf zaženi:

```powershell
uv run --locked python examples/optitrack/record_optitrack.py
```

Odpri `trajectory.html` v mapi seje. Graf deluje brez interneta, uporablja
koordinate Motive v metrih in ohrani enako merilo po oseh. Začetek in konec
sta označena, črta se prekine ob izpadu sledenja. Čas prikazuje pretečeni
čas snemanja ob prejemu vzorca.
`session.json` hrani omrežne nastavitve in razpoložljive različice strežnika.
Koordinate so v metrih in oseh Motive, kvaternion je `(qx, qy, qz, qw)`.
Čas NatNet označuje izvorni okvir.

`OptiTrackDriver.reconnect()` ponovno odpre pasivni sprejem z istimi
nastavitvami. Klic lahko blokira. Po njem preveri `latest_status` in
svežino poze. [Podrobnosti sprejema in koordinat](PREGLED_IZHODISCA.md)

Simulacija držanja točke uporablja umetne poze in pokaže nadaljevanje
po kratkem izpadu ter prekinitev po daljšem izpadu.

```powershell
uv run --locked python -m examples.drone.simulate_optitrack_hold
```

## Analiza brez drona

```powershell
uv run --locked python examples/capturing/capture_statistics.py
uv run --locked python examples/capturing/compare_captures.py
uv run --locked python scripts/analyze_baseline.py
```

- **Statistika zajema** povzame eno sejo iz `data/photos/` in podpira
  starejše foto CSV-je. Prikaže ločljivost, velikost, trajanje, kontrast in robove.
  Čas prenosa JPEG in branje sličice iz videopredpomnilnika merita različna postopka.
- **Primerjava posnetkov** uporabi izbrani sliki iz dveh sej. Detajl označi
  na sliki B, Enter ga potrdi, Esc izbere sredinski izrez. Pregled, poravnava,
  izrezi in `summary.json` se shranijo v `data/analysis/comparison_<čas>/`.
  Ob nezanesljivi poravnavi orodje ohrani pregledne slike in izpiše opozorilo.
- **Analiza izhodišča** prebere Janov arhiv v `_old/` in shrani rezultate v
  `tmp/review/baseline/`. Meni **Analiza** omogoča še predvajanje arhivskih poz
  z rezultati v `data/orbit_replay/`.

### Primerjava obletov

V meniju **Analiza → Primerjava obletov** s preslednico izberi eno ali več sej.
Če je Janov arhiv v `_old/`, je njegova seja na seznamu samodejno. Za vsako
lastno sejo v `data/orbits/<seja>/` shrani par datotek:

- `flight.csv` z vrsticami iz vrednotenega obleta. Uporabi stolpce
  `elapsed,tracking_valid,pose_age,x,y,z,yaw,x_ref,y_ref,z_ref,yaw_ref`.
  Čas in starost poze sta v sekundah, položaji v metrih in zasuki v stopinjah.
  `elapsed` naj narašča. Pri `tracking_valid=False` so meritve položaja in
  zasuka lahko prazne. `radial_error` v metrih je izbiren.
- `capture_metadata.csv` s stolpci `circle_elapsed_s,filename,write_success`.
  V `circle_elapsed_s` prepiši čas pripadajočega vzorca iz `flight.csv`.
  Dodaj izbirne stolpce `accepted`, `reason` in `actual_orbit_progress_deg`
  za izbor, razlog in doseženi kot. Zavrnjeni poskusi imajo lahko prazno ime
  slike. Uporabi `True` ali `False` za logične vrednosti.

Rezultati so v `data/analysis/orbits_*/`. `summary.csv` ima eno vrstico na
oblet, `captures.csv` pa pozo, starost in odločitev za vsak zajem. Datoteki SVG
odpri v brskalniku za pogled poti XZ in potek napak. Uporabna slika je uspešno
shranjen posnetek, ki ga je izbral zajemni postopek. Če `accepted` manjka, se
upoštevajo vse uspešno shranjene slike. Razpon zajema je čas med prvim in
zadnjim uspešno shranjenim posnetkom. Krožna vrzel vključuje stik konca in
začetka obleta ter se izračuna, ko imajo vsi uporabni posnetki zapisan kot.

Janova referenca je določena iz doseženega kota. Pri časovno predpisani poti
uporabi referenčne koordinate za čas vsakega vzorca. Pomen izračunov opisuje
[arhitektura analize obletov](context/ARHITEKTURA.md#analiza-obletov).

Za 3D graf zaženi `uv run --locked python analysis.py`
in izberi **Primerjava obletov**. Če ima lastna seja veljavne poze, analiza
shrani `trajectory.html` poleg `flight.csv` in izpiše pot v terminalu.
Obstoječi graf ohrani. Za prikaz uporabi izmerjene koordinate in prekine črto
pri neveljavnih pozah.

## Namenske meritve JPEG na tleh

Po SDK seji pred temi meritvami ponovno vklopi Tello. Ohrani isti prizor,
položaj in osvetlitev ter zagotovi hlajenje. Vsak preizkus shrani svoje
rezultate pod `data/speed_tests/`. Ob foto timeoutu se ustavi in zapiše
`failure.json`. Pred novim poskusom ponovno vklopi Tello.

| Skripta v `examples/test_speed/` | Kaj meri |
|---|---|
| [photo_speed.py](../examples/test_speed/photo_speed.py) | Matrika JPEG kakovosti, razmika in načina zapisovanja. Veljavni načrt določajo konstante na vrhu skripte. `plan.json` dokumentira zagon, `recommended.yaml` pa nastane po dokončani matriki. |
| [photo_reliability.py](../examples/test_speed/photo_reliability.py) | Do 15 JPEG low z inline zapisom in najmanj 1 s med začetki zahtev. Shrani izvirnike, CSV in povzetek. |
| [photo_cooldown.py](../examples/test_speed/photo_cooldown.py) | Trenutno 30 zahtev v enem bloku s premorom 0,5 s. Za prvotno primerjavo nastavi `DELAYS = (0.5, 0.25, 0.0)` in `COUNT = 15`. Vrstni red blokov in starost skupne seje lahko vplivata na rezultat. |

Pomen diagnostičnih polj razlaga [arhitektura](context/ARHITEKTURA.md#native-diagnostika),
rezultate posameznih sej pa [meritve](context/MERITVE.md).

## Uporaba knjižnice

```python
from pathlib import Path
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi

config_path = Path("config.yaml")
with drone_wifi(config_path):
    with TelloDriver(**load_drone_config(config_path)) as drone:
        photo = drone.take_photo()
        Path("photo.jpg").write_bytes(photo.jpeg)
```

Za serijski zajem uporabi `capture_series` ali `BackgroundCapture`. Pri
`BackgroundCapture` se nit zažene ob vstopu v kontekst. `wait()` vrne
rezultate ali sproži napako niti, `stop()` zahteva ustavitev med zahtevami.
Izhod počaka na tekočo zahtevo pred zaprtjem gonilnika in Wi-Fi.
[Primer serijskega zajema](../examples/capturing/automate_capture.py)

Za analizo iz lastne kode uporabi `load_capture_session` in `iter_capture_images`
iz `drone_capture.storage` ter `analyze_capture_session` iz
`drone_capture.analysis.statistics`.

`configure_logging(logging.DEBUG)` v lastni zagonski skripti vklopi podroben
terminalski izpis. Primeri, ki kličejo `configure_logging()`, pišejo podrobni
dnevnik pod `data/logs/` v delovni mapi.
V terminalu z barvami Rich prikaže `INFO` zeleno, `WARNING` rumeno,
`ERROR` rdeče in `DEBUG` modrozeleno. Datotečni dnevnik ostane v
navadnem besedilu. Z okoljsko spremenljivko `NO_COLOR=1` izklopiš barve.


### Obnova SDK komunikacije

V operaterski zanki po nepotrjenem SDK pristanku lahko vneseš
`RECONNECT`. Poskus obnovi že odprto SDK sejo brez ponovnega
vzleta in brez sprostitve blokade. Uporablja največ tri poskuse
in logični rok petih sekund. Če je Wi-Fi odklopljen, ga moraš
najprej obnoviti ročno. Uspešen RECONNECT ne potrdi pristanka;
še vedno sta na voljo LAND in ročni EMERGENCY, zaključek pa zahteva
fizični PRISTAL. API je sinhron in ni namenjen klicu iz RC zanke.
Nadaljevanje po izpadu je preizkušeno samo v simulaciji.

## Offline rekonstrukcija

Delaj iz korena projekta po končanem zajemu. Vhod je mapa fotografij ene
kamere z enako ločljivostjo (JPG, JPEG, PNG, brez podmap). Uporabi novo
delovno mapo zunaj slik, `data/` in `_old/`. Ukazi v PowerShellu uporabljajo
ločeno okolje uv za obdelavo. Težkih paketov ne nameščaj v projektno okolje.

```powershell
$offline = @('run','--no-project','--python','3.11','--with','pycolmap==4.2.1','--with','trimesh','--with','scipy','--with','mujoco==3.3.7','python','-m','scripts.reconstruct')
uv @offline tmp/poskus sparse dataset --images _old/DATASET/capture_20260826_172530 --stride 5
```

Vsaka faza lahko teče kot samostojen ukaz z isto delovno mapo. Faze se
izvajajo po navedenem vrstnem redu. `quality.json` hrani rezultate in
predpogoje. Uspešne faze se ne prepišejo. Po napaki preveri zapis
`failure` in mapo z delnimi rezultati ter ponovi neuspešno fazo. Za drug
zajem ali drugačne parametre uspešne faze izberi novo mapo. Med fazami
ohrani izvore na istem mestu in ne spreminjaj datotek.

- `sparse` uporabi vsako N-to sliko po imenu (privzeto vse), CPU SIFT,
  eno kamero SIMPLE_RADIAL, vse pare in največji model po številu registracij.
  Poročilo vsebuje manjkajoče slike, število točk in reprojekcijsko napako.
- `dataset` uporabi le registrirane slike. V `dataset/` shrani kopije,
  `image_mapping.csv`, `transforms.json` in `sparse_pc.ply`. Po vrstnem redu
  imen sta tretja in osma slika vsake deseterice validacijska oziroma testna.
  Osi kamere so OpenGL, svet ostane v sistemu COLMAP.
- `train gaussian` zaženi z `python -m scripts.reconstruct tmp/poskus train gaussian`
  v ločenem okolju Nerfstudio z dostopnima `ns-train` in `ns-export`.
  Izvoz Gaussian PLY ostane v učnem sistemu Nerfstudio. Ni trikotniška mreža.
- `uv @offline tmp/poskus dense` zahteva zunanji COLMAP s CUDA na PATH
  ali `--colmap POT`. Po odpravi popačenja sledijo PatchMatch, geometrijska
  fuzija in Poissonova mreža v sistemu redkega modela. Učenje je neodvisno.

### Metrična poravnava in MuJoCo

Za lasten zajem pripravi `sparse dataset` v `tmp/objekt`. Za `sync` uporabi
projektno okolje s pripomočkom `synchronize_video`. Potrebna sta surovi
CSV OptiTrack in CSV s stolpcema `filename,observed_monotonic_seconds`
na isti gostiteljevi uri. V spodnjem primeru nastavi `$delay` na izmerjeno
zakasnitev v sekundah, `$translation` na tri komponente odmika kamere v
metrih v sistemu telesa in `$rotation` na kvaternion xyzw iz kamere v telo.

```powershell
uv run --locked python -m scripts.reconstruct tmp/objekt sync align --pose-csv poses.csv --frame-csv frames.csv --relative-delay-seconds $delay --translation-body-m @translation --quaternion-body-from-camera-xyzw @rotation
uv @offline tmp/objekt dense export validate --bounds -0.3 -0.3 0.01 0.3 0.3 0.6 --size-m 0.12 0.07 0.04
```

Meje in mere so zgolj primer. Če že imaš sinhroniziran CSV, uporabi
`align --camera-csv camera.csv` brez `sync`. Upoštevajo se enolična imena
slik s potrjenim `pose_matched`, `pose_frame=camera` in končnimi
`x_m,y_m,z_m`. Čas opazovanja je ocena časa osvetlitve. Sistematične
časovne napake pri enakomernem obletu lahko ostanejo skrite v zasuku.

Sim(3) preslika središča COLMAP v OptiTrack po enačbi `s R x + t`.
RANSAC s 256 trojicami in ponovno oceno na soglasnih parih zahteva
vsaj polovico registracij s pozami, vsaj šest različnih veljavnih središč
in 70 % soglasje med pari. Skoraj kolinearna pot se zavrne. Privzeti prag
`--threshold-m` je 0,03 m. Diagonala razpona mora doseči pet pragov,
RMSE največ 60 % praga in največ 5 % razpona. Poročilo vsebuje merilo,
zasuk, premik, napake po slikah in izločene pare.

`export` preslika OptiTrack v MuJoCo kot `(x, -z, y)`. Namesto faze
`dense` lahko podaš `--mesh POT` v istem svetu COLMAP. `--bounds` pomeni
minimum XYZ in maksimum XYZ v metrih MuJoCo. Obdrži le cele trikotnike
znotraj meja. Brez izreza se izvozi cel prizor. Preveri ozadje in tla.
`export/model.xml` postavi statični objekt s centriranima `visual.obj`
in `collision.obj`. Konveksna ovojnica zapolni vdolbine in vrzeli.
`validate` v MuJoCo preveri lego in mere obeh mrež ter odmik in stik
krogle ob najvišjem oglišču. Za neodvisno preverjanje merila podaj
izmerjene svetovne razpone XYZ z `--size-m` (privzeta toleranca
`--tolerance-m` je 0,005 m). Brez referenčnih mer preverja le skladnost izvoza.

**Preizkus 14. decembra 2026.** Na Janovih arhivskih slikah je prvi ukaz
registriral 30/30 slik v enem modelu s 5.894 točkami in povprečno napako
0,526 px. Kopije in središča kamer so preverjeni za vseh 30 slik (24/3/3).
Lokalno poročilo je v `tmp/offline-jan/quality.json`. Janovi položaji telesa
ne zadoščajo za metrično poravnavo kamere. Poravnava, izvoz in trki so
preverjeni na sintetičnih podatkih s kvadrom 120 × 70 × 40 mm.
Učenje, Gaussian PLY in gosta rekonstrukcija na arhivu še niso preverjeni.


### Zagon iz obstoječih menijev

`run_measurement.bat` odpre **Meritve in zajem**. Dodane so možnosti za
načrt vrnitve nad vzletišče, načrt fizičnega obleta, preverjanje na tleh
in simulirano primerjavo strategij. Preverjanje na tleh je izrecna izbira
povezave s strojno opremo, ne vzlet. Fizičnih poskusov po incidentu meni
ne odobri ali samodejno omogoči; veljajo ločeni pogoji iz varnostnih navodil.

`run_analysis.bat` odpre **Analiza zajema**:
- **3D-rekonstrukcija – nov ali obstoječ workflow**: vnesi novo mapo ali
  obstoječo mapo z workflow.json; izberi profil basic, visual, metric ali
  full. Pri nadaljevanju se ohranita izvor in parametra izbora. Za metrični
  profil vnesi kalibracijo oziroma kamerne poze, izrez in izmerjene mere.
  Zunanje Nerfstudio ukaze in CUDA COLMAP pripravi na PATH pred zagonom
  menija. Izbirne Python odvisnosti se dodajo prek uv --with, ne v lockfile.
- **Primerjava rekonstrukcijskih workflowov**: vnesi mape workflowov,
  ločene s podpičjem, in novo izhodno mapo.
- **Analiza kratkih preizkusov regulatorja**: vnesi mape poskusov z
  trial.json, measurements.csv in commands.csv, ločene s podpičjem.

Vnosi poti lahko vsebujejo presledke. Preklic vnosa ne zažene ukaza.
Oba BAT zaganjalnika ostajata nespremenjena.

### Eksperimentalna vrnitev nad vzletišče pri obletu

Po uspešnem ločenem preizkusu regulatorja in kalibraciji je na voljo
izbirna integracija `--launch-recovery`. Zaenkrat preveri načrt brez
povezave:

```powershell
uv run --locked python -m scripts.physical_orbit plan --launch-recovery
uv run --locked pytest -q tests/test_orbit_launch.py tests/test_orbit_control_startup.py tests/test_video_takeoff_callback.py tests/test_physical_orbit.py
uv run --locked pytest -q
```

Načrt zahteva lokalno preslikavo za novi način. Zagon načrta ni
odobritev fizičnega leta. V novem načinu se v eni RC seji izvede
stabilizacija XZ (4 s), 1 s prepletanja ukazov med začetkom prihoda
in nato oblet. `result.json` shrani prevzem, hitrost in trajanje
faz, `flight.csv` pa tudi fazo stabilize. Obstoječe nastavitve YAML
in privzeti način obleta ostanejo. Uporaba v fizičnem načinu zahteva
predhodno celotno regresijsko preverjanje in ločeno odobritev ter
izpolnjene [varnostne pogoje](context/VARNOST_LETENJA.md#nadzor-enega-kroga-sdk).
Meni ponuja samo načrt novega načina, ne samodejnega vzleta.

### Enoten offline workflow fizičnega zajema

`scripts.process_orbit` poveže obstoječi fizični zapis (tudi delni oblet)
z rekonstrukcijo. Brez povezave s strojno opremo. Izberi novo delovno mapo
zunaj izvora in zaščitenih map. Primer za osnovni CPU postopek:

```powershell
uv run --locked --with pycolmap==4.2.1 python -m scripts.process_orbit tmp/lab-orbit-01 tmp/model-01
uv run --locked --with pycolmap==4.2.1 python -m scripts.process_orbit _old/DATASET/capture_20260826_172530 tmp/jan-model --images-only --stride 5
```

Profili: `basic` (sparse, dataset), `visual` (+train, gaussian, evaluate),
`metric` (+sync, align, dense, export, validate), `full` (obe veji).
Obstoječi `analysis/images`, `views.csv` in binarni model COLMAP se
ponovno uporabijo pri enakem izboru, zakasnitvi in stride 1. V nasprotnem
primeru se izbor izvede ločeno. `selected_frames.csv` vključuje le izbrane
slike z veljavnim časom opazovanja. Neznana poza ne prepreči vizualne
rekonstrukcije. `--selection-delay` je predpostavka za izbor, privzeto 0 s;
ni dokaz kalibracije. Za ponovljene časovne oznake prejema se ohrani
zadnji veljavni vzorec ali neveljavna ovira interpolacije, če je skupina
dvoumna. Izvorni CSV ostane nedotaknjen.

V istem delovnem imeniku lahko po osnovnem koraku zaženeš profil visual
iz okolja Nerfstudio (ns-train, ns-export, ns-eval na PATH):

```powershell
python -m scripts.process_orbit tmp/lab-orbit-01 tmp/model-01 --profile visual
```

Uporabi iste argumente izbora, če so bili spremenjeni. Vizualni profil
izvozi Gaussian PLY ter PSNR, SSIM in LPIPS prek ns-eval na testnem
naboru. Potrebuje vsaj eno testno sliko (pri obstoječi delitvi vsaj 8
registriranih slik). SFM in začetni oblak uporabljata vse registrirane
poglede, zato to ni povsem neodvisna geometrijska evalvacija. Za seminarsko
primerjavo uporabi isti testni nabor in ločeno učno geometrijo.

Za metrični profil pripravi JSON z izmerjenimi ključi
`relative_delay_seconds`, `translation_body_m` (3 komponente v metrih)
in `quaternion_body_from_camera_xyzw` (4 komponente). Potrebni so tudi
izmerjeni izrez in svetovni razponi XYZ v MuJoCo metrih; ne uporabi
izmišljenih mer. Spodnji PowerShell uporablja že nastavljene spremenljivke
`$bounds` in `$size`, kalibracijo pa v camera-calibration.json:

```powershell
uv run --locked --with pycolmap==4.2.1 --with trimesh --with scipy --with mujoco==3.3.7 python -m scripts.process_orbit tmp/lab-orbit-01 tmp/model-01 --profile metric --calibration camera-calibration.json --bounds @bounds --size-m @size
```

Gosta rekonstrukcija potrebuje zunanji COLMAP s CUDA na PATH ali
`--colmap POT`. `--mesh POT` dovoli že obstoječo mrežo v svetu COLMAP,
`--camera-csv POT` pa že sinhronizirane metrične poze kamere.
Pri profilu full morajo biti na voljo vse odvisnosti, sicer zaženi
visual in metric ločeno v njunih okoljih.

`workflow.json` shrani izvor, parametre in SHA-256 izbranih slik.
`reconstruction/quality.json` hrani zaključene in neuspešno fazo.
Ponovni zagon istega profila preskoči zaključene faze in ponovno poskusi
neuspešno fazo, ne prepiše delnih rezultatov. Spremenjeni vhodi zahtevajo
novo mapo. Obstoječi model, izvorne slike in izbrane datoteke morajo ostati
na istem mestu; ne spreminjaj jih med obdelavo. Ponovni poskus po napaki v
prvotni pripravi izbora zahteva novo mapo. Ukaz ni namenjen sočasnim
zagonom v isti mapi. Osnovni in vizualni profil ne zahtevata potrjenega
pristanka ali popolnega kroga, saj obdelujeta le že shranjene podatke.

Fizična validacija leta ni del tega workflowa. Integracijski testi
nadomeščajo COLMAP, Nerfstudio in MuJoCo s kontroliranimi rezultati.
V okolju pregleda brez GPU, PyCOLMAP, COLMAP in MuJoCo niso bili
izvedeni dejansko učenje, rekonstrukcija ali fizikalna validacija.


#### Kratek preizkus vizualnega modela

V meniju **3D-rekonstrukcija – nov ali obstoječ workflow** lahko za visual
ali full nastaviš število iteracij in mapo izvršljivih ukazov Nerfstudio
(Scripts na Windows, bin na Linux). Primer kratkega preizkusa na Janovih
slikah, če je lokalni arhiv na navedeni poti:

```powershell
uv run --locked --with pycolmap==4.2.1 python -m scripts.process_orbit _old/DATASET/capture_20260826_172530 tmp/jan-visual-smoke --images-only --stride 5 --profile visual --train-iterations 1000
```

Po potrebi dodaj `--nerfstudio-bin POT`, ki izbere ns-train, ns-export
in ns-eval iz iste namestitve. To ne aktivira okolja Conda ali zagotovi
CUDA oziroma DLL odvisnosti; pravilno namestitev in okolje pripravi posebej.
Če argumenta ne podaš, se uporabijo ukazi na PATH. Nastavljeno število
iteracij se zapiše v workflow.json in quality.json. Ponovni zagon brez
argumenta ohrani prej izbrano število. Drugačno število iteracij zahteva
nov workflow, da se ne uporabi model z napačno konfiguracijo. Privzete
nastavitve Splatfacto se sicer ne spreminjajo. 1000 je preizkusni proračun,
ne priporočilo za kakovosten končni model.

Pred učenjem se preverijo neprazni, ločeni train/val/test nabori,
pokritost vseh deklariranih slik in obstoj datotek. Kratek poskus lahko
še vedno odpove zaradi GPU, nezdružljivih knjižnic ali premalo dobrih
pogledov. 33 lokalnih namenskih testov je uspešnih, vključno z 9 novimi
testi. Nerfstudio ni bil izveden: GPU, PyCOLMAP, MuJoCo in izvorni
arhiv fotografij v okolju pregleda niso bili dostopni. Celotni
zaklenjeni paket testov ni bil izveden.

#### Primerjava celotnih workflowov

```powershell
uv run --locked python -m scripts.compare_workflows tmp/model-01 tmp/model-02 --output tmp/comparison-01
```

`comparison.csv` in `comparison.json` združita izmerjene napake sledenja,
trajanje, pokritost, delež registracije, napako reprojekcije, metriko
poravnave, PSNR/SSIM/LPIPS in mere/trke, če so na voljo. Manjkajoči
rezultati ostanejo prazni. Delne seje in neuspele faze so vidne.
SHA-256 množice testnih slik omogoča zaznavo različnih testnih naborov;
enak nabor sam po sebi še ne dokazuje neodvisne ocene geometrije.

Lokalni pregled je izvedel 17 namenskih testov. Poleg nadomeščenih težkih
faz je dejansko izvedel izbor 24 od 26 sintetičnih slik, zavrnitev
poškodovane in podvojene slike, sinhronizacijo 23 poz, Sim(3) z znanim
merilom 0,4 in izvoz testnega kvadra 120 × 70 × 40 mm v OBJ/MJCF.
Poze COLMAP so bile v tem preizkusu analitično podane; MuJoCo validator je
bil nadomeščen. To ni rekonstrukcija resničnega objekta ali preizkus trkov.
Celotna zaklenjena testna zbirka ni bila izvedena v tem okolju.
