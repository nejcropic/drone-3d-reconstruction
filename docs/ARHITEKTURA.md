# Arhitektura in tehnične omejitve

Posodobljeno 22. decembra 2026. Za uporabo in ukaze glej [navodila](UPORABA.md),
za trenutno prioriteto [PROJECT_CONTEXT](../PROJECT_CONTEXT.md).

## Razdelitev kode

- `hardware/tello.py:TelloDriver`: edini javni gonilnik; zasebni `_sdk.py`,
  `_photo.py`, `_native_hover.py` izvajajo protokole in nadzor.
  `_photo_backend.py` vsebuje prilagoditve TelloPy za sprejemno nit in opazovanje paketov.
  `_photo_errors.py` iz meritev prenosa JPEG sestavi diagnostiko ob časovni prekoračitvi.
- `config.py`, `models.py`, `validation.py`: YAML, podatkovni modeli in validacija.
  YAML in konstruktor `OptiTrackDriver` uporabljata ista pravila iz `validation.py`.
  YAML `drone.min_battery_percent` se preslika v argument `min_battery`. Neobvezni
  `drone.camera_quality` (privzeto 1) firmware ignorira.
- `capture/`: fotografije, serije, background zajem, merilni postopki in `calibration.py`
  (lega kamere na telesu in zamik videa, branje `calibration.json`).
- `storage/`: CSV, združljivost starih metapodatkov, seje, slike in zapis analiz.
- `analysis/`: statistika in SIFT/RANSAC poravnava, strukturirani rezultati, `selection.py` (izbor slik
  z razlogi) in `flight_metrics.py` (sledenje, nasičenje, perioda zanke).
- `ui/`: questionary, Rich, izbira ROI in prikaz rezultatov.
- `flight/`: letalna logika brez strojnih uvozov ob nalaganju. `optitrack_hold.py`
  (omejena povratna zanka OptiTrack in preslikava LR/FB), `horizontal_hold_math.py`
  (PD, meje, projekcija dotika, identificiran odziv FB), `handoff_velocity.py` in
  `launch_handoff.py` (hitrost in prevzem po vzletu), `orbit_launch.py` (nadzor
  vzleta in umiritve), `orbit_path.py` (krogi po višinah, manjkajoči odseki, vidni pas kamere,
  prilagodljiva hitrost), `orbit_recording.py` (neprekinjen zapis leta).
- `examples/drone`, `examples/capturing`, `examples/optitrack`, `examples/test_speed`:
  zagonski primeri brez argumentov ukazne vrstice.
- `scripts/`: vstopne točke CLI, razdeljene po namenu: `flight/` (fizični oblet,
  horizontalno držanje), `diagnostics/` (analiza poskusov, identifikacija odziva),
  `simulation/` (offline oblet, obnova povezav, predvajanje), `reconstruction/`
  (COLMAP, Nerfstudio, Sim(3), MuJoCo). Zaganjaj jih z `python -m scripts.<mapa>.<modul>`.
- `hardware/optitrack.py:OptiTrackDriver`: ločen pasivni NatNet sprejemnik; nima
  Tello odvisnosti ali regulatorja. Podrobni izvor, koordinate, callback in
  odprti laboratorijski pregledi so v [meritvah](MERITVE.md).
- `logging_config.py`: eksplicitna nastavitev standardnega logging ob zagonu primera;
  datotečni handler sprejema `DEBUG`, terminalski handler pa upošteva
  `logging.console_level` iz YAML ali izbiro iz menija meritev.
  Zasebna adapterja po nastavitvi datotečnega logiranja usmerita sporočila
  DJITelloPy in TelloPy v root logger. Na nivoju `INFO` iz knjižnic v terminal
  pridejo le opozorila in napake. Uvoz knjižnice ne nastavlja root loggerja.

Uvozi in konstruktorji ne povezujejo drona. SDK status/flight/camera uporablja
DJITelloPy 2.5.0; originalni JPEG in eksperimentalni native let TelloPy 0.7.0.
Priklic `check_rc()` je offline; povezavo odpre prva operacija, ki jo potrebuje.
Prvi izbrani protokol se zaklene pred odpiranjem povezave in ostane izbran tudi,
če se odpiranje ne posreči. Za drug protokol začni novo sejo in ponovno vklopi
dron; native callbacki pripadajo konkretni povezovalni seji.

Odprto sejo SDK uporablja samo lastniška nit. Zasebni adapter prepreči
drugo registracijo istega gostitelja v skupnem slovarju DJITelloPy in
upravlja čakanje na odgovor z monotono uro. Obnovitev in omejitve UDP
so opisane v [varnostnem pregledu](VARNOST_LETENJA.md#sdk-reconnect-in-offline-priklop-regulatorja).
Opcijski `flight(before_takeoff=...)` pokliče preverjanje po poizvedbi
o bateriji in premoru SDK. Izjema prepreči pošiljanje vzletnega ukaza.
Opcijski `during_takeoff` teče v isti niti med čakanjem na odgovor SDK.
Omogoča pasivni nadzor in ročni EMERGENCY. Izjema prekine čakanje in
sproži postopek pristanka. Pri `require_landing_confirmation=True` mora
klicatelj tudi po rednem izhodu preveriti `sdk_landing_pending` ter
izvesti `handle_sdk_landing` znotraj kontekstov gonilnika in Wi-Fi.

Viri protokolov in knjižnic so [DJITelloPy](https://github.com/damiafuentes/DJITelloPy),
[TelloPy](https://github.com/hanyazou/TelloPy),
[SDK 2.0](https://dl-cdn.ryzerobotics.com/downloads/Tello/Tello%20SDK%202.0%20User%20Guide.pdf)
in [izvedba JPEG v TelloLib](https://github.com/Kragrathea/TelloLib/blob/master/TelloLib/Tello.cs).

`TelloDriver.rc_sequence()` sprejme pripravljen seznam ali terko 1–200 `RC`
vrednosti znotraj `flight()`. Vzorci se pošiljajo na nominalnih 20 Hz (največ 10 s), brez
vmesnih ničelnih ukazov; na koncu gonilnik poskusi poslati RC=0. Privzeti
`rc_limit` je ±20. Če je vzorec vsaj 25 ms po roku, se zaporedje prekine z
`TimeoutError` z n/N; pozni vzorec se ne pošlje, zato se zamujeni ukazi ne
pošiljajo v rafalu. Števec pomeni klice transporta,
ne potrditve sprejema. To ni povratna informacija ali strojni dokaz. `pulse()`
ostaja ločen API.

## Vodenje z OptiTrackom

`TelloDriver.rc_feedback(sample, on_dispatch=...)` znotraj `flight()` kliče
`sample()` po istem absolutnem urniku kot `rc_sequence`. Vrnjeni `RC` preveri
in pošlje, `None` zaključi zanko. Rok 25 ms preveri pred izračunom in pred
pošiljanjem. Privzeto po 200 ukazih brez zaključka sproži napako.
Z izrecnim `flight_deadline` število vzorcev omeji preostali čas do
absolutnega monotonega roka. Preverjanje pred pošiljanjem velja tudi zanj.
Urnik 20 Hz in zamudo znotraj termina meri `perf_counter()`. Rok celotnega
leta in časovni žigi klicev ostanejo na `monotonic()`, tako kot NatNet in video.
Izvorov obeh ur ne odštevamo med seboj. Napaka termina navede zamudo v ms
in ali je bila zaznana pred izračunom ali pred pošiljanjem. Ob izhodu
med aktivnim letom poskusi RC=0, izjema iz zanke sproži pristanek pri
izhodu iz `flight()`. Po ročnem EMERGENCY sta oba samodejna koraka blokirana.
`on_dispatch(command, status)` beleži izid klica. Oba povratna klica sta
sinhrona. Zanke ne uporabljaj za blokirajoči zajem, čakanje na NatNet ali
ponovno povezovanje. Ustavitev procesa ali blokiran klic ustavita tudi nadzor.

V ločeni simulaciji `scripts/simulation/recovery_watchdog.py` uporablja obstoječa
`RecoveryTracking` in `RecoveryPolicy`. Krmilna nit v `step()` prebere lokalne
posnetke stanja, preveri sprejemne niti in odda delo. Ena stalna nit pošilja
vse simulirane pakete SDK, druga izvaja samo obnovo NatNeta. Med klicem
transporta nobena ne drži zaklepa vrste. Obnova ne zaganja dodatnega
pošiljatelja. Skupni modul `hardware/_sdk_link.py` preverja odgovore SDK
in svežino telemetrije. Izvor poz, roki in nadzor uporabljajo isto monotono uro.
Fizični primeri tega izvajalnika ne kličejo. Glej
[pogoje in omejitve](VARNOST_LETENJA.md#neblokirajoči-nadzor-v-simulaciji).

`trajectory.TimedTrajectory.at(t)` interpolira odseke med točkami po dolžini in
zasuk po najkrajši poti. Trajanje odseka določa počasnejša od omejitev premika
in zasuka. Skupni trapezni profil lahko zgladi začetek in konec poti, v ogliščih
ostaja skok smeri hitrosti. Na koncu je referenca mirujoča. To je pot telesa,
za pot kamere manjka izmerjena transformacija. Oznaka `capture` ne sproži zajema.

`_PoseHold.step(snapshot, now=t, reference=...)` podpira tako mirujočo točko
kot `MotionReference`. Za vsako os računa
`v_ref + Kp (p_ref − p_pred) + Kd (v_ref − v_mer)`.
Hitrost iz razlik svežih poz filtrira s časovno konstanto 0,20 s (Y 0,10 s).
Položaj in zasuk napove za lokalno starost meritve do 80 ms. Enaki vzorci
ne posodobijo odvoda. Začetni parametri izhajajo iz Janovega modela.
Integralnega člena ni zaradi pogoste nasičenosti in neznane kalibracije.

Pri konvenciji nosu +X je smer projekcija prvega stolpca rotacijske matrike
normaliziranega kvaterniona xyzw na XZ. Zasuk je `atan2(−R31, R11)`.
Pri `physical_orbit.nose_axis: "-Z"` regulator in prikaz smeri uporabita
negativni tretji stolpec iste matrike. Surove poze ostanejo nespremenjene.
Lokalni stolpec LR ali FB v okviru markerjev se preslika iz (x, z) v (−z, x).
Janov nadomestni model je že v okviru nosu. Za zasuk θ okoli +Y uporabimo inverzno vodoravno rotacijo
`(cos θ vx − sin θ vz, sin θ vx + cos θ vz)` in nato rešimo sistem z
empiričnima stolpcema LR in FB (`flight/optitrack_hold.py`). Skupno skaliranje
LR/FB pred zaokroževanjem pri nasičenju ohrani smer. Višino in zasuk omejimo
ločeno. Predpostavki sta vodoravno krmiljenje in ujemanje osi TELLO_RB z
umeritvijo. Nagiba ne preslikujemo v vertikalni kanal.

NatNet ohrani zadnjo pozo ločeno od vrste za snemanje (4096 okvirjev).
Prekoračitev vrste javi z `BufferError` ob naslednjem branju. Ponovna povezava
ali ponastavitev izvora spremeni generacijo seje. Odmik med lokalno in izvorno
uro primerja z najmanjšim odmikom v tej seji. Porast nad `stale_after_seconds`
označi kot `source_timestamp_delayed`. To zazna kopičenje zakasnitve, stalne
zakasnitve in drsenja ur pa ne razloči. Starost v CSV ostane čas od prejema.
Neveljavna poza sproži nevtralen RC v regulatorju obleta, po treh novih skladnih pozah
se odvod ponastavi. Po 200 ms je izpad dokončen. Kratek preizkus SDK ob
izgubi sledenja takoj izstopi iz leta brez poskusa obnove.

## Zajem in časovne meritve

- `photo`: izvorni JPEG 2592 × 1936, brez ponovnega kodiranja; kakovosti low/high.
- `video_frame`: RGB iz SDK videotoka, PNG 960 × 720. Firmware zavrača
  setresolution/setbitrate; zahtevani camera_quality 1..5 zato ni uporabljen.
- Video ogrevanje izloči placeholder 400 × 300 in počaka na nove objekte frame.
  To potrdi napredek dekoderja, ne odsotnosti artefaktov. Enaka vsebina ne pomeni
  nujno istega dekodiranega posnetka.
- `interval_seconds`: najmanjši razmik začetkov zahtev, brez nadomeščanja zamud.
- `post_transfer_delay_seconds`: foto premor po vrnitvi take_photo; naslednja
  zahteva začne po poznejši od obeh omejitev. Za video se ne uporablja.
- `write_mode`: inline ali background (ena zapisovalna nit, omejena vrsta).
  Foto zahteve ostanejo zaporedne. BackgroundCapture ne zagotavlja varnega
  sočasnega klicanja drugih metod gonilnika; to ureja namenski native flight guard.
- JPEG čas vključuje ukaz/pripravo/prenos. Video čas je branje računalniškega
  predpomnilnika. Noben ni timestamp ekspozicije; ne primerjaj ju kot enako latenco.
- `capture_metadata.csv` ostaja združljiv s prejšnjimi sejami; speed testi imajo
  lastni measurements.csv. Nedokončana seja ohrani že shranjene rezultate.

## Native diagnostika

Foto ukaz 0x0030; kakovost 0x0037/type0x68/payload1=high,0=low. Učinek kakovosti
potrjujejo kvantizacijske tabele, ne samo uspešno pošiljanje. Po timeoutu je nadaljnji
foto zajem v isti seji prepovedan zaradi nevarnosti zamenjave pozne datoteke.

PhotoCaptureTimeout/PhotoConnectionTimeout sta TimeoutError s slovarjem diagnostics.
Beležijo objavo datoteke, fragmente/podvojitve, čase, telemetrijo, sprejemno nit,
odklop ter povezane odgovore command/sequence. Ujemajoč odgovor payload00 nima
potrjenega pomena uspeha. Parser lahko za 0x0030 vrne False kljub prejetemu odgovoru;
korelacija zato ni vezana na parser_accepted=True. Opazovanje ni validacija CRC/UDP peer.

Zaključek: final data ACK 0x0063/flag1, FILE_COMPLETE 0x0064, nato EVENT_FILE_RECEIVED.
Zadnji pošiljki sta v previous_file_completion; send_result ni dokaz dostave.
ACK in sestavljanje fragmentov se ne spreminjata na podlagi hipotez.
FILE_SIZE payload00 je znan dodaten kratek paket; opozorilo samo ne pomeni odpovedi.
Časi adapterja uporabljajo perf_counter_ns; write/close brez fsync lahko meri OS cache.
Neznani podatki so null; duplikati niso meritev celotne izgube radijskih paketov.

TelloPy int16 helper je imel napako pri neničelnem visokem bajtu; adapter dekodira
ustrezne besede iz istega raw FLIGHT_MSG. Enota height ni dokončno kalibrirana.
Photo-only backend preskoči video nit in ob cleanupu join-a receiver; notranje
mangled hooks so vezane na pripeto različico. Ob nadgradnji jih ponovno preveri.

## Wi-Fi

Windows Native WLAN API, shranjen profil ali začasna odprta povezava; brez shranjevanja
gesel. Po asociaciji počaka še na IPv4 pot v Tello podomrežje (odpravljen DHCP race).
Wi-Fi kontekst obda gonilnik. Nepotrjen native pristanek zadrži cleanup in obnovo;
ohrani tudi WLAN ročico in Tello povezavo za operaterjevo ukrepanje. Napaka pri
cleanupu ne prekrije prvotne napake; ob uspešnem delu se napaka cleanup-a sporoči.
postopek je v [VARNOST_LETENJA](VARNOST_LETENJA.md). Prisilno ubit proces ni obvladan.

## Analiza slik

compare_captures.py uporabi lokalne datoteke, brez Wi-Fi. Izbira sej in slik, SIFT,
RANSAC homografija, ROI; overview, contact sheet, aligned_view, detail in summary.json.
Homografija globinske scene je približek. Obe podrobnosti uporabljata Lanczos brez
ostrenja. Tabela povzema seji, vizualni detajl le izbrani par. Kontrast/Laplacian nista
merilo kakovosti rekonstrukcije; ni samodejne zanesljive detekcije pokvarjenih sličic.

## Analiza obletov

`analysis/orbits.py` poveže zajem in krmilni vzorec po istem relativnem
času obleta. RMSE položaja uporabi evklidsko razdaljo do zapisane reference,
RMSE zasuka pa najkrajšo kotno razliko. Oba izračuna uporabita le vzorce z
`tracking_valid=True`. Radialni RMSE iz izbirnega stolpca poroča ločeno.
Pri Janovi referenci iz doseženega kota je odmik od zapisane reference
označen z `reference_basis=measured_angle`.

Najdaljši neveljavni interval se meri od prvega neveljavnega vzorca do
prvega naslednjega veljavnega oziroma do konca zapisa. Delež veljavnih
poz temelji na številu vzorcev. Največji razmik med vzorci je ločena
metrika. Starost poze in razlog zavrnitve ostaneta v izvozu zajemov.
[Oblika vhodnih datotek in izvoz](UPORABA.md#meniji)


## Nadzorovani fizični oblet

[`scripts.flight.physical_orbit`](UPORABA.md#nadzorovani-fizični-oblet) poveže
`video_flight`, `TimedTrajectory` in `_PoseHold`. SDK ostaja v lasti glavne
niti. Nov `prepare_video` teče pred baterijskim preverjanjem in potrditvijo
zadnje poze. `require_landing_confirmation` zadrži povezavo tudi po ACK.
Operator potrdi pristanek znotraj kontekstov gonilnika in Wi-Fi.

| Pogoj | Namen in uporaba |
|---|---|
| 200 vzorcev, 20 cm, −3 cm po X in 15° | Kratek preizkus. Za en krog veljajo čas od zahteve za vzlet, dovoljeni kvader in odmik od valja objekta. |
| 75 mm od reference | Motnja v simulaciji. Pri fizičnem letu se regulacijska napaka beleži in popravlja. |
| 20 mm, 3°, okno ±200 ms | Merila sintetičnega izbora. Fizični zajem beleži vse opažene sličice neodvisno od napake. |
| Upočasnitev do mirovanja pri 22 mm | Izbirni adaptivni model v simulaciji. Fizična časovna referenca se ustavi ob obnovi sledenja. |
| Polna vrsta | V primerjalni simulaciji prekine poskus. Pri fizičnem zajemu štejemo izpuščene zapise in ohranimo druge tokove. |
| Vsi pogledi in vse poze | Merilo popolnosti simulacije. Redka rekonstrukcija potrebuje vsaj tri slike in lahko uporabi tudi slike brez poze. |

Prvi del je radialni prihod, drugi tetive po 3° z usklajenim zasukom navznoter, po en krog na višino
(`orbit_path.ring_waypoints`). `AdaptiveSpeed` pri izboljšani strategiji množi hitrost reference z najslabšo od treh
mehkih pripadnosti (napaka položaja 4–10 cm, zasuk 3–8°, relativna ostrina), z dolnjo mejo, ki še pusti dovolj časa do roka.
Hitrost je omejena tudi z zasukom. Vodoravno hitrost preverimo z rešitvijo
lokalne matrike ali Janovega modela za tangento vzdolž osi Z telesa pri RC ±10.
Vir zapišemo v `response_source`. Omejitev ne
napoveduje dejanskega odziva pri zavijanju. UD in yaw ostajata oceni modela.
Območje, izguba obvladljivosti in ročni posegi so opisani v
[varnostnem pregledu](VARNOST_LETENJA.md#nadzor-enega-kroga-sdk).

`OrbitRecording` v ločenih nitih prazni NatNet medpomnilnik, vrsto za
12 sličic in vrsto za 4096 vrstic dnevnika. Zapisuje posamične JPEG iz
dekodiranega videa s kakovostjo 95. Končno ime dobi šele zapisana slika.
Sličice imajo zaporedje opazovanja in lokalni monotoni čas. Števci zajamejo
izgube od opazovanja dalje. Izgub pred dekoderjem iz njih ni mogoče izpeljati.
`rc.csv` meri začetke in konce klicev povratne zanke, brez zaključnih
nevtralnih ukazov in brez potrditve dostave. `flight.csv` zapisuje referenco,
izmerjeno pozo, napake, telemetrijo in stanje ob vsakem koraku. Surov zapis
`poses.csv` ohrani tudi neveljavne meritve. Na disk se čaka po pristanku.

`scripts.reconstruction.analyze_physical_orbit` izračuna odviti azimut telesa med kroženjem.
`orbit_completed` pomeni najmanj 360° neto izmerjenega zasuka položaja okoli
objekta v načrtovani smeri. `reference_completed` meri samo konec reference.
Pri enakih časih prejema ohrani zadnjo pozo ali neveljavno oviro za interpolacijo.
Vsaka sličica dobi natanko eno odločitev v `views.csv`: poškodovana, dvojnik, zunaj vodenja, predmet zunaj kadra,
slaba osvetlitev, premalo značilk, neostra glede na sosede, odvečna ali izbrana. Ostrina je Laplaceov odziv, deljen s kontrastom v
območju predmeta, zato svetloba nanjo ne vpliva. Na vsak korak 5° in višino 10 cm ostane najostrejša; pri kratkem loku se korak
zmanjša, da ima COLMAP dovolj prekrivanja. `missing_views` našteje azimute za ponovni zajem. Pokritost je 360° minus
največja vrzel med izbranimi azimuti. Ostrina in število slik ne zagotavljata
uspešne registracije. COLMAP posebej vrne registrirane slike, točke in napako
reprojekcije. Brez kalibracije ne izvažamo domnevno metričnih poz kamere.

## Rekonstrukcija

`process_orbit` vodi faze in njihovo ponovno uporabo, `reconstruct` izvede eno fazo. Vsi rezultati so v `reconstruction/quality.json`.

- **Kalibracija** (`calibration.json`): notranji parametri OPENCV, `translation_body_m`, `quaternion_body_from_camera_xyzw`,
  `relative_delay_seconds` in ura (`pose_clock`), na kateri zamik velja. Faza `sync` uporabi isto uro. Druga identiteta telesa je zavrnjena.
- **COLMAP** uporablja samo slike in izmerjene notranje parametre; do 120 slik primerja vse pare, nad tem sosede po krogu. Poze OptiTracka
  vstopijo šele v `align` (Sim(3)), zato je ostanek poravnave neodvisna kontrola ([primerjava](lab/2026-12-22_simulacije_in_rekonstrukcija.md)).
- **Združene seje** (`merge_sessions`) imajo skupno časovno os s premorom 1 s, prek katerega se poze ne interpolirajo. Razlika med uro
  sprejema in izvorno uro je v vseh delih enaka, zato velja ista kalibracija.
- **Mreža:** `mesh_methods` izbere postopek; vsi zapišejo `mesh.ply` v koordinatah COLMAP. `stereo_dense` (rektificirani pari, SGBM, preverjanje med
  pogledi) in `gaussian_2dgs` (globina iz izrisanih Gaussov) uporabljata isto zlivanje `surface_fusion` (TSDF v izrezu). Voksel je poln brez meritve samo,
  če ga zakrivata vsaj dva pogleda in ga noben ne vidi praznega.
- **Izvoz** (`offline_mesh`, `texture`): izrez, največja povezana površina, zaprtje lukenj, poenostavitev, tekstura iz fotografij, CoACD konveksni deli, MJCF
  statičnega telesa brez izmišljene mase. `validate` preveri mere, položaj in stik kroglice.
- **Maske** predmeta za COLMAP niso uporabljene: ozadje s teksturo pomaga registraciji, predmet pa se loči z metričnim izrezom.

## Offline integracija obleta in zajema

Glavna [vstopna točka](UPORABA.md#načrt-poti-in-simulacija)
`scripts.simulation.acquire_orbit` uporabi obstoječe bralnike YAML in preveri še
`simulation`, čas za pot z umirjanjem, simulirano baterijo in zaporedje
faz rekonstrukcije. Izhodna mapa mora biti nova. Zapisovalnik pred krmiljenjem
odpre vse tabele, izvajalnik pa zapiše nastavitve poskusa brez podatkov Wi-Fi.
Simulacija se začne v lebdenju na prvi točki. Vzlet, spust in stik s tlemi niso
modelirani. Obdelava LAND v dosegljivem simuliranem SDK zaključi stanje leta.
Pri izgubi zveze se zahteva in izid vodita ločeno. Fizičnega izvajalnika ni.

`scripts.simulation.orbit_simulation` objavlja sintetične meritve telesa iz YAML in
odgovore SDK v pomnilniku. `RecoveryWatchdog` in `RecoveryTracking` preverita
povezavi, svežino, kontinuiteto in odmik pod 75 mm od trenutno aktivne
reference. To je simulacijska meja. Omejitev RC je ±10. Ob HOLD se čas poti
ustavi. Ob obnovi se regulator in po potrebi `AdaptiveProgress` inicializirata
na ohranjeni fazi. Rok velja od začetka simulacije. Le oddani RC ukazi
vplivajo na skupni model `evaluate_tracking.FlightDynamics`.

V koraku virtualne ure 50 ms teče izris RGB 320 × 240 v svoji niti sočasno
z regulatorjem. Projekcija vidnih stranic teksturiranega kvadra uporablja
pravi simulirani položaj in zasuk, goriščnico 235 px in optično os +X telesa.
Os kamere desno kaže v +Z, navzdol v −Y. Poza za regulacijo in izbor ima
šum. Kamera in OptiTrack imata isti trenutek meritve brez zakasnitve.
`VideoSession` obdela sličico v zapisovalni niti. Ura napreduje šele po
dokončanju delovnih nalog koraka. To zagotovi enake pogoje ne glede na
razporejanje niti. Ločen benchmark s pravo uro je bil odstranjen v 0.2.0 (zgodovina gita).

Izhod iz konteksta watchdoga zahteva LAND pred zapiranjem kamere in
zapisovalnika, tudi ob izjemi. Po zaprtju `compare_orbits` prebere
`flight.csv` in `capture_metadata.csv`, `write_trajectory` pripravi 3D graf,
`reconstruct sync` pa preveri shranjene slike. Pri vsaj treh slikah se
zahtevane dodatne faze lahko začnejo tudi po nedokončani poti.
`acquired` ostane strogo merilo popolnosti simuliranega zajema.

### Ločen geometrijski preizkus

`TimedTrajectory.waypoint_times` poda čas vsake vhodne točke po
inverziji profila pospeševanja in zaviranja. `scripts.simulation.evaluate_tracking.simulate`
lahko prek opcijskega observerja izpostavi čas regulacije, referenco,
vzorec poze in izračunani RC brez spremembe dinamike simulatorja.

`scripts.simulation.simulate_orbit` uporabi ta observer za beleženje
`flight.csv`, časovno omejeno izbiro svežih poz, zapis
`capture_metadata.csv` in generiranje označenih sintetičnih slik.
Vsak načrtovani pogled ima izid; zajema ne ponavlja na istem vzorcu.
Po izgubi sledenja so zajemi blokirani do treh zaporednih svežih poz.
Datoteke so pod `data/simulated_orbits/` in ločene od fizičnih sej.
To je offline integracija, ne fizični izvajalnik leta ali kalibracija
časovnega odmika kamere.


## Video in časovno povezovanje poz

`capture/video_sync.py:VideoFrameSampler` v ločeni niti opazuje že odprt
RGB reader, hrani eno kopirano sličico ter lokalni monotoni čas opazovanja.
Pred zaprtjem readerja ustavi in združi worker. Identiteta objekta je
indikator nove dekodirane sličice, ne dokaz sveže ekspozicije. Branje
`latest()` ne čaka na dekodiranje ali disk. Izbirni `on_frame` v niti
samplerja odda kopijo opazovanja v vrsto za zapis.

`TelloDriver.video_flight(before_takeoff=...)` pripravi SDK video in vrne
pasivni sampler znotraj obstoječega varovanega leta. Lastnik kliče
`rc_feedback` in vse ukaze SDK. Gnezdenje `camera()` in `flight()` ostaja
blokirano. Izhod najprej izvede postopek pristanka. Ob nepotrjenem pristanku
se ustavljanje samplerja zahteva brez čakanja. Čakanje na nit in streamoff
se odložita do `confirm_sdk_landed()`. Samodejno ponovno povezovanje ostaja
simulirano. Zataknjen bralnik lahko po pristanku zadrži zapiranje.

`scripts.simulation.video_session` sprejme do štiri čakajoče korake s surovimi pozami
in po eno novo sličico. Polna vrsta ali napaka zapisovalnika prekine poskus.
Watchdog zahteva LAND pred čakanjem na video in disk. Zapisovalnik zahteva
dva zaporedna dovoljena koraka, sličico v tem intervalu, starost do 100 ms
ob izboru in ujemanje po PoseTimeline. Napredek interpolira v času poze.
Prvi pogled v oknu ±0,20 s z napakama do 2 cm in 3° zahteva še kontrast
vsaj 10 in povprečni absolutni odziv Laplaceovega filtra vsaj 1.
To so poskusni pragovi za sintetični vir. Zapis že izbrane slike se lahko
konča med HOLD. Kalibracija simulacije uporablja ničelno zakasnitev,
ničelni odmik in enotski kvaternion. Vse niti uporabljajo isti perf_counter.

`PoseTimeline` poišče sosednja vzorca, linearno interpolira položaj in
uporabi SLERP kvaterniona xyzw. Čas je čas opazovanja slike minus izrecno
podana relativna zakasnitev. Ne ekstrapolira ali interpolira prek
neveljavnih poz, sprememb telesa/seje ali predolgega intervala.
`camera_pose` sestavi T_world_body @ T_body_camera z izrecno podanimi
ekstrinzičnimi parametri; rezultat je camera-to-world v metrih.

V četrtkovem measurements.csv je 1680/3601 zaporednih lokalnih intervalov
enakih nič, medtem ko so izvorni intervali 8,333 ms. Offline skripta
lahko uporabi izvorni čas z mediano časovne razlike, vendar je to
približna preslikava, ne meritev zakasnitve ali drifta. Preverjanje na
`data/lab/measurements.csv` z zamikom 0,10 s je uporabilo 900 umetnih
časov slik `t0 + i/30 + 0.10` za i od 0 do 899. Pri začetku na prvem
času prejema (2590,171 s) se je povezalo 834 poz, največji interval je
bil 8,333 ms. Pri začetku na prvem preslikanem izvornem času
(2590,175 s) je bilo 835 neposrednih ujemanj. Mediana odmika ur je
361,416667 s. Tudi pri preslikavi mora čas prejema ostati nepadajoč.
Rezultat ne potrjuje sinhronizacije fizičnih slik.


## Pasivno snemanje za identifikacijo

`storage/calibration.py:record_calibration` ločeno pripravi
`measurements.csv`, `commands.csv` in `recording.json`. Pose prejema iz
obstoječega NatNet medpomnilnika v eni niti in jih sproti zapisuje.
RC časovni callback SDK hrani največ 200 zapisov privzeto in jih zapiše
ob zaključku, tudi ob obravnavani napaki. Ne dodaja ukazov, ne odpira
transporta in ne spreminja omejitev. `on_dispatch_timed` je opcijski;
obstoječi dvoparametrski callback ostaja. Zabeleži se le klic
`send_rc_control` po uspešni validaciji ukaza, ne zavrnjeni ukazi
in ne zaključni samodejni ukazi. Povratek iz SDK ni dokaz UDP pošiljke
ali prejema. Recorder ni neodvisni watchdog; fizični runner mora
ohraniti lastna varovala. Ob prisilni ustavitvi se RC medpomnilnik lahko
izgubi. Namenska fizična kalibracija ostaja odprta.

Sintetični test poveže dejanski SDK adapter z lažnim backendom, lažni
NatNet, oba CSV izvoza in offline identifikator. Jedro preizkusa pred
vzletom počaka na prvo zapisano pozo. Med preizkusom preverja tudi
starost zadnje zapisane poze, veljavnost, vrstni red okvirjev ter telo
in sejo. Zapisovalnik ima enega porabnika vrste in enega pisca ukazov.
