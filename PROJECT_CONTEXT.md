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
- src/drone_capture/hardware/tello.py: en javni TelloDriver s sestavljenima
  notranjima adapterjema \_sdk.py in \_photo.py. models.py vsebuje RC in validacijo.
- config.py: varno branje YAML in validacija. load_drone_config vrne argumente
  javnega gonilnika. min_baterry v YAML je zgodovinsko ime, Python je min_battery.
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

## Zadnja diagnostika in popravek serijskega zajema

- Pri pregledu novih serij se je izkazalo, da statistika išče samo korenski
  capture_metrics.csv, serije pa pišejo capture_metadata.csv v podmape. Ni bilo
  testov za serije. Manjkajoče stare datoteke niso bile obnovljene ali izmišljene.
- Ponovljena je bila prava Wi-Fi napaka: Windows potrdi SSID pred DHCP/potjo,
  takojšnji UDP route lookup je vrnil WinError10051. Wi-Fi kontekst sedaj počaka
  na IPv4 v standardnem Tello /24 omrežju (192.168.10.x). Brez tega se native seja
  lahko začne prehitro. Obnovitev prejšnjega Wi-Fi ostaja v finally.
- Pregledana firewall pravila dopuščajo UDP za stari in novi Python3.11.17;
  pravil požarnega zidu nismo spreminjali. Daljši timeout sam ni bil rešitev.
- Po uporabnikovem izklopu/vklopu je raw native handshake na lokalnem UDP9000
  vrnil conn_ack. Nato je TelloDriver + capture_series zajel 1 high fotografijo:
  2592x1936,998813B,4.969s. Shranjeno v data/photos/diagnostic_20261031_191659/
  skupaj s capture_metadata.csv. Domači Wi-Fi Ropic je bil obnovljen.
- Za uporabnikov naslednji preizkus zaženi automate_capture.py neposredno v
  native seji; pred njim ne zaganjaj SDK statusa brez ponovnega vklopa drona.
- Serija preveri count/interval/timeout pred uporabo drona, nikoli ne prepiše
  obstoječe mape, sproti izpisuje napredek in ohrani uspešne datoteke ob napaki.
- capture_statistics.py uporablja questionary.select: uporabnik izbere mapo v
  data/photos, prazne mape so neizbirljive. Podpira oba CSV formata in poti do
  slik računa glede na izbrano mapo. Brez meritev izpiše navodilo; ne meša sej.
- Kontrast in Laplaceov odziv sta opisna indikatorja celotne slike, ne dokaz
  kakovosti rekonstrukcije ali objektna ROI metrika. Ekspozicijski čas ni znan.

## Preverjanje in nadaljnje delo

`uv run --locked pytest -q`:67 testov in 17 subtestov prestane. Novi testi so v
pytest slogu: serije, izbor seje, IPv4 pripravljenost ter pravi pripeti TelloPy
parser/worker nad pomnilniškim transportom brez omrežja. En native loopback
preizkus je bil dodatno uspešen zunaj omejenega sandboxa; testi ne letijo.
V omejenem Windows sandboxu nastavi TEMP/TMP v tmp/pytest za začasne datoteke.

Celotna serija 10 high + 10 low po popravku še čaka uporabnikov preizkus; agent je
preveril le eno fotografijo. Analiza slike iz diagnostične seje je možna prek
izbirnika. Nato sledi primerjava istega objekta pri obeh kakovostih in ROI ocena
ostrine. Skupni let in 5 MP zajem v enem native protokolu ostaja razvojna naloga.
OptiTrack, smeri ukazov in zaprto zanko preverimo šele skupaj v laboratoriju.

AGENTS.md naj ostane kratek. README opisuje trenutno uporabo, ta dokument pa
trenutno stanje in dokaze; zastarele trditve zamenjaj, ne dodajaj protislovnih dopolnil.
