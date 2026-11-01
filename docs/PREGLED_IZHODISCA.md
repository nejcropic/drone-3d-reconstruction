# Pregled gradiva in priprava na sestanek

Pregled 31. 10. 2026: opis seminarja, začetna navodila iz naknadno dodanega ZIP-a,
README, štirje HANDOFF dokumenti, rekonstrukcijska navodila, struktura in ključne
poti sedmih Python datotek, vsi JPEG-i in metapodatki, dnevniki, konfiguracije,
glave COLMAP/PLY in profil Motive. To je statični pregled in analiza podatkov;
letenje, Motive in ponovno učenje modela niso bili izvedeni.

## Podatkovni tok in preverjene posebnosti

Motive pošilja po NatNet položaj `(x,y,z)`, kvaternion `(qx,qy,qz,qw)` in veljavnost
togega telesa. `NatNetClient` uporablja sprejemne niti; callback regulatorja izbere
RB ID 1, preverja veljavnost in končnost meritev ter skoke. Y je navpična os,
horizontalna ravnina je XZ. Preverjena stara postavitev je loopback
`127.0.0.1`/unicast. Priloženi Motive XML je profil prejšnje postavitve, ne dokaz
trenutne kalibracije laboratorija.

## Pasivni NatNet sprejemnik v projektu

Izvor za modularizacijo je Janov `_old/KODA/tello_pose_test.py` in
`pose_acceptance_test.py`, ki uporabljata NaturalPointov vzorčni
`NatNetClient.py` ter `MoCapData.py`/`DataDescriptions.py`. Odjemalec pod
`src/drone_capture/hardware/_vendor/natnet/` je zasebna izolirana kopija teh treh
datotek z ohranjenimi Apache-2.0 glavami; `_old/` je nespremenjen. Vzorec ni
nameščena Python knjižnica z določeno semantično različico: koda NAT_CONNECT
pošlje z različico 4.1, nato iz odgovora prebere zmožnosti strežnika in izbere
bitstream. V zgodovinskih dnevnikih sta bila strežnik Motive 2.3.7 ter NatNet
4.1/3.1; laboratorijsko je treba ponovno preveriti dejansko različico.

Janov dejanski rigid-body callback je štiri argumente:
`(rigid_body_id, position, rotation, tracking_valid)`. Parser razčleni položaj
kot tri little-endian float vrednosti in kvaternion kot štiri float vrednosti
`(qx,qy,qz,qw)`, brez pretvorbe. Motiveov `Y` je navpična os, `X/Z` sta
vodoravni osi. Položaj je v metrih. Pri NatNet 2.6+ parser `tracking_valid`
prebere iz bita 0 parametra rigid-body; pri starejšem bitstreamu ga ta vzorec
privzeto pusti false. `new_frame_listener` poda slovar z `frame_number` in
`timestamp`; frame timestamp je virski čas Motive/NatNet, ne čas ekspozicije
slike. Lokalna starost se meri z `time.monotonic()` ob callbacku. Mid-exposure
polje, ki je na voljo v nekaterih novejših bitstreamih, ta adapter namenoma ne
razlaga kot poravnano ekspozicijo zajete slike.

Javni `OptiTrackDriver` v `hardware/optitrack.py` je pasiven in ne uvaža
TelloDriverja. Konstrukcija ne odpira socketov; povezava se začne z `connect()`
ali `with`. Stanje poze loči `no_data`, `tracking_invalid`, `stale` in `valid`.
Neveljaven okvir ali okvir brez izbranega RB ne prepiše skrito zadnje veljavne
poze: dejanski vzorec in razlog ostaneta vidna. Podvojeni frame-i se izpustijo,
ponastavitev številke ali virskega časa ustvari novo generacijo toka. CSV se
flush-a po vsakem okvirju, zato Ctrl+C ohrani že zapisane vrstice.

Zgodovinska nastavitev `_old/HANDOFF/01_HANDOFF_REGULATOR_DRONE.md` je bila
Motive na istem računalniku, `127.0.0.1`, unicast in RB ID 1 (`TELLO_RB`). To
ni privzeta predpostavka za ločen računalnik. V konfiguraciji določi dejanski
IP strežnika Motive in IP lokalnega vmesnika Python računalnika. NatNet sample
uporablja command UDP port 1510. Data port 1511 se veže pri multicast; njegov
unicast način v izvorni kodi veže ephemeral port. Multicast skupina je
`239.255.42.99`. Motive streaming mode, firewall, lokalni IP, RB ID in multicast
group morajo ustrezati izbrani postavitvi.

Priloženi profil `_old/MOTIVE_OPTITRACK/Maska_zadnja_2026-08-24.motive` ima
`Streaming=true`, `StreamRigidBodies=true`, `UpAxis=1`, `LocalInterface=16777343`
(loopback IPv4, shranjen kot celoštevilska vrednost) in
`BroadcastInsteadOfMulticast=false`. To je zgodovinski profil, ne dokaz trenutnih
nastavitev ali aktivnega prenosa; način se razlikuje od zgodovinsko opisanega
unicast preizkusa. `UpAxis=1` tukaj namenoma ne interpretiramo brez preverjanja
v Motive UI.

Simulirani testi pokrijejo parser/callback, statusne primere, reset/duplikate,
cleanup in ohranitev CSV vrstic. Do prvega laboratorijskega priklopa ni potrjeno,
da se nastavitev, RB ID, osi, enote, kakovost veljavnosti ali frekvenca ujemajo
s trenutno postavitvijo. Rigid-body poza ni poza optičnega središča kamere;
transformacije v Tello ali kamero ne izvajamo.

Regulator teče pri 20 Hz. Hitrost oceni iz razlik položaja in jo nizkoprepustno
filtrira (XZ 0,20 s; Y 0,10 s). Uporablja PD za XZ, PD za Y z asimetrično
preslikavo navzgor/navzdol 170/200 in yaw PD s predkrmiljenjem kotne hitrosti.
Horizontalne zahteve pretvori v RC prek empirične matrike, zasukane z izmerjenim
yaw; osi sveta niso neposredno kanali Tella.

Pomembne konstante iz baseline:

- `LR_COLUMN=(-0.000733,+0.001878)`, `FB_COLUMN=(+0.001707,+0.000238)`.
- Yaw konvencija nosu: 0° proti +X, pozitiven yaw proti -Z.
- Empirični yaw odziv približno **-0,380 °/s na RC**; predznaka ne spreminjaj po občutku.
- Sveža poza do 80 ms, kratek izpad približno 60 ms, timeout 200 ms.
- Vključene so omejitve prostora/višine/časa, preverjanje baterije in recovery Y.

Ob začetku zajame stabilno talno referenco, po vzletu stabilno zračno referenco,
poravna smer in začne oblet. Krožnica uporablja trenutni dejanski polarni kot:
PD popravlja predvsem radialno odstopanje, tangencialna komponenta pa poganja
oblet. Zato `path_error` ni napaka časovno predpisane faze trajektorije.

Zajem uporablja dejanski kot napredka: 150 slotov vsakih 2,4°. Ob več preskočenih
slotih v enem ciklu shrani le eno sličico in ostale označi kot manjkajoče. Med letom
kopira v RAM (~297 MiB za vseh 150 nekompresiranih slik); JPEG-e in metapodatke
zapiše po pristanku. Pri pisanju je pretvorba RGB->BGR že implementirana.
Metadata vsebuje položaj, yaw, kot, čase, pose age, napake in poslane RC ukaze;
CSV leta vsebuje 386 kontrolnih ciklov in referenčne ter izmerjene veličine.

Poza markerjev ni kalibrirana poza optičnega središča kamere. Čas branja zadnjega
video framea ni dokazana ekspozicijska časovna oznaka. Za zdaj naj COLMAP oceni
lege kamer iz slik. Stari NatNet sample ima znano tekmo med zapiranjem vtičnice
in keep-alive nitjo; zasebni fork pred cleanupom ustavi in združi niti z omejenim
receive timeoutom. To je preverjeno samo v simulaciji. Oznake različice 2.9.0 v
kodi 2.9.1 so ločen tehnični dolg.

## Ponovno preverjeni rezultati

`scripts/analyze_baseline.py` ustvari `tmp/review/baseline/report.json`,
`image_quality.csv` in `contact_sheet.jpg`. Numerične vrednosti spodaj izhajajo iz
tega preverjanja in priloženega JSON povzetka, ne iz novega leta.

| Podatek | Vrednost |
|---|---:|
| JPEG-i, uspešno dekodirani | 150/150 |
| Ločljivost vseh slik | 960 × 720 |
| Bajtno enaki JPEG-i | 0 |
| Metapodatki / kontrolni CSV zapisi | 150 / 386 |
| Napredek obleta / aktivni čas | 360,255° / 19,428 s |
| Polmer | 0,50 m |
| Radialna napaka RMS / največ | 15,369 / 29,239 mm |
| Višinska napaka RMS / največ | 28,461 / 52,960 mm |
| Yaw napaka RMS / največ | 11,528° / 17,241° |
| Dejanski kotni razmik slik min / mediana / max | 1,702° / 2,352° / 3,460° |
| Čas med zajemi min / mediana / max | 0,100 / 0,101 / 1,058 s |
| Starost poze ob zajemu, mediana / max | 3,802 / 9,055 ms |
| COLMAP kamere / slike / točke | 1 / 150 / 21.599 |

`flight_result=COMPLETED`, vseh 150 slik je zapisanih in ni zgrešenih slotov.
`result=FAIL` in `CIRCLE_COMPLETE_NEEDS_TUNING` označujeta neizpolnjena merila
višine/yaw, vključno z enim višinskim recovery dogodkom. To ni nedokončan oblet.
Radialni in Y RMS sta bila ponovno izračunana iz CSV in se ujemata s povzetkom.

Povprečna dejanska hitrost napredka je približno 18,54°/s; nazivna nastavitev 8°/s
ne predstavlja dejanske hitrosti. Časovna razporeditev slik zaradi rampanja in
spremenljive hitrosti ni enakomerna, čeprav je kotna pokritost dobra.

## Kaj pokažejo slike

Vizualno sem pregledal kontaktni list dvanajstih pogledov po približno 30° in
podrobneje sliko #73 pri 173°. Vidni so laboratorij, miza s prometno podlogo,
omare, okna, oprema in oseba v delu obleta. Ni jasno ločenega predmeta, ki bi
ves čas zapolnjeval osrednji del slike. Sprednji rob mize je pogosto pri spodnjem
robu kadra, velik del značilnic pripada ozadju. Predmet in višino kamere je treba
izbrati za novi poskus; iz tega dataseta ne moremo potrditi popolnosti površine
poljubnega samostojnega objekta. Kamera nima gimbala za neodvisno nagibanje.

Ostrina in svetlost se spreminjata. Varianca Laplaciana celotne slike je
63,4–319,8 (mediana 135,2), povprečna sivina 70,6–123,4. Osrednja polovica širine
in višine ima najmanjšo varianco okoli 166–176°; pri #73 je 19,4 proti 113,3 za
celotno sliko. Tam v centru prevladujejo gladka vrata/omara: nižji rezultat ni
sam po sebi dokaz zameglitve zaradi gibanja. To ponazarja, zakaj globalni prag
ostrine oziroma poljubni centralni izrez ne nadomesti merjenja na dejanskem objektu.

`tello_image_filter.py` kljub staremu imenu »learning template« že implementira
Laplacian, svetlost, deleže temnih/svetlih pik, razvrščanje ter gamma/CLAHE.
Ocene računa globalno in jih ne uporablja za povratno vodenje. Izvirnike ohranja;
za primerjavo rekonstrukcij ne mešaj različnih predobdelav brez dokumentiranja.

## Kaj vsebuje rekonstrukcija in česa ne

- Binarne glave potrjujejo 150 registriranih slik, 150 frameov, 1 rig in 21.599 točk.
- PLY ima 21.599 obarvanih vertexov in nima trikotniških ploskev.
- `transforms.json` vsebuje 150 leg s potmi `images/frame_00001.jpg` itd.; izvirniki
  imajo imena `img_0001_angle_000.0.jpg` itd. Obdelane slike niso priložene.
- `config.yml` je konfiguracija Splatfacto (30.000 iteracij), ne naučen checkpoint.
  Uspešen zaključek treninga je navedba iz predhodne dokumentacije, ne tukaj
  ponovno izveden trening. Reprezentativnih posnetkov končnega viewerja v
  pregledanih datotekah ni, čeprav jih `VSEBINA_PAKETA.md` omenja.
- `dataparser_transforms.json` ima normalizacijski scale približno 0,268146;
  to ni potrjeno metrično merilo objekta.
- Končni mesh, teksture, konveksni deli in MJCF niso priloženi.
- V konfiguracijah so poti do prejšnjega računalnika. `CAPTURE_BASE_DIR` stare
  skripte je ločen od `--output-dir`. Nerfstudio okolje je ločeno od flight okolja.

Za obnovo je bolj pregledna ponovna obdelava originalnih JPEG-ov v novi mapi kot
kopiranje izvoženih transformacij k drugače poimenovanim slikam. Na laboratorijskem
računalniku preverimo model `outputs/capture_20260826_172530/splatfacto/2026-09-02_155116/`.

## Dve smiselni izboljšavi za pozneje

1. Nadrejeno prilagajanje **dejanske** kotne hitrosti glede na radialno napako,
   yaw napako in ostrino na območju objekta. Najprej umeriti hitrost iz meritev,
   nato omejiti spremembe hitrosti; spodnji preverjeni regulator ostane izhodišče.
2. Zajem po doseženem kotu z dodatnim preverjanjem vidnosti, osvetlitve in ostrine
   objekta; zabeležiti manjkajoče poglede in omogočiti ponovni zajem. Število slik
   in več ustreznih višin ovrednotiti, ne predpostaviti, da je 150 optimalno.

Primerjava naj ohrani enake pogoje rekonstrukcije ter skupne izločene testne
poglede. Poročati je treba tudi neuspele poskuse, čas, število uporabnih slik,
registracijo, videz in geometrijo. SSIM zahteva primerljive poravnane poglede;
metrično geometrijo preverimo z dodatnimi dimenzijami, ki niso določale merila.

## Vprašanja in prvi pregled v laboratoriju

1. Kateri konkreten statični objekt bomo rekonstruirali, kako ga postaviti glede
   na nepremično kamero in katere dimenzije lahko izmerimo za merilo in kontrolo?
2. Ali trenutni dron, markerji/RB ID, Motive, osi in omrežna postavitev ustrezajo
   predaji? Katera smer nosu dejansko ustreza yaw=0?
3. Ali sta končni checkpoint in obdelani dataset še na laboratorijskem računalniku?
4. Kakšni so varen volumen, dovoljene višine in način ročne prekinitve?
5. Kaj povzroča razliko med nazivno in dejansko hitrostjo? Je odziv RC ponovljiv
   pri različnih baterijah in osvetlitvi tal?
6. Katero združljivo pot za mrežo bomo uporabili (npr. SuGaR) in kakšno končno
   trkovno geometrijo potrebuje MuJoCo?

Najprej: SDK povezava brez vzleta, veljavna poza in smeri osi, kratek hover in
posamezni majhni RC kanali skupaj z mentorjem. Nato ponovljiv baseline z logom;
šele za tem izboljšave algoritma. Obstoječih meritev in preverjene varnostne logike
ne popravljamo samo zato, da bi rezultat postal PASS.
