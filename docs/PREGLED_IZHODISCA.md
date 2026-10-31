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
lege kamer iz slik. NatNet shutdown ima znano tekmo med zapiranjem vtičnice in
keep-alive nitjo; oznake različice 2.9.0 v kodi 2.9.1 so tehnični dolg.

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
