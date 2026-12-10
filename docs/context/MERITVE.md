# Potrjene meritve zajema

Posodobljeno: 1. 11. 2026. To je izbor odločilnih rezultatov, ne dnevnik vsakega testa.
Izvorni CSV/JSON/slike ostajajo v data/. Uporaba skript je v [navodilih](../UPORABA.md).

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
od kamere. Samodejno vodenje in povezava z zajemom še nista preverjena.
