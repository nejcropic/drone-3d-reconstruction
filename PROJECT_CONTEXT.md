# Trenutno stanje projekta

Posodobljeno: 28. november 2026. Kratek vstopni dokument za nadaljevanje dela.
Navodila uporabe so v [README](README.md), pravila dela v [AGENTS](AGENTS.md).

## Cilj in trenutna faza

Tello + OptiTrack → zajem statičnega objekta → COLMAP/Gaussian splatting →
metrična vizualna in trkovna geometrija za MuJoCo.

Pripravljena je modularna knjižnica za krmiljenje, zajem in offline analizo.
Pasivni sprejem poz iz OptiTracka je laboratorijsko preverjen. Zanesljiv samostojen oblet
in rekonstrukcija iz naših podatkov še nista potrjena.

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
- Premikanje kadra je vidno. Brez zunanje reference nimamo potrjene metrične
  napake položaja ali dovolj zanesljivega držanja točke za načrtovan oblet.

## Preberi samo dokument za trenutno nalogo

| Naloga | Dokument |
|---|---|
| API, moduli, protokoli, CSV in pomen nastavitev | [Arhitektura](docs/context/ARHITEKTURA.md) |
| Spremembe leta, pristanka, watchdoga ali cleanupa | **[Varnost letenja in incident](docs/context/VARNOST_LETENJA.md)** |
| Dokazi kakovosti, hitrosti, timeoutov in poti sej | [Meritve](docs/context/MERITVE.md) |
| Janova rešitev, koordinatni sistem in vprašanja mentorju | [Pregled izhodišča](docs/PREGLED_IZHODISCA.md) |
| Izvorna navodila paketa | [Začni tukaj](docs/00_ZACNI_TUKAJ_NEJC.md) |

## Naslednji koraki

1. Geometrijo osnovnega obleta je mogoče načrtovati v svetovnih koordinatah Motive
   (vodoravna ravnina XZ, višina Y). Pred povezavo z vodenjem potrditi preslikavo
   vodoravnih smeri glede na zasuk drona, veljavnost poz in odmik kamere od TELLO_RB.
2. Zapisovati položaj/orientacijo skupaj z zahtevami zajema; ekspozicijskega časa
   ne poznamo natančno. Urediti beleženje celotnega pristanka po foto napaki.
3. Obravnavati JPEG timeout. Potrditi preslikavo in varnostni postopek za
   nadzorovano držanje položaja, nato laboratorijsko preveriti držanje in oblet.
4. Primerjati photo/video_frame z dejansko rekonstrukcijo istega statičnega objekta;
   nato prilagodljivo vodenje/izbor slik, več višin, mreža, merilo in MuJoCo.

Seminar zahteva vsaj3 osnovne in3 izboljšane ponovitve na statičnem objektu,
primerjavo časa/slik/rekonstrukcije, članek4 strani, PPTX in video do2min.
Janov baseline:150 slik, zaključen oblet19.428s; FAIL je ocena Y/yaw meril,
ne nedokončan let. Končni naučeni checkpoint in uporabna mreža nista priložena.

## Stalne omejitve

Javni API je hardware/tello.py:TelloDriver; en protokol na sejo, po menjavi ponovni
vklop drona. Config vrednosti so uporabnikove (SSID TELLO-999B4A, ključ min_baterry).
Pred posegi v let preberi varnostni dokument; ACK ni dokaz fizičnega pristanka.
Testi pytest so simulirani, razen izrecno opisanih strojnih dokazov.
Ohrani _old/, data/, izvorne dokumente, .venv/.uv-cache in uporabnikove premike.

Ta dokument naj ostane kratek. Vsebinske ugotovitve popravljaj v ustreznem
podrobnem dokumentu; ne pripenjaj kronoloških dnevnikov in zastarelih števil testov.
