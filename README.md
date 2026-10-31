# Tello za 3D-rekonstrukcijo

Python gonilnik za krmiljenje, videoprikaz in zajem originalnih fotografij Tella.
Trenutno razvijava osnovne funkcije doma; OptiTrack in oblet še nista vključena.
[Stanje projekta in naslednji koraki](PROJECT_CONTEXT.md).

## Zagon

Python 3.11+ in uv. Odvisnosti namesti pred povezavo na Wi-Fi drona:

```powershell
uv sync --locked --python 3.11
uv run --locked python examples/capturing/check_drone_status.py
uv run --locked python examples/drone/drone_camera.py
uv run --locked python examples/capturing/drone_photo.py
uv run --locked python examples/capturing/automate_capture.py
uv run --locked python examples/capturing/capture_statistics.py
```

| Primer | Kaj naredi |
|---|---|
| check_drone_status.py | Povezava, baterija in telemetrija; brez vzleta |
| drone_camera.py | Video; S shrani PNG, Q/Esc zapre; brez vzleta |
| drone_photo.py | ENTER zajame originalni JPEG, Q + ENTER konča; brez vzleta |
| drone_hover.py | Dejanski vzlet, 2 s RC=0, pristanek |
| drone_movement.py | Dejanski vzlet, 1 s majhen premik naprej, pristanek |

Prva tri primera so uporabna za delo na tleh. Uvoz skripte ne odpira omrežnih
povezav. Nastavitve trajanja in RC so na vrhu posameznega primera, brez argv/CLI.

`automate_capture.py` zajame 10 fotografij high in 10 low v novo mapo pod
`data/photos/series_.../`, skupaj z `capture_metadata.csv`; ne vzleti.
`capture_statistics.py` s knjižnico questionary pokaže mape v `data/photos/`.
S puščicami izberi sejo in potrdi z ENTER. Mape brez CSV so označene kot
neizbirljive; Ctrl+C prekliče. Podprta sta `capture_metadata.csv` serijske seje
in starejši `capture_metrics.csv` posameznih zajemov. Analizira samo izbrano mapo,
ne meša vseh sej skupaj. Če ni meritev, izpiše navodilo namesto tracebacka.
Indikatorji kontrasta/robov so opisni; niso dokaz boljše rekonstrukcije.
Čas zajema/prenosa ni čas ekspozicije.

## Skupne nastavitve

Primeri, ki se povezujejo z dronom, berejo korenski `config.yaml`, ne glede na delovno mapo:

```yaml
drone:
  host: "192.168.10.1"
  min_baterry: 50
  camera_quality: 1
  photo_quality: high
wifi:
  enabled: true
  ssid: "TELLO-999B4A"
  timeout_seconds: 20
```

`min_baterry` je ohranjeno ime ključa YAML; Python ga preslika v `min_battery`.
Za prvi vzlet preverimo baterijo. RC kanali so enote SDK: desno, naprej, gor,
zasuk v smeri ure; niso m/s ali osi OptiTrack. Omejitev je privzeto ±20 in do 10 s.

Na Windows primeri samodejno preklopijo na nastavljeni SSID, nato po zaprtju
povezave z dronom obnovijo prejšnji Wi-Fi. Obnova se poskusi tudi ob napaki ali
Ctrl+C. Če so že na Tellu, omrežja ne spreminjajo; če prej niso bili povezani,
se na koncu odklopijo. Prisilno zaprtje procesa ne more izvesti obnove.

Uporabijo shranjeni profil; če ga ni, poskusijo začasno povezavo na odprti Tello.
Za dron z geslom najprej shrani profil v Windows. Če se ime profila razlikuje od
SSID, dodaj `wifi.profile`. Gesel ne beremo ali shranjujemo v projekt.
`wifi.enabled: false` izklopi avtomatiko; na drugih OS omrežje poveži ročno.
Primerov ne zaganjaj istočasno. Ob SDK timeoutu preveri omrežje, VPN, požarni zid
in druge programe, ki uporabljajo isti dron.

## En javni API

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
        print(photo.width, photo.height, photo.transfer_seconds)
```

Po povezavi Wi-Fi program počaka tudi na ustrezen IPv4 naslov in pot v
standardnem omrežju Tella /24 (npr. 192.168.10.x). Sam SSID še ne pomeni,
da je Windows zaključil DHCP.

`TelloDriver` podpira `status()`, `camera()`, `take_photo()`,
`set_camera_quality()`, `set_photo_quality()`, `flight()`, `pulse()` in `land()`.
Povezavo odpre ob prvem klicu metode. Prva uporabljena metoda izbere SDK za status/let/video ali binarni protokol
za originalne fotografije. Menjava protokola v isti seji je blokirana.
Na uporabnikovem dronu je native povezava po SDK timeoutih spet uspela po
izklopu/vklopu. Ob prehodu med SDK in native primeri zato najprej zaključi
program, izklopi/vklopi Tello in nato zaženi drugi primer; pred fotografiranjem
ne zaganjaj SDK statusa. Samodejna menjava ni fizično potrjena.
`with TelloDriver()` sam ne pošlje nobenega ukaza. Wi-Fi upravljajo primeri z
zunanjim kontekstom `drone_wifi`, zato se najprej konča delo z dronom.

Polne fotografije med aktivnim `flight()` ali `camera()` trenutno niso podprte:
preklop protokola je blokiran. Vzlet in fotografiranje v istem protokolu bosta
ločena naslednja razvojna naloga. Status in ročni premiki v svetu OptiTrack še
niso del zaprte regulacijske zanke. API uporablja en lastnik v eni niti.

## Kakovost in podatki

Originalni JPEG-i so potrjeno 2592 × 1936 (~5 MP). `photo_quality` podpira
`high` in `low`: spremeni JPEG kompresijo na dronu, ne ločljivosti. Prejete bajte
shranimo nespremenjene. Primer izpiše velikost in čas prenosa ter zapiše metrike
v `data/photos/capture_metrics.csv`; čas ni čas ekspozicije. Za primerjavo naj
ostanejo motiv, razdalja in svetloba enaki.

Videotok je na tem dronu 960 × 720; začetnih 400 × 300 je placeholder knjižnice.
PNG-i iz videa so v `data/camera/`, originalni JPEG-i v `data/photos/`.
`camera_quality` zahteva 5/4/3/2/1 Mbit/s pri stopnjah 1/2/3/4/5, vendar ga
uporabnikov firmware zavrne. To opozorilo ne prepreči videa; nastavitev tam
nima učinka. Kamera prav tako zavrne `setresolution`; tega ukaza ne pošiljamo.

TelloPy ob zajemu lahko izpiše `file size: payload too small: 00` za dodaten
kratek paket. Pri dosedanjih zajemih so celotne fotografije uspešno prispele.
Po timeoutu fotografiranja odpri novo povezavo. Izhod počaka na sprejemno nit
(do 3 s); video niti pri originalnih fotografijah ne potrebujemo.

## Struktura in preverjanje

- `src/drone_capture/hardware/tello.py`: edini javni gonilnik.
- `hardware/_sdk.py`, `hardware/_photo.py`: notranja protokolna adapterja.
- `hardware/wifi.py`, `config.py`, `models.py`: Wi-Fi, nastavitve in RC vrednosti.
- `examples/capturing/`: status, fotografije, serije in statistika.
- `examples/drone/`: hover, premik in video; `tests/`: testi brez drona.
- `_old/`: nespremenjeno Janovo izhodišče in meritve.
- `docs/`: pregled izhodišča in izvirna navodila mentorja.
- `data/`: lokalni zajemi, izključeni iz Gita; ohrani jih.

```powershell
uv run --locked pytest -q
uv run --locked python scripts/analyze_baseline.py
```

Analiza Janovega zajema ustvari rezultate v `tmp/review/baseline/`. Obstoječi
izvirniki se ne spreminjajo. Rekonstrukcijsko CUDA okolje ostaja ločeno.
Fizično potrjeno stanje in omejitve so zapisani v `PROJECT_CONTEXT.md`.

Viri: [DJITelloPy](https://github.com/damiafuentes/DJITelloPy),
[TelloPy](https://github.com/hanyazou/TelloPy),
[JPEG ukaz aTello](https://github.com/Kragrathea/TelloLib/blob/master/TelloLib/Tello.cs),
[SDK 2.0](https://dl-cdn.ryzerobotics.com/downloads/Tello/Tello%20SDK%202.0%20User%20Guide.pdf).


## Odpravljena regresija zajema

Po uporabnikovem ponovnem vklopu drona je agent preveril native handshake in
zajem ene fotografije prek TelloDriver + capture_series:2592x1936,998813bajtov,
4,97s, shranjeno v novo `data/photos/diagnostic_20261031_191659/` mapo, z metapodatki.
Ni bil poslan vzlet ali premik; domači Wi-Fi je bil obnovljen. Celotno serijo20
fotografij naj uporabnik ponovi z automate_capture.py. `drone_phoot.py` je napačno
ime datoteke; Q je ukaz znotraj photo primera, ne v ukazni vrstici Windows.
