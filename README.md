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
| automate_capture.py | Serija po izbranem načinu iz `config.yaml`; brez vzleta ali premikov |
| capture_statistics.py | Rich primerjava ene izbrane seje; podpira oba načina zajema |
| drone_hover.py | Dejanski vzlet, 2 s RC=0, pristanek |
| drone_movement.py | Dejanski vzlet, 1 s majhen premik naprej, pristanek |

Prvi štirje primeri so uporabni za delo na tleh. Uvoz skripte ne odpira omrežnih
povezav. Serijo nastavlja `config.yaml`; trajanje in RC letalnih primerov sta
nastavljena v primerih. Primeri nimajo argv/CLI vmesnika.

`automate_capture.py` bere `capture.mode`, `capture.count` in
`capture.interval_seconds` iz `config.yaml`; vsako serijo shrani v novo mapo z
enotnim `capture_metadata.csv`. `photo` shrani originalni TelloPy JPEG 2592 × 1936
brez ponovnega kodiranja; `video_frame` shrani dejansko RGB sličico iz SDK toka
kot PNG v izvorni ločljivosti (trenutno 960 × 720). Pred video serijo počaka na
nove dekodirane sličice veljavne velikosti in izvede ogrevanje iz konfiguracije.
Med serijo pri vsakem posnetku počaka na nov objekt sličice. Izpiše ločeno trajanje
ogrevanja in celotnega zajema serije. To ne zagotavlja nepoškodovanih slik:
vsebinskega filtra za sive, gladke ali statične prizore ni. Skripta ne vzleti ali
premika drona.

`capture_statistics.py` s `questionary` omogoča izbiro ene mape v `data/photos/`.
Podpira nov CSV obeh načinov in starejša foto CSV-ja, sej ne združuje. Rich izpiše
primerjalno tabelo velikosti, ločljivosti, trajanja zajema ter opisnih indikatorjev
kontrasta in robov. Čas ni ekspozicijski timestamp. Video sličica je lahko že v
predpomnilniku, zato trajanje branja ni neposredno primerljivo s prenosom JPEG-a.

## Skupne nastavitve

Primeri, ki se povezujejo z dronom, berejo korenski `config.yaml`, ne glede na delovno mapo:

```yaml
drone:
  host: "192.168.10.1"
  min_baterry: 50
  camera_quality: 1
  photo_quality: low
capture:
  mode: photo # photo ali video_frame
  count: 10
  interval_seconds: 1.0
  warmup_seconds: 2.0 # ogrevanje video toka pred serijo
  readiness_timeout_seconds: 20.0 # najdaljse cakanje na pripravljen video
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

`photo_quality` (`high`/`low`) nastavi JPEG kompresijo na dronu, ne
ločljivosti. Ta nastavitev ostaja ločena od `capture.mode`; za `video_frame` je zahtevana JPEG
kakovost `not_applicable`. Photo zajem shrani prejete bajte JPEG nespremenjene.
Serija za oba načina piše `capture_metadata.csv`; ročni `drone_photo.py` piše
`capture_metrics.csv`. Zahteva in prihod JPEG-a sta zajeta v trajanju prenosa,
čas ekspozicije ni na voljo.

Videotok je na tem dronu 960 × 720; začetnih 400 × 300 je placeholder knjižnice.
Serijski `video_frame` počaka, da placeholder zamenja dejanska sličica, nato jo
shrani kot PNG brez spreminjanja ločljivosti. Branje lahko vrne že predpomnjeno
sličico, zato trajanja obeh načinov ne primerjamo kot enakovredne meritve prenosa.
Ročni PNG-i iz predogleda so v `data/camera/`, originalni JPEG-i v `data/photos/`.
`camera_quality` zahteva 5/4/3/2/1 Mbit/s pri stopnjah 1/2/3/4/5, vendar ga
uporabnikov firmware zavrne. Ta nastavitev torej ne spremeni videa.

Način `photo` uporablja native TelloPy protokol; `video_frame` uporablja SDK.
Vsak zagon uporabi samo en protokol. Pri menjavi načina zapri program, izklopi in
znova vklopi Tello, nato zaženi primer v drugem načinu. Gonilnik protokola ne
preklaplja samodejno. Wi-Fi kontekst počaka na IPv4 pot do drona in po čiščenju
povezave obnovi prejšnje omrežje.

## Struktura in ponovna uporaba

- `src/drone_capture/models.py`, `validation.py`, `config.py`: podatkovni modeli,
  skupna validacija in YAML nastavitve.
- `capture/`: ponovno uporabne operacije zajema in shranjevanja fotografij/serij.
- `hardware/`: edini javni gonilnik `TelloDriver`, zasebna SDK/native adapterja
  ter Wi-Fi življenjski cikel.
- `storage/`: CSV normalizacija, nalaganje sej/slik in zapis primerjalnih artefaktov.
- `analysis/`: statistika, slikovni kazalniki, SIFT/RANSAC in primerjalne slike;
  ne uporablja izbirnikov ali GUI.
- `ui/`: `questionary`, Rich, izbira ROI in odpiranje izhodne mape.
- `examples/capturing/` in `examples/drone/`: kratke zagonske skripte brez CLI.
- `tests/`: ciljni pytest testi; `_old/`, `docs/` in `data/` ohranjajo izvorne
  dokumente, meritve in uporabnikove posnetke.

Knjižnične funkcije lahko kličeš s potmi in običajnimi argumenti, UI pa po želji
izbere sejo in prikaže rezultat:

```python
from pathlib import Path
from drone_capture.storage import load_capture_session, iter_capture_images
from drone_capture.analysis.statistics import analyze_capture_session

session = load_capture_session(Path("data/photos/series_..."))
statistics = analyze_capture_session(iter_capture_images(session))
```

Za lastno zajemno aplikacijo uporabi `drone_capture.capture.capture_series` z
odprtim `TelloDriver` ter argumenti `mode`, `photo_quality`, `count` in
`interval_seconds`. Wi-Fi kontekst naj obda gonilnik, da se po cleanupu obnovi
prejšnje omrežje. Uvoz knjižnice ne vzpostavlja povezave.

## Preverjanje

Neposredno prizadete teste za zajem, konfiguracijo in analitiko poženi z:

```powershell
uv run --locked pytest -q tests/test_config.py tests/test_capture_series.py tests/test_capture_statistics.py tests/test_capture_comparison.py
```

Ohranjeni projektni viri:

- `_old/`: nespremenjeno Janovo izhodišče in meritve.
- `docs/`: pregled izhodišča in izvirna navodila mentorja.
- `data/`: lokalni zajemi, izključeni iz Gita; ohrani jih.
- `scripts/analyze_baseline.py`: ponovljiva analiza začetnega nabora v `tmp/`.
- `Seminar-IV2627-Simon.pdf`: uradni obseg seminarja.
- `.venv/` in `.uv-cache/`: pripravljeno lokalno okolje in cache.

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


## Primerjava photo in video_frame

1. V `config.yaml` nastavi `capture.mode: photo` ali `capture.mode: video_frame`.
   `capture.count` in `capture.interval_seconds` veljata za oba načina.
2. Zaženi `uv run --locked python examples/capturing/automate_capture.py`.
   Photo shrani originalni JPEG, video_frame pa PNG iz videotoka.
3. Med načinoma zaključi program, izklopi/vklopi Tello in nato zaženi način
   drugega protokola. Program ne preklaplja protokola samodejno.
4. Zaženi `uv run --locked python examples/capturing/capture_statistics.py` in
   izberi mapo posamezne seje. Rich prikaže ločljivost, velikost, trajanje in
   opisne slikovne indikatorje za izbrani način.

Vsaka serija se shrani v novo `data/photos/series_<cas>_<nacin>/` mapo z enotnim
`capture_metadata.csv`. Photo uporablja `photo_quality: low` iz konfiguracije in
shrani originalne bajte JPEG. Video_frame počaka na dejansko sličico ter jo shrani
v izvorni ločljivosti (trenutno 960 × 720). Zahteva/prenos fotografije in branje
sličice sta različni časovni meritvi; sličica je lahko že v predpomnilniku. Nobena
od njiju ni timestamp ekspozicije. Način video_frame v tej seriji že ni fizično
preizkušen.


### Ročni preizkus ogrevanja video toka

1. V `config.yaml` nastavi `capture.mode: video_frame`, `count: 10`, `warmup_seconds: 2.0` in `readiness_timeout_seconds: 20.0`.
2. Poveži Tello na Wi-Fi in zaženi `uv run --locked python examples/capturing/automate_capture.py`.
3. Preveri izpis trajanja ogrevanja/zajema, CSV in prvih nekaj PNG datotek; slike ostanejo v izvorni ločljivosti.
4. Po testu primerjaj PNG-je. Pred menjavo na `photo` Tello izklopi in znova vklopi.

Ogrevanje zmanjša tveganje začetnih napak dekoderja, ne zazna pa poškodovanih pikslov in ne zagotavlja različnih vsebin vseh slik.

## Vizualna primerjava dveh sej brez drona

```powershell
uv run examples/capturing/compare_captures.py
```

Izberi mapi A/B in po en predstavniški posnetek. Nato lahko na sliki B z miško
izbereš detajl (ENTER potrdi, Esc izbere sredinski izrez). Priporočeni vrstni red
je A=photo, B=video_frame. Privzeta slika je sredinska; pri desetih posnetkih #6.
Začetne video sličice preglej, saj so lahko poškodovane.

Skripta poravna skupno območje s SIFT/RANSAC, shrani pregled obeh slik, kontaktni
list, poravnan pogled, enako velik izrez detajla ter JSON z meritvami in razlago.
Rezultati so vsakič v novi `data/analysis/comparison_<čas>/` mapi. Izvirnih slik ne
spreminja. Ne potrebuje drona, Wi-Fi preklopa ali zunanjega API. Lahko odpre mapo
z rezultati v Raziskovalcu. Če poravnava ni zanesljiva, izpiše opozorilo in ohrani
pregledne slike; ne ustvari lažne ocene kakovosti. Dejanske ugotovitve obeh prvih
primerjav so v PROJECT_CONTEXT.md.


### Zajem v ozadju in razmik zahtev

`capture.interval_seconds` pomeni najmanjši razmik med začetkoma zahtev,
ne dodatnega premora po prenosu. Če JPEG potrebuje 2 s, interval 1 s ne doda
čakanja; naslednja zahteva sledi po shranitvi prejšnje slike in CSV. Zamud ne
nadomeščamo s sunki zahtev. Nastavitve v config.yaml ostanejo nespremenjene.
Čas `series_capture_duration_seconds` je na voljo za oba načina, video ogrevanje
pa je izključeno. Čas posameznega JPEG še vedno vključuje ukaz, pripravo in prenos.

`automate_capture.py` uporablja `BackgroundCapture`. Za ponovno uporabo:

```python
from drone_capture.capture import BackgroundCapture

# Znotraj Wi-Fi in TelloDriver konteksta:
with BackgroundCapture(drone, session_dir, mode="photo", photo_quality="low",
                       count=10, interval_seconds=1.0) as capture:
    # Tu lahko glavna nit opravlja drugo delo brez klicev na isti gonilnik.
    results = capture.wait()
```

Konstruktor ne zažene ničesar; vstop v kontekst zažene delovno nit.
`done` označuje zaključek, `wait()` vrne rezultate ali sproži napako delovne niti,
`stop()` zahteva ustavitev med zahtevami. Izhod vedno počaka na trenutno zahtevo
(z njeno časovno omejitvijo), preden se zapreta gonilnik in Wi-Fi. Že shranjene
slike ostanejo. Privzeti `capture.write_mode: inline` zapisuje serijsko. `background` prekriva
zapis prejšnje slike z naslednjim zajemom z eno zapisovalno nitjo in omejeno vrsto.
Oba načina počakata na zapis in preneseta napake; foto zahteve ostanejo serijske.
To še ne omogoča letenja s fotografiranjem: SDK/native protokolov ne mešamo,
sočasno vodenje v native protokolu in odziv na napako zajema še zahtevata razvoj.

Ročni preizkus: ob `capture.mode: photo` zaženi
`uv run examples/capturing/automate_capture.py`. Preveri 10 JPEG-jev in CSV,
razmike `requested_at`, čas serije in obnovitev Wi-Fi. Pred menjavo protokola
znova vklopi dron. Novo vedenje je preverjeno samo s simuliranimi testi.


### Merilna matrika hitrosti originalnih fotografij

```powershell
uv run examples/test_speed/photo_speed.py
```

En native foto protokol, brez vzleta/status SDK/video. Zapri druge programe;
po SDK seji najprej znova vklopi dron. Standardni načrt v skripti:
JPEG low/high × interval 0/1 s × zapis inline/background × dve ponovitvi,
vsak blok tri merjene in eno ogrevalno fotografijo (64 skupaj, nekaj minut).
Naključni vrstni red ima ponovljivo seme. Položaj, osvetlitev in prizor ohrani
nespremenjene, zagotovi hlajenje. Za manjši test spremeni konstante na vrhu.
Wi-Fi razmer program ne spreminja: za primerjavo razdalje/motenj ponovi celotno
matriko z drugo postavitvijo in oznako CONDITION. Slike lahko vsebujejo zaseben
prizor, zato vsi rezultati ostanejo lokalno v data/speed_tests/.

Rezultati: measurements.csv (vsaka končana fotografija), blocks.json (končani
bloki), plan.json, summary.json, originalni JPEG in recommended.yaml. Najboljša
kombinacija pomeni najnižjo mediano sekund/sliko čez ponovljene bloke, skupaj z
zapisom in preverjanjem dekodiranja. Priporočilo je ločeno za vsako JPEG kakovost;
za obstoječi low prekopiraj vsebino njegovega odseka drone/capture v config.yaml,
obdrži druge nastavitve. Program konfiguracije ne spreminja. Če se razponi blokov
prekrivajo ali so razlike majhne, rezultat obravnavaj kot nedoločen in povečaj
število ponovitev. Kakovost preveri vizualno; dekodiranje ne meri ostrine.

first_data_seconds meri od zahteve do prvega veljavnega fragmenta datoteke,
data_transfer_seconds pa razmik med prvim in zadnjim prejetim fragmentom.
To ni ločena meritev ekspozicije ali čistega kodiranja. data_packets in
duplicate_packets štejeta prejete fragmente/ponovitve; ne merita vseh izgubljenih
radijskih paketov. Opazovanje ne spreminja ACK, časov ponavljanja ali UDP protokola.
write_seconds meri zapis/zapiranje brez fsync (lahko vključuje OS predpomnilnik),
validation_seconds pa obstoječi pregled JPEG v gonilniku. Test dodatno polno
dekodira shranjene datoteke in beleži srednjo JPEG kvantizacijo kot pomoč pri
preverjanju uporabe kakovosti. Timeout prekine celoten test brez samodejne ponovitve;
pred cleanupom zapiše `failure.json`, predhodne meritve ostanejo v CSV, Wi-Fi se obnovi.
Priporočilo nastane le po uspešno zaključeni matriki. Simulirani testi niso strojna potrditev hitrosti.

## Diagnostika native JPEG timeoutov

`PhotoConnectionTimeout` in `PhotoCaptureTimeout` sta strukturirani izjemi ter ostajata združljivi z `TimeoutError`. Diagnostika loči `native_connection_timeout`, zahtevo brez podatkov, objavo datoteke brez fragmentov in delni prenos. Vsebuje ID zahteve, nastavitve, dejansko trajanje, objavljeno velikost, čase prvega/zadnjega fragmenta, odmik zadnjega fragmenta od timeouta, število/podvojitve fragmentov in sprejete bajte. Zabeleži tudi odhodni foto ukaz in sekvenco, morebiten dohodni paket z ujemajočima se ID-jema, ves prejeti promet, pakete, ki jih je TelloPy sprejel kot veljavne, telemetrijo, živost sprejemne niti, opažene izjeme ter dogodke povezave. Ujemajoči se paket ni dokaz uspešne fotografije: TelloPyjev generični native foto ukaz nima potrjenega uspešnostnega statusa. Veljavnost pomeni sprejem s TelloPyjevim parserjem; izvorni UDP naslov ni neodvisno preverjen. Manjkajoči fragmenti/bajti so `null`, ker TelloPy ne izpostavi zanesljivega seznama manjkajočih območij. Timeout ne sproži ponovitve; merilni programi zapišejo `failure.json` pred cleanupom gonilnika.

Kratek preizkus zanesljivosti: po ponovnem vklopu Tella zaženi `uv run --locked python examples/test_speed/photo_reliability.py`. Privzeto izvede 15 zaporednih JPEG low zahtev z inline zapisom in najmanj 1 s med začetki. JPEG-i in uspešne vrstice CSV se sproti shranjujejo v novo `data/speed_tests/photo_reliability_<čas>/`; po prvi napaki nastaneta `failure.json` in `summary.json`, brez ponovitve zahteve. Izpis in JSON poročajo opažene simptome, ne ugibajo vzroka. Simulirani pytest testi ne pomenijo strojne potrditve. Diagnostika ne odpravlja timeouta; namen naslednjega strojnega preizkusa je zbrati dokaze.


### Preizkus premora po fotografiji

Po ponovnem vklopu drona zaženi:

```powershell
uv run --locked python examples/test_speed/photo_cooldown.py
```

V eni native seji naredi do 3 × 15 JPEG low, inline, s premori po prejemu
fotografije 0.5, 0.25 in 0 s (najprej konzervativnejša možnost). Interval začetkov
ostane najmanj 1 s. Ob prvi napaki ustavi celoten test brez ponovitev ali nove
povezave. V data/speed_tests/photo_cooldown_*/ so podmape blokov s CSV, JPEG,
summary.json in failure.json ob napaki; skupni cooldown_summary.json se posodobi
po vsakem bloku. Ohrani isti prizor in zagotovi hlajenje. Bloki so v isti seji,
zato vrstni red/starost seje lahko vplivata na rezultat; 15 uspehov ni zagotovilo.

`capture.post_transfer_delay_seconds` (privzeto 0.0, nespremenjeno vedenje) določa
najmanjši premor po vrnitvi take_photo. Naslednja zahteva počaka na poznejšo od
omejitev: začetek prejšnje + interval ali konec prejšnje + post_transfer_delay.
Zapisovanje lahko del tega časa že porabi; premora ne dodajamo še enkrat po zapisu.
Nastavitev velja za photo v capture_series/automate_capture; video je ne uporablja.
Test lastne vrednosti določa s konstanto DELAYS in ne spreminja config.yaml.
Najmanjši uspešno preverjeni premor je le kandidat za nadaljnjo potrditev.


### Pregled zaključnih potrditev (1. 11. 2026)

TelloPy ob koncu JPEG pošlje final_data_ack (0x0063, flag 1) in file_complete
(0x0064) pred EVENT_FILE_RECEIVED. To potrjuje vrstni red klicev, ne prejema na
dronu. Diagnostika naslednje neuspešne zahteve vsebuje previous_file_completion
z zadnjima poslanima zaključnima paketoma, številko datoteke in send_result.
Matching odgovor na foto ukaz beležimo tudi, če ga TelloPy označi kot neobdelanega;
parser_accepted in payload_hex sta izpisana, statusni pomen ostaja neznan.
Časi adapterja uporabljajo perf_counter_ns za boljšo ločljivost na Windows/Python 3.11.

photo_cooldown.py je trenutno nastavljen na samostojen blok 30 fotografij s
premorom 0.5 s, da se ne ponavlja celotna matrika. Izpis načrta sledi konstantama
DELAYS/COUNT. Za prvotno matriko nastavi DELAYS=(0.5, 0.25, 0.0), COUNT=15.
