# Arhitektura in tehnične omejitve

Posodobljeno: 1. 11. 2026. Za uporabo in ukaze glej [navodila](../UPORABA.md),
za trenutno prioriteto [PROJECT_CONTEXT](../../PROJECT_CONTEXT.md).

## Razdelitev kode

- `hardware/tello.py:TelloDriver`: edini javni gonilnik; zasebni `_sdk.py`,
  `_photo.py`, `_native_hover.py` izvajajo protokole in nadzor.
  `_photo_backend.py` vsebuje prilagoditve TelloPy za sprejemno nit in opazovanje paketov.
  `_photo_errors.py` iz meritev prenosa JPEG sestavi diagnostiko ob časovni prekoračitvi.
- `config.py`, `models.py`, `validation.py`: YAML, podatkovni modeli in validacija.
  YAML in konstruktor `OptiTrackDriver` uporabljata ista pravila iz `validation.py`.
  Zgodovinski YAML ključ `min_baterry` se preslika v Python `min_battery`.
- `capture/`: fotografije, serije, background zajem in merilni postopki.
- `storage/`: CSV, združljivost starih metapodatkov, seje, slike in zapis analiz.
- `analysis/`: statistika in SIFT/RANSAC poravnava, strukturirani rezultati.
- `ui/`: questionary, Rich, izbira ROI in prikaz rezultatov.
- `examples/drone`, `examples/capturing`, `examples/test_speed`: zagonski primeri.
- `hardware/optitrack.py:OptiTrackDriver`: ločen pasivni NatNet sprejemnik; nima
  Tello odvisnosti ali regulatorja. Podrobni izvor, koordinate, callback in
  odprti laboratorijski pregledi so v [Pregledu izhodišča](../PREGLED_IZHODISCA.md).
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
[Oblika vhodnih datotek in izvoz](../UPORABA.md#primerjava-obletov)
