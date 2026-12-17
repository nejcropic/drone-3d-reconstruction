# Tello za 3D-rekonstrukcijo

Projekt združuje zajem slik z dronom Tello, zajem poz z OptiTrackom in
analizo podatkov za 3D-rekonstrukcijo. Zajem na tleh in pasivni sprejem
OptiTracka sta preizkušena. [Nadzorovani oblet SDK](docs/UPORABA.md#nadzorovani-fizični-oblet)
je eksperimentalen. Prvi fizični poskus se je končal med prihodom na krog.
[Stanje projekta](PROJECT_CONTEXT.md)

Po končanem zajemu zaženi [offline rekonstrukcijo](docs/UPORABA.md#offline-rekonstrukcija)
z `python -m scripts.reconstruction.reconstruct`. Posamezne faze lahko izvedeš ločeno.

## Hiter zagon

Namesti Python 3.11 ali novejši in uv. Pred povezavo z Wi-Fi drona iz korena
repozitorija namesti odvisnosti.

```powershell
uv sync --locked --python 3.11
```

Za [celoten simuliran oblet](docs/UPORABA.md#celoten-oblet-brez-strojne-opreme)
izberi novo mapo in zaženi `uv run --locked python -m scripts.simulation.acquire_orbit tmp/oblet`.
Dodaj `--compare` za primerjavo fiksnega in prilagodljivega napredovanja.

Za pregled enega laboratorijskega kroga brez povezave zaženi
`uv run --locked python -m scripts.flight.physical_orbit plan`. Z dvoklikom na
[run_physical_orbit.bat](run_physical_orbit.bat) izberi 1 za načrt, 2 za preverjanje
na tleh ali 3 za nadzorovan oblet. Lastna kalibracija je izbirna. Vzorčna
geometrija in ocena porabe v `physical_orbit` zahtevata meritve pred vzletom.

Na Windows dvoklikni ustrezno datoteko ali iz korena zaženi program z uv.

| Meni | Windows | Zagon z uv |
|---|---|---|
| **Meritve** | [run_measurement.bat](run_measurement.bat) | `uv run --locked python measurement.py` |
| **Analiza** | [run_analysis.bat](run_analysis.bat) | `uv run --locked python analysis.py` |

V meniju **Meritve** lahko pripraviš CSV načrt poti brez povezave, preveriš
ali snemaš OptiTrack, preveriš stanje Tella ali zajameš serijo slik na tleh.
**Analiza** prikaže statistiko zajema, primerja posnetke in oblete ter
predvaja referenčni oblet iz arhiva.

## Nastavitve in rezultati

- V [config.yaml](config.yaml) nastavi `wifi.ssid`, način in velikost serije
  (`capture`), geometrijo poti (`trajectory`) in povezavo z Motive (`optitrack`).
- `photo` shrani originalni JPEG prek native protokola. `video_frame` shrani
  PNG iz SDK videotoka. Pred menjavo med SDK in native končaj program in
  ponovno vklopi Tello. Pred dejanskim vzletom preberi [varnost letenja](docs/context/VARNOST_LETENJA.md).
- Terminal privzeto prikazuje pomembne korake, opozorila in napake (`INFO`).
  Privzeto vrednost določa `logging.console_level`. V meniju **Meritve**
  lahko do izhoda preklopiš na **Nivo logiranja v terminalu → DEBUG**.
  Podrobni dnevniki z ukazi in odgovori Tella se zapisujejo v `data/logs/`.

| Rezultat | Mapa |
|---|---|
| Načrti poti | `data/trajectory/` |
| Zajete slike in CSV | `data/photos/` |
| Meritve OptiTrack | `data/optitrack/` |
| Primerjave slik in predvajanje obleta | `data/analysis/` in `data/orbit_replay/` |

## Nadaljnja navodila

- [Priročnik za uporabo](docs/UPORABA.md) opisuje zagon posameznih skript, Wi-Fi,
  načrtovanje poti, OptiTrack, analizo in namenske meritve JPEG.
- [Arhitektura in API](docs/context/ARHITEKTURA.md) opisuje module,
  protokole, časovne meritve in diagnostiko.
- [Laboratorijski rezultati](docs/context/MERITVE.md) vsebujejo meritve zajema
  in preverjeno nastavitev OptiTracka.

Simulirane teste poženeš z `uv run --locked pytest -q`.
