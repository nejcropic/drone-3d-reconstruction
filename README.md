# drone-3d-reconstruction

![version](https://img.shields.io/badge/version-0.2.0-blue)
![python](https://img.shields.io/badge/python-3.12%2B-blue)
![tests](https://img.shields.io/badge/tests-pytest%20(simulated)-informational)

Avtonomen zajem statičnega objekta z dronom **DJI Tello**, vodenim po pozah sistema
**OptiTrack**, in offline 3D-rekonstrukcija v vizualni model (Gaussian splatting) ter
metrično trkovno geometrijo za **MuJoCo**. Seminar iz inteligentnega vodenja 2026/27.

```mermaid
flowchart LR
    A[OptiTrack NatNet<br/>poze 120 Hz] --> B[Regulator 20 Hz<br/>drone_capture.flight]
    B -->|RC prek SDK| C[Tello]
    C -->|video| D[Zapis leta<br/>poze, RC, sličice]
    A --> D
    D --> E[Izbor slik + COLMAP]
    E --> F[Splatfacto<br/>vizualni model]
    E --> G[Sim3 v OptiTrack<br/>mreža: stereo, 2DGS, SuGaR, COLMAP]
    G --> H[MuJoCo<br/>in primerjava 3 + 3]
```

## Stanje (0.2.0)

| Del | Stanje |
|---|---|
| Gonilnik Tello (SDK in native JPEG), Wi-Fi, OptiTrack NatNet | strojno preverjeno |
| Nadzorovan let: vzlet, prevzem, meje prostora, LAND, ročna obnova | simulacija in prvi laboratorijski poskusi |
| En krog okoli objekta | odprto: 17. 12. je lastni drift Tella presegel avtoriteto RC |
| Izboljšan zajem (prilagodljiva hitrost, višine, ponovni zajem) | testi in simulacija, brez leta |
| Kalibracija kamere, izbor slik, COLMAP | na posnetih letih in sintetičnih podatkih |
| Mreža (`stereo`, `2dgs`, `sugar`, `colmap`), tekstura, MuJoCo, primerjava strategij | sintetični predmet z znano obliko; učenje na GPU še ni zagnano |

Kaj je preverjeno in s čim, je v [PROJECT_READINESS.md](docs/PROJECT_READINESS.md), delo v laboratoriju po korakih v
[LABORATORIJ.md](docs/LABORATORIJ.md), trenutna prioriteta v [PROJECT_CONTEXT.md](PROJECT_CONTEXT.md).

## Hiter zagon

Potrebuješ [uv](https://docs.astral.sh/uv/). Za let potrebuješ Windows (Wi-Fi Tella,
tipke v konzoli) in Motive z NatNet streamingom.

```powershell
git clone https://github.com/nejcropic/drone-3d-reconstruction.git
cd drone-3d-reconstruction
uv sync --locked
uv run --locked pytest -q          # simulirani testi, brez strojne opreme
```

V [config.yaml](config.yaml) nastavi `wifi.ssid`, `optitrack` in `physical_orbit`, nato:

| Namen | Windows | Ukaz |
|---|---|---|
| Meritve in zajem | `run_measurement.bat` | `uv run --locked python measurement.py` |
| Analiza in rekonstrukcija | `run_analysis.bat` | `uv run --locked python analysis.py` |
| Fizični oblet (načrt, tla, let) | `run_physical_orbit.bat` | `uv run --locked python -m scripts.flight.physical_orbit plan` |

> [!WARNING]
> `fly --physical`, `--fly` in menijske možnosti **(SDK LET)** dejansko vzletijo.
> Pred letom preberi [VARNOST_LETENJA.md](docs/VARNOST_LETENJA.md) in
> [PRVI_OBLET.md](docs/PRVI_OBLET.md). Testi se nikoli ne povežejo s strojno opremo.

## Struktura

```text
src/drone_capture/      knjižnica; uvoz se nikoli ne poveže z dronom
  hardware/             TelloDriver, OptiTrackDriver, Wi-Fi
  flight/               OptiTrack hold, horizontalni PD, prevzem po vzletu, zapis leta
  capture/  storage/    zajem slik in videa, CSV, seje
  analysis/  ui/        statistika, primerjave, meniji
scripts/                vstopne točke: python -m scripts.<mapa>.<modul>
  flight/               physical_orbit, horizontal_hold
  diagnostics/          analiza poskusov, meje odziva RC, identifikacija dinamike
  simulation/           oblet na modelu drona, trajektorije, obnova povezav
  reconstruction/       kalibracija, COLMAP, Nerfstudio, Sim(3), mreža, MuJoCo, primerjave
examples/               kratki primeri: dron, zajem, OptiTrack, hitrost JPEG
docs/                   uporaba, arhitektura, varnost, meritve, laboratorijski zapisi
tests/                  pytest s simuliranim SDK in NatNet
```

Meritve se pišejo v `data/`, leti, simulacije in modeli v `tmp/`. Obe mapi sta izključeni
iz gita.

## Dokumentacija

| Dokument | Vsebina |
|---|---|
| [docs/UPORABA.md](docs/UPORABA.md) | vsi ukazi: OptiTrack, let, diagnostika, zajem, simulacija, rekonstrukcija |
| [docs/LABORATORIJ.md](docs/LABORATORIJ.md) | celoten laboratorijski postopek, ukazi, merila, odpravljanje napak |
| [docs/PROJECT_READINESS.md](docs/PROJECT_READINESS.md) | revizija, dokazi in sledljivost zahtev seminarja |
| [docs/PREDLOGE.md](docs/PREDLOGE.md) | predloge tabel, slik, članka, predstavitve in videa |
| [docs/PRVI_OBLET.md](docs/PRVI_OBLET.md) | operaterski postopek za nadzorovan oblet |
| [docs/VARNOST_LETENJA.md](docs/VARNOST_LETENJA.md) | varnostna pravila, incidenti, obnova SDK |
| [docs/DIAGNOSTIKA_DRIFTA.md](docs/DIAGNOSTIKA_DRIFTA.md) | protokol naslednjih fizičnih testov |
| [docs/ARHITEKTURA.md](docs/ARHITEKTURA.md) | moduli, protokoli, časovni model |
| [docs/MERITVE.md](docs/MERITVE.md) | potrjene meritve zajema, sledenja in simulacij |
| [docs/lab/](docs/lab/) | laboratorijski zapisi in analize letov |
| [CHANGELOG.md](CHANGELOG.md) | spremembe po verzijah |

Pravila za razvoj in agente so v [AGENTS.md](AGENTS.md). Naloga seminarja in izhodiščna
navodila (predhodno delo Jana Titana) sta v [docs/reference/](docs/reference/).
