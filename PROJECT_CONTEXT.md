# Trenutno stanje projekta

Posodobljeno 22. decembra 2026. Kratek vstopni dokument za nadaljevanje
dela. Uporaba je v [README](README.md) in [docs/UPORABA.md](docs/UPORABA.md), pravila
dela v [AGENTS.md](AGENTS.md).

## Cilj

Tello + OptiTrack → nadzorovan oblet statičnega objekta z zajemom videa → COLMAP in
Gaussian splatting → metrična vizualna in trkovna geometrija za MuJoCo. Seminar zahteva
vsaj tri osnovne in tri izboljšane ponovitve, primerjavo sledenja, časa, slik in
rekonstrukcije, model Gaussian splatting, paket MuJoCo, članek, PPTX in video.

## Trenutna prioriteta

Stabilizirati fizični prevzem po vzletu, horizontalno držanje položaja in obnovo, šele
nato oblet. **Blokada je lastni drift Tella**, ne regulator:

- 17. 12. je dron pred ACK vzleta 1,7–5 s lebdel brez vodenja in odplaval 8–18 cm/s
  (v `flight20` do 0,56 m/s). `sdk_state` je med tem poročal vgx = vgy = 0, zato VPS
  gibanja ne vidi. Hipoteza: podlaga ali osvetlitev (sijajna bela miza, IR OptiTracka).
  [Zapis 17. 12.](docs/lab/2026-12-17.md), [dinamika](docs/lab/2026-12-17_dinamika.md)
- V `flight20` sta bila preslikava in predznaki pravilni (120/120 ukazov), a drift je
  presegel avtoriteto RC 10; LAND brez zaviranja je dron odnesel 1,36 m čez mejo.
  [Analiza](docs/lab/2026-12-17_flight20.md)
- Janov uspešni oblet ima skladen odziv (τ, mrtvi čas) in drift < 1 cm/s; LR je šibkejši
  od FB. [Janov let](docs/lab/2026-12-17_jan_let.md)
- Oblet uporablja RC ±20, Kp 1,5, Kd 1,0 (`physical_orbit.controller` v `config.yaml`; izbrano na modelu, ne izmerjeno).
- **Naslednji fizični korak:** [diagnostika drifta](docs/DIAGNOSTIKA_DRIFTA.md) T0–T3
  na tleh in mat podlagi po kalibraciji IMU. Oblet je smiseln šele, ko drift brez RC
  ostane pod ~8 cm/s. Celoten vrstni red je v [LABORATORIJ.md](docs/LABORATORIJ.md).
- **Programska oprema za ostale korake je pripravljena:** kalibracija kamere, izboljšana strategija, izbor slik,
  rekonstrukcija, MuJoCo in primerjava 3 + 3. Dokazi in omejitve: [PROJECT_READINESS.md](docs/PROJECT_READINESS.md).

## Kaj je preverjeno

| Področje | Dokaz |
|---|---|
| SDK status, hover, video; native JPEG (2592×1936) | strojno |
| OptiTrack NatNet unicast, TELLO_RB ID 15, +Y navzgor | strojno ([meritve](docs/MERITVE.md#optitrack--laboratorijsko-preverjanje-5-11-2026)) |
| Fizični oblet: nadzor vzleta, prevzem, umiritev, meje, LAND, PRISTAL | pytest s simuliranim SDK/NatNet; 4 fizični poskusi brez kroga |
| Projekcija dotika LAND (0,7 s + h/0,38 m/s) | dva izmerjena spusta |
| Odziv FB: K 0,0129 m/s/RC, τ 1,30 s, zamik 0,29 s | en impulz FB+10 (15. 12.); LR ni identificiran |
| Zamik videa 0,10 s, nagib kamere 14° navzdol | dva posneta leta ([analiza](docs/lab/2026-12-21_kalibracija_na_letih.md)) |
| Regulator, izboljšana strategija, vzletišče, watchdog povezav | samo simulacija ([rezultati](docs/lab/2026-12-22_simulacije_in_rekonstrukcija.md)) |
| Izbor slik in COLMAP (Janove slike 150/150, naši leti 100 %) | offline na posnetih letih |
| Poravnava, mreža, tekstura, trki MuJoCo (odstopanje 0,8 mm) | sintetični predmet z znano obliko |
| Učenje 2DGS | samo procesor v majhni ločljivosti; GPU ni bil na voljo |

## Odprto

1. Vzrok drifta (podlaga, IMU, osvetlitev) in drift pod ~8 cm/s.
2. Odziv LR in FB v obeh smereh pri |RC| 4–20 ter mrtvo območje.
3. En celoten fizični krog z zapisom videa in poz.
4. Kalibracija kamere s tablo ChArUco (odmik od telesa in notranji parametri).
5. Učenje Splatfacto in 2DGS na GPU; SuGaR in COLMAP s CUDA nista bila zagnana.
6. Predmet s teksturo na podstavku v vidnem pasu kamere; v dosedanjih letih predmeta ni v kadru.
7. Native foto timeout med letom (vzrok neznan); video zajem je trenutna pot.

## Kje je kaj

| Naloga | Dokument |
|---|---|
| Ukazi in meniji | [docs/UPORABA.md](docs/UPORABA.md) |
| Delo v laboratoriju po korakih | [docs/LABORATORIJ.md](docs/LABORATORIJ.md) |
| Operaterski postopek obleta | [docs/PRVI_OBLET.md](docs/PRVI_OBLET.md) |
| Spremembe leta, pristanka, watchdoga ali cleanupa | **[docs/VARNOST_LETENJA.md](docs/VARNOST_LETENJA.md)** |
| Moduli, API, protokoli, časovni model | [docs/ARHITEKTURA.md](docs/ARHITEKTURA.md) |
| Meritve zajema, sledenja in simulacij | [docs/MERITVE.md](docs/MERITVE.md) |
| Laboratorijski zapisi in analize letov | [docs/lab/](docs/lab/) |
| Naloga seminarja in izhodiščna navodila mentorja | [docs/reference/](docs/reference/) |

## Stalne omejitve

- Javni gonilnik je `drone_capture.hardware.tello.TelloDriver`. En protokol na sejo,
  po menjavi ponovni vklop drona. ACK ni dokaz fizičnega pristanka.
- Vrednosti v `config.yaml` so uporabnikove; spreminja jih samo uporabnik.
- Testi so simulirani. Simulacijo in fizične meritve vedno poročaj ločeno.
- Ohrani `_old/`, `data/`, izvorne dokumente, `.venv/`, `.uv-cache/` in uporabnikove premike.

Ta dokument naj ostane kratek. Ugotovitve zapisuj v ustrezni podrobni dokument ali nov
zapis v `docs/lab/`; tu posodobi samo stanje in odprte točke.
