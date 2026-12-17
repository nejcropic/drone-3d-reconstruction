# Diagnostika drifta: izločitev vseh vzrokov razen podlage

Namen: po `flight20` (`docs/context/FLIGHT20_2026-12-17.md`) z najmanj leti
dokazati, ali je vzrok nekomandiranega drifta podlaga. Vsak korak izloči en
drug vzrok. Uporabljena so samo obstoječa orodja. Nobeno ne vzleti samo: vsak
let zahteva ročni `VZLET`, opazovalca, prost prostor in ročni `PRISTAL`.
Programske meje ostanejo nespremenjene.

Kaj je že izločeno brez leta (`flight20`):
- predznaki in preslikava `lr`/`fb` (120/120 ukazov v pravi smeri);
- orientacija nosu za 180° (video med spustom);
- izguba sledenja ali komunikacije, zakasnitve RC.

Kaj še ni izločeno: propelerji ali ohišje po padcu, kalibracija IMU in
težišča, trim (drift vezan na dron), okolje (prepih, vezan na prostor), IR
osvetlitev OptiTracka, odziv LR in avtoriteta RC (pri obletu zdaj 20).

## Splošni pogoji za vse lete

- **Na tleh, nikoli na mizi.** Okoli vzletišča mora biti vsaj 1,5 m prostega,
  ravnega prostora. `flight20` je med pristankom prevozil 1,36 m.
- En let na baterijo ali preizkus, med leti preglej dron.
- Pred prvim letom na tleh preveri, da Motive dron sledi tudi na višini
  0–1 m nad tlemi:
  `uv run --locked python -m examples.optitrack.check_optitrack`.
  Če kamere tal ne pokrivajo, ustavi in mi sporoči.
- Podlagi: **G** je ista sijajna bela površina kot na mizi (položena na tla),
  **M** je mat podlaga z izrazitim, nepravilnim vzorcem (npr. preproga ali
  potiskana ponjava, brez odsevov). Obe vsaj 2 × 2 m.

## T0 – Brez leta (izloči: poškodbo, kalibracijo, orientacijo telesa)

1. **Pregled po padcu:** zamenjaj vse štiri propelerje z novimi (pravilna
   smer A/B). Preveri, da se motorji prosto vrtijo in ohišje ni počeno.
   Ukrivljen propeler povzroči drift, vezan na dron.
2. **Kalibracija v aplikaciji Tello:** najprej IMU, nato težišče (Center of
   Gravity). Baterija naj bo ves čas ista ali enako polna.
3. **Orientacija telesa:** postavi dron na vzletišče s kamero naravnost proti
   predmetu in zaženi
   `uv run --locked python -m scripts.flight.physical_orbit preflight tmp/nose-check --physical`.
   Pričakovano: `heading_error_deg` po absolutni vrednosti pod 10°.
   Pri ~90° ali ~180° se je telo TELLO_RB v Motive spremenilo. Ustavi in
   mi sporoči.

## T1 – Drift brez RC (izloči: trim/IMU, okolje, potrdi ali ovrže podlago)

Ukaz za en let (vzlet, 2 s lebdenja brez RC po potrditvi vzleta, LAND):

```powershell
uv run --locked python -m scripts.flight.horizontal_hold --fly --baseline-only
```

Program prestreže let pri 0,5 m odmika (obstoječa meja). Tudi takšen let da
podatke.

| Let | Podlaga | Smer nosu | Ponovitev |
|---|---|---|---|
| 1–2 | M | 0° (proti steni A) | 2 |
| 3–4 | M | 90° (zasukan v levo) | 2 |
| 5–6 | G | 0° | 2 |
| 7–8 | G | 90° | 2 |

Vzletišče je pri vseh letih isto (na sredini prostega prostora). Med leti
zamenjaš samo podlago ali zasuk. Če se M obnaša dobro, z M začni.

Analiza (vsi leti naenkrat):

```powershell
uv run --locked python -m scripts.diagnostics.analyze_hold_trials data/horizontal_hold/session_<datum> ...
```

Za vsak let preberi `unsteered_drift`: `world_speed_m_s`, `vx_m_s/vz_m_s`
(smer v prostoru), `forward_m_s/right_m_s` (smer glede na nos) in
`onboard_speed_m_s` (Tellova lastna ocena). Iz istega zapisa preberi tudi
`touchdown_offset_m` minus `control_end_offset_m` (pot med pristankom).

**Odločitev:**

| Opažanje | Sklep |
|---|---|
| M: drift ≤ 3 cm/s pri obeh zasukih, G: ≥ 8 cm/s | **Vzrok je podlaga.** |
| Na G je `onboard_speed_m_s` ≈ 0 pri ≥ 8 cm/s dejanske hitrosti, na M se ujema z OptiTrackom | Potrjuje mehanizem: VPS nad G ne vidi gibanja. |
| Smer drifta se zasuka z nosom (enak `forward/right` pri 0° in 90°) na obeh podlagah | Vzrok je dron (trim, IMU, propeler). Ponovi T0. Podlaga ni edini vzrok. |
| Smer drifta ostane v prostoru (enak `vx/vz` pri 0° in 90°) na obeh podlagah | Vzrok je okolje (prepih, klima). Izklopi ali premakni, ponovi. |
| Tudi na M drift > 3 cm/s, brez zgornjih vzorcev | Dodatni let na M z zmanjšano jakostjo IR bliskavic kamer v Motive (sledenje mora ostati veljavno). Če drift izgine, je vzrok IR osvetlitev. |

Meja 3 cm/s je izbrana kot četrtina avtoritete RC 10 (12,9 cm/s) oziroma
pribl. petina pri RC 20 in LR ≈ 0,6 × FB. Ni lastnost drona. Pri tem driftu regulator ostane daleč od nasičenja.

## T2 – Odziv LR in FB pri RC 10 (izloči: LR ≠ FB, mrtvo cono)

Šele ko T1 na M da drift ≤ 3 cm/s. Sicer drift prekrije impulz. Na M, na tleh.

```powershell
uv run --locked python -m examples.drone.optitrack_calibration
```

Vsak zagon je en let z enim impulzom 0,4 s (LR ali FB, ±10). Program sam
izbere naslednjega. Skupaj je 24 letov: 2 zasuka (drugi pribl. 90° od prvega),
4 smeri in 3 ponovitve. Po zadnjem shrani `data/optitrack_calibration/mapping.json`.
`physical_orbit` ga uporabi samodejno (`response_source: local_mapping`)
namesto predpostavke LR = FB.

**Odločitev:**
- |K| za LR je znotraj ±30 % FB (0,0129 m/s na RC) → predpostavka iz obleta je
  bila v redu.
- Odziv LR blizu 0 → mrtva cona. Oblet z LR ni mogoč, dokler odziv pri
  višjih RC ni izmerjen (ločena odobritev).
- Program zavrne preslikavo, če smeri ne ustrezajo nosu. Takrat ustavi.

## T3 – Avtoriteta in pristanek (iz podatkov T1 in T2, brez novih letov)

- Avtoriteta: z izmerjenim K iz T2 mora veljati drift(M) ≤ 0,25 · K · 20 (omejitev RC pri obletu).
- Pristanek: pot med pristankom na M naj bo ≤ 0,3 m. V `flight20` je bila
  1,36 m pri 0,27 m/s². Če je na M ≤ 0,3 m, ostane model v `check_touchdown`
  (0,03 m/s²) veljaven tudi za to podlago.

## Rezultat

Podlaga je dokazani in edini vzrok, ko hkrati velja:
- T0 brez napake;
- T1: M miren pri obeh zasukih, G drsi, smer ni vezana ne na dron ne na prostor;
- T2: LR primerljiv s FB;
- T3: pristanek na M kratek.

Šele takrat je smiseln nov `physical_orbit fly` na tleh in na M. Pošlji mi vse
mape `session_*` (T1, T2) in izpis `analyze_hold_trials`.
