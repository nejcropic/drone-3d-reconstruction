# Kamera in zamik videa iz posnetih letov (21. 12. 2026)

Analiza posnetih podatkov brez povezave z opremo. Vir so zapisi `firstorbit` (15. 12.)
in `flight20` (17. 12.). **To ni kalibracija kamere** in ne nadomesti posnetka table
ChArUco; pove, koliko je zamik videa in kam kamera gleda.

## Postopek

1. Gosto zaporedje sličic med letom (vsaka šesta) gre v COLMAP brez poz OptiTracka.
2. `calibrate_camera flight` poravna središča kamer COLMAP s pozami telesa. Neznanke so
   merilo, rotacija, odmik kamere in zamik videa. Uporabi samo položaje, ne zasukov.

```powershell
uv run --locked --with pycolmap==4.2.1 python -m scripts.reconstruction.calibrate_camera flight tmp/flight20 <mapa modela COLMAP>
```

## Rezultat

| | `firstorbit` | `flight20` |
|---|---:|---:|
| Registrirane sličice | 57/57 | 79/79 |
| Redke točke, reprojekcijska napaka | 8522, 0,786 px | 5456, 0,681 px |
| Goriščnica (slika 960 px) | 926 px | 916 px |
| **Zamik videa** (izvorna ura OptiTracka) | **0,099 ± 0,002 s** | **0,107 ± 0,003 s** |
| Razlika položajev RMS / največja | 3,0 / 23 mm | 2,2 / 8,3 mm |
| Preostala razlika zasukov RMS | 1,8° | 1,2° |
| Optična os v telesu (x, y, z) | (0,090; −0,245; −0,965) | (0,101; −0,236; −0,967) |

## Sklepi

- **Zamik videa je približno 0,10 s** in je v obeh letih skoraj enak. Pri hitrosti obleta
  0,02 m/s je to 2 mm poti, pri zasukih pa več.
- **Kamera gleda približno 14° navzdol** in 6° desno od nosu. To neodvisno potrdi, da je nos
  telesa TELLO_RB na lokalni osi −Z.
- **Vidni pas:** navpični vidni kot je 42,7°. Z višine 0,85 m in razdalje 0,6 m kamera vidi
  na mestu predmeta samo 0,43 do 0,93 m nad izhodiščem telesa ob vzletu. Predmet mora stati v tem pasu, torej na
  podstavku. `physical_orbit plan` to izpiše kot `visible_object_y_m`.
- **Zamik iz zasukov je pristranski.** Ocena iz rotacij je dala 0,19 do 0,25 s z ostankom do
  1,8°. Hipoteza: elektronska stabilizacija Tella premika izrez slike neodvisno od telesa.
  Zato kalibracija zamik določa iz položajev kamer.
- **Odmik kamere iz leta ni določljiv** natančneje od centimetrov, ker se dron premalo nagiba.
  Določi ga posnetek table, pri katerem dron v roki nagibaš okoli več osi.
- V `flight20` je bil predmet v vseh 252 sličicah med vodenjem približno 35° stran od nosu in
  zato zunaj slike. Prejšnji neuspeh COLMAP je povzročil izbor samo 6 slik, ne kakovost slik.
