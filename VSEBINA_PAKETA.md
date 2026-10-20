# Vsebina paketa

To je namerno skrčena verzija projekta za oddajo/predajo. Paket vsebuje trenutno relevantno in preverjeno stanje projekta, ne celotne razvojne zgodovine.

## Vključeno

- najnovejši `README.md` in handoff dokumenti,
- aktualni Gaussian Splatting / Nerfstudio README,
- trenutni glavni regulator `regulator_2_9_1_capture_150_images_y_down_200.py`,
- `tello_pose_test.py` za hiter pregled OptiTrack/NatNet poze,
- `pose_acceptance_test.py` za podrobnejši sprejemni test OptiTrack/NatNet sledenja,
- `tello_image_filter.py`,
- nujne NatNet podporne datoteke,
- `requirements-flight-lock.txt` z verzijami Python paketov za flight okolje,
- zadnji uporabljeni Motive profil/maska,
- končni preverjeni log in summary leta 2.9.1,
- uspešen zajem `capture_20260826_172530` z 150 slikami in metadata,
- COLMAP sparse rezultat, `transforms.json`, sparse point cloud in Splatfacto konfiguracija,
- reprezentativni posnetki uspešne Gaussian Splatting rekonstrukcije.

## Namerno ni vključeno

- starejših regulatorjev 2.1–2.8.x in 2.9.0,
- starejših hover/axis/RC/circle in drugih razvojnih testov,
- starih Motive profilov in starih OptiTrack take CSV-jev,
- prejšnjih neuspelih ali vmesnih capture logov,
- `.venv`, cache datotek, installerjev in drugih lokalnih odvisnosti,
- velikega Nerfstudio/Splatfacto checkpointa; model se lahko ponovno trenira iz priloženega uspešnega dataseta in konfiguracije.

## Ključni preverjeni rezultat

- 360.255° dejanskega napredka po orbiti,
- 150/150 zahtevanih in zapisanih JPEG slik,
- 0 zgrešenih capture točk,
- XZ RMS napaka približno 15.4 mm,
- 0 neveljavnih tracking vzorcev v končnem letu,
- COLMAP je registriral 150/150 slik,
- Splatfacto trening 30,000/30,000 iteracij je bil uspešno dokončan.

Opomba: surovi controller summary vsebuje oznako `CIRCLE_COMPLETE_NEEDS_TUNING` oziroma `result: FAIL`, ker Y/yaw kriteriji regulatorja niso bili v celoti znotraj nastavljenih pragov. Sam let je bil dokončan (`flight_result: COMPLETED`), vseh 150 slik je bilo uspešno zajetih in celotna COLMAP -> Splatfacto rekonstrukcijska veriga je bila uspešno izvedena.
