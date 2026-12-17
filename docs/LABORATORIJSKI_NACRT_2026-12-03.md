# Dve uri v laboratoriju — četrtek, 3. december 2026

Glavni cilj je shraniti ponovljiv zapis, ki potrdi preslikavo Motive → Tello pri dveh zasukih drona, ter prinesti domov uporaben zajem statičnega objekta za rekonstrukcijo. V dveh urah imata ta dva rezultata prednost pred obletom.

## Doma pred četrtkom

- [x] Zaženi simulacijo in testa OptiTracka. V simulaciji preveri nevtralni RC med izpadom, nadaljevanje proti istemu cilju po treh skladnih meritvah in časovno prekoračitev pri daljšem izpadu.

  ```powershell
  uv run --locked python -m examples.drone.simulate_optitrack_hold
  uv run --locked pytest -q tests/test_optitrack.py tests/test_optitrack_hold.py
  ```

  Če privzeti uv cache javi napako dostopa, uporabi predpono `uv --cache-dir .uv-cache run --locked`.

- [ ] Na obstoječem CSV v `data/optitrack/session_*/` pripravi pregled `x, y, z`, zasuka okoli +Y ter veljavnosti in razmikov med vzorci. Za primerjavo smeri uporabi razliko median mirujočih poz pred in po premiku. Pripravi eno vrstico po premiku z oznako smeri, zasukom, ročno izmerjeno dolžino, `ΔX, ΔY, ΔZ` in pričakovano smerjo popravka. Obstoječi zapis je vaja za analizo. Predznaka smeri naprej in desno preveri z namensko označenimi premiki. [Obstoječe meritve](context/MERITVE.md#optitrack--laboratorijsko-preverjanje-5-11-2026)
- [x] S sintetičnimi pozami preveri spremembo kanalov `LR/FB` pri zasukih 0° in 90° ter smer popravka pri odmikih v obe smeri X in Z. Dodaj še primer mirujoče poze z majhnim umetnim nihanjem.
- [x] Posnemi ročni krog okoli vaze in preizkusi redko rekonstrukcijo v COLMAP-u.
- [ ] Posnemi vijačnico okoli iste vaze pri primerljivi osvetlitvi, razdalji in številu slik. Dodaj višje poglede, na katerih je jasno vidna odprtina. Fotografije shrani v `data/domaci_zajem/vijacnica/`.
- [ ] Pripravi merilo, oznake smeri in izhodišča, statičen objekt, rezervno kamero ali telefon, napolnjene baterije in prostor za kopijo podatkov. Pred obiskom se dogovori, kdo lahko zagotovi fizično obvladovanje, če bo izveden že podprt preizkus leta. [Varnost letenja](context/VARNOST_LETENJA.md)

### Domači rezultati

Ročni krog je v `data/domaci_zajem/krog/`. Iz 25 izvirnih HEIC-ov sem pripravil kopije PNG velikosti 1500 × 2000 in s PyCOLMAP registriral 24/25 slik v enem redkem modelu s 7.294 točkami in povprečno reprojekcijsko napako 0,65 px. Obdelava po pretvorbi je trajala približno 233 s. Zadnja slika `IMG_2687` se ni registrirala. Med njo in prvo sliko ni bilo geometrijsko potrjenih ujemanj. Na pregledani sliki `IMG_2678` sta bili v osrednjem izrezu vaze dve točki in v izrezu pri vrhu ena. Poskus potrjuje rekonstrukcijo prizora, pokritost vaze pa ostaja šibka. [Rezultat kroga](../tmp/domaci-krog-20261128-153529/rezultat.json)

V simulaciji se je popravek po kratkem izpadu vrnil ob tretji sveži pozi. Pri daljšem izpadu je regulator javil časovno prekoračitev. Ciljana testa sta dala 39 uspešnih primerov.

Odmik je glede na cilj. Stolpca prikazujeta izračunana ukaza `(LR, FB)` pri enem umetnem koraku dolžine 50 ms.

| Odmik | Zasuk 0° | Zasuk 90° |
| --- | ---: | ---: |
| +3 cm X | (4, −20) | (−20, −12) |
| −3 cm X | (−4, 20) | (20, 12) |
| +3 cm Z | (−20, −12) | (−4, 20) |
| −3 cm Z | (20, 12) | (4, −20) |

Ko ukaza pretvorimo nazaj v svetovne smeri z Janovim modelom odziva, vseh osem popravkov kaže proti cilju. Pri izbranem nihanju ±1 mm po X/Z in ±0,5° po zasuku je bila največja absolutna vrednost kanala RC 2. To preverja računsko skladnost z modelom. Fizična preslikava in odziv ostajata odprta.

V tej kopiji projekta ni izvornih sej pod `data/optitrack/`. Če sta dosegljivi, kopiraj celotni seji `session_20261105_122613_075608` in `session_20261105_123023_388234` z Motive računalnika skupaj s CSV in `session.json`. Na novih zapisih uporabljaj `received_monotonic_seconds` relativno na prvo vrstico vsake seje. Za pregled prekinitve zapiši interval invalid vrstic in največji razmik med zaporednima prejemoma.

Za referenco pri rekonstrukciji sem v Janovem arhivu preveril 150 vhodnih slik in glave obstoječega modela COLMAP z eno kamero, 150 registriranimi slikami in 21.599 točkami. Na petih izbranih sosednjih parih je SIFT po filtriranju po razmerju razdalj našel od 347 do 769 ujemanj, vključno s parom zadnja–prva slika. Rezultat velja za referenčni nabor. [Janovo izhodišče](PREGLED_IZHODISCA.md)

Iz vsake pete arhivske slike sem v ločenem okolju s PyCOLMAP 4.2.1 zgradil nov redki model. Na CPU sem uporabil SIFT, ujemanje vseh parov in inkrementalno rekonstrukcijo z eno skupno kamero. Oba zagona sta registrirala 30/30 slik v enem modelu. Prvi je dal 5.904 točk v 27,68 s, drugi 5.214 točk v 43,08 s. Povprečna reprojekcijska napaka je bila pri obeh približno 0,51 px. Drugi model je v `tmp/colmap-reference-20261128-150728/sparse/0/`. Za novi poskus obdrži enako zaporedje korakov in zabeleži rezultate za svoj objekt. Primerjava kroga in vijačnice še potrebuje slikovna nabora istega objekta. [PyCOLMAP API](https://colmap.github.io/pycolmap/pycolmap.html)

### Poskus samodejnega izbora slik iz Janovega obleta

Iz 150 slik pri 960 × 720 sem po izmerjenih kotih izbral po eno sliko v vsakem od 30 sektorjev širine 12°. Enakomerni izbor vzame sliko najbliže sredini sektorja. Izbor po ostrini uporabi največjo varianco Laplaciana med ustrezno osvetljenimi kandidati. Svetlost in ostrino sem meril v istem spodnjem sredinskem izrezu kadra, kjer je vidna označena podlaga. Izrez približno zajame predmet in lahko zajame tudi okolico. Prag osvetlitve je prestalo vseh 150 slik, zato je poskus preveril predvsem vpliv izbora po ostrini.

| Meritev | Sredina sektorja | Najostrejša slika v sektorju |
| --- | ---: | ---: |
| Registrirane slike | 30/30 | 30/30 |
| Mediana ocene ostrine v izrezu | 271,3 | 361,6 |
| Različne 3D-točke, opažene v izrezu | 638 | 582 |
| Vse 3D-točke prizora | 5.725 | 5.162 |
| Največja kotna vrzel, vključno s stikom konca in začetka | 12,98° | 22,24° |
| Povprečna reprojekcijska napaka | 0,512 px | 0,482 px |

Pri obeh naborih je PyCOLMAP 4.2.1 z enakimi nastavitvami ustvaril po en redki model. Pri enakomernem izboru je numerični reševalnik med prilagajanjem modela izpisal opozorila in shranil končni model. Izbor po ostrini je zvišal mediano ocene za 33 %, hkrati je povečal največjo vrzel in dal manj točk v izrezu. Pri nadaljnjem poskusu je zato smiselno kakovost uporabiti ob omejitvi kotne vrzeli. Rezultat temelji na enem arhivskem obletu.

Izbora po sektorjih, poročilo in oba modela so v `tmp/izbor-pogledov-pilot/poskus/`.

### Hibridni izbor po kotu in ostrini

Hibridni izbor v vsakem 12-stopinjskem sektorju vzame najostrejši ustrezno osvetljen posnetek največ 2° od sredine sektorja. Ob enaki ostrini ima prednost manjši odmik od sredine. Okno sem izbral po pokritosti arhivskih kotov pred rekonstrukcijo. V 26 sektorjih sta bila po dva kandidata, v štirih po eden. Če je zapolnjenih vseh 30 sektorjev, je zgornja meja krožne vrzeli 16°. Če v katerem sektorju ni kandidata, ga skripta označi v seznamu izbora in v poročilu, vsi trije postopki pa se primerjajo na skupnih sektorjih.

V novem zagonu sem ponovno rekonstruiral vse tri nabore z istimi nastavitvami in uporabil isti izrez kot v prvem poskusu.

| Meritev | Sredina sektorja | Najostrejša slika v sektorju | Hibrid |
| --- | ---: | ---: | ---: |
| Registrirane slike | 30/30 | 30/30 | 30/30 |
| Mediana ocene ostrine v izrezu | 271,3 | 361,6 | 307,3 |
| Različne 3D-točke, opažene v izrezu | 651 | 584 | 623 |
| Vse 3D-točke prizora | 6.490 | 5.016 | 4.999 |
| Največja krožna kotna vrzel | 12,98° | 22,24° | 15,04° |
| Povprečna reprojekcijska napaka | 0,517 px | 0,480 px | 0,472 px |
| Najmanj geometrijsko potrjenih ujemanj med sosednjimi slikami | 217 | 155 | 151 |

Hibrid je glede na izbor po sredini zvišal mediano ostrine za 13 %, povečal največjo vrzel za 2,06° in dal 28 manj 3D-točk v izrezu. Glede na izbor po ostrini v celotnem sektorju je zmanjšal največjo vrzel za 7,20° in dal 39 več točk v izrezu. V štetje lahko pridejo tudi točke okolice, ki so vidne v izrezu. Pri hibridu je reševalnik med prilagajanjem modela izpisal 11 opozoril o faktorizaciji in shranil model z vsemi 30 slikami. Število točk za oba referenčna izbora se je glede na prvi zagon spremenilo ob enakem izboru slik. Zaključek velja za ta arhivski oblet, ponovljivost razlik pa ostaja odprta.

Rezultati so v `tmp/izbor-pogledov-pilot/hibrid-20261128/`. [Izbor po sektorjih](../tmp/izbor-pogledov-pilot/hibrid-20261128/selection.json) · [Poročilo](../tmp/izbor-pogledov-pilot/hibrid-20261128/rezultat.json) · [Dnevnik](../tmp/izbor-pogledov-pilot/hibrid-20261128.log)

Ponovitev ob pripravi commita je izbrala iste slike in znova registrirala vseh 30 pri vsakem postopku. Število točk v izrezu je bilo 633 pri izboru po sredini, 591 pri izboru po ostrini in 639 pri hibridu. Razlika med hibridom in izborom po sredini je v dveh zagonih znašala −28 in +6 točk. Izbora zato še ne moremo zanesljivo razvrstiti po tem merilu. [Poročilo ponovitve](../tmp/izbor-pogledov-pilot/hibrid-commit-check/rezultat.json)

Za ponovitev zaženi `python scripts/compare_orbit_views.py --output tmp/izbor-pogledov-pilot/hibrid-ponovitev` v okolju z OpenCV in PyCOLMAP 4.2.1. Za vsak zagon uporabi novo izhodno mapo. Za ta poskus in za pripravo Splatfacta potrebuješ Janov izvorni arhiv v lokalni mapi `_old/`.

### Offline predvajanje pravil prilagodljivega obleta

Skripta predvaja 386 vrstic Janovega krmilnega dnevnika in po času obleta poveže vseh 150 dejanskih zajemov. Poskus uporablja arhivsko radialno napako, napako višine in najmanjšo kotno razliko med izmerjenim in referenčnim zasukom. Razmerje hitrosti predstavlja odločitev o napredovanju po referenčni poti.

- Pri radialni napaki vsaj 25 mm, višinski vsaj 40 mm ali napaki zasuka vsaj 15° predlaga polovično hitrost. Običajno hitrost obnovi po treh novih meritvah zapored z vsemi napakami največ 20 mm, 30 mm oziroma 12°. Pri veljavni pozi je zajem dovoljen tudi med upočasnitvijo.
- Pri neveljavnem sledenju ali pozi, starejši od 80 ms, predlaga ustavitev napredovanja in blokira zajem. Nadaljuje po treh novih veljavnih in svežih pozah, pri napaki nad pragom za obnovitev pa s polovično hitrostjo. Dnevnik nima številke okvirja, zato nove poze razločuje po času meritve, izpeljanem iz časa kontrolnega koraka in starosti poze.

V izvirnem zapisu bi skripta predlagala upočasnitev pri 242 od 386 korakov (63 %). Vseh 150 zajemov bi ostalo dovoljenih, od tega 99 med upočasnitvijo. V ločenem predvajanju sem pri približno 4,08 s označil eno pozo za neveljavno, pri 12,13 s pa nastavil starost druge na 100 ms. Pri vsakem scenariju izpada bi skripta med čakanjem na sveže poze zavrnila en načrtovani zajem iz arhiva. Napredovanje bi v obeh primerih obnovila po približno 151 ms, drugič s polovično hitrostjo zaradi napake zasuka.

Pragovi napake so poskusni. Predvajanje ponovno uporabi nespremenjeno pot iz arhiva, zato iz njega ne moremo oceniti, kako bi upočasnitev spremenila naslednje poze, čas obleta ali kakovost rekonstrukcije. Preizkus pokriva odločitve in zapis pri kratkih izpadih. Za let veljajo obstoječa varovala.

```powershell
uv run --locked python scripts/simulation/replay_orbit.py --output tmp/review/orbit-replay-ponovitev
```

Za ponovitev uporabi novo izhodno mapo. CSV za vsak korak zapiše čas, stanje in starost poze, tri napake, odločitev in razlog, števec okrevanja, razmerje hitrosti, dovoljenje zajema ter ime slike, če je bil takrat zajem v arhivu. JSON povzame pragove, odločitve in zavrnjene zajeme. [Poročilo](../tmp/review/orbit-replay-20261128/summary.json)

### Priprava podatkov za Splatfacto in preizkus MuJoCo

V `tmp/review/downstream-20261128/splatfacto/` je 150 izvirnih JPEG-ov pri 960 × 720 z arhivskimi pozami, parametri kamere in oblakom 21.599 točk za začetno postavitev Gaussovih primitivov. Preslikava imen sledi zajemu po abecednem vrstnem redu, ki ga uporablja Nerfstudio 1.1.5. Preveril sem velikost in dekodiranje vseh 150 slik, nespremenjeno vsebino kopij in skladnost imen ter ID-jev v modelu COLMAP. [Skripta priprave](../scripts/reconstruction/prepare_jan_splatfacto.py) · [Preslikava slik](../tmp/review/downstream-20261128/splatfacto/image_mapping.csv)

V vsakem zaporednem bloku desetih slik je tretja slika namenjena validaciji, osma pa testu. Tako so učna, validacijska in testna množica ločene ter vsebujejo 120, 15 in 15 slik. Arhivska skupna rekonstrukcija COLMAP je uporabila vseh 150 slik. Ta paket je primeren za prvi zagon Splatfacta, za neodvisno primerjavo pa je treba oblak in učno rekonstrukcijo izračunati iz učnih slik ter poze testnih pogledov oceniti ločeno. Učenje na tem računalniku še ni bilo zagnano. [Oblika podatkov Nerfstudio](https://docs.nerf.studio/quickstart/data_conventions.html) · [Preimenovanje v Nerfstudio 1.1.5](https://github.com/nerfstudio-project/nerfstudio/blob/v1.1.5/nerfstudio/process_data/process_data_utils.py#L245-L263)

```powershell
uv run --locked python scripts/reconstruction/prepare_jan_splatfacto.py --output tmp/review/splatfacto-ponovitev
ns-train splatfacto --data tmp/review/splatfacto-ponovitev
```

Pravokotna testna mreža ima koordinate v mm, merilo 0,001 in zasuk za +90° okoli X. MuJoCo 3.3.7 je po sestavljanju modela izmeril 120 × 70 × 40 mm v svetovnih oseh. Izvorna +Y kaže v svetovno +Z. Preveril sem stik trkovne geometrije s tlemi, prvič po 0,163 s, ter končno lego dna 0,204 mm pod ravnino tal. V zadnje pol sekunde je bila zgornja meja hitrosti oglišč 0,823 mm/s. Za ta preizkus sem časovni korak po izmerjenem nihanju zmanjšal z 2 ms na 0,5 ms. Geometrija iz dejanskega zajema še potrebuje metrično referenco in lasten preizkus stika. [MJCF](../scripts/metric_mesh.xml) · [Meritve](../tmp/review/downstream-20261128/mujoco/result.json)

```powershell
uv run --no-project --python 3.11 --with mujoco==3.3.7 python scripts/check_metric_mesh.py
```

## Načrt za nadaljevanje

1. **Doma primerjaj krog in vijačnico okoli vaze.** Uporabi enake nastavitve PyCOLMAP, podobno število slik in isto merilo kakovosti. Preglej pokritost odprtine, roba in stranic ter sklenjenost obleta. Zmanjšanje fotografij na 960 pikslov po daljši stranici je ločen preizkus vpliva ločljivosti.
2. **V četrtek zberi dokaze s spodnjega seznama.** Prednost imata izmerjena preslikava Motive → Tello pri dveh zasukih in zapis za preverjanje povezave med pozami in zajemom. Prvi dokumentirani osnovni oblet je naslednji mejnik po potrjenem vodenju in varnostnih odzivih.
3. **JPEG in video primerjaj kot ločen poskus s Tellom.** Pri primerljivih pogledih in na istem objektu primerjaj izvirni JPEG 2592 × 1936 in video sličice 960 × 720. Izmeri čas zajema, število uporabnih in registriranih slik ter pokritost objekta. Pred ponovitvijo foto leta uredi beleženje pristanka ob napaki JPEG. Pri primerjavi osnovnega kroga in izboljšane poti ohrani isti način zajema, da ostane učinek poti razločljiv.
4. **Dokončaj seminarsko vrednotenje.** Zberi tri osnovne in tri izboljšane ponovitve na istem statičnem objektu. Zabeleži RMSE položaja in smeri, čas zajema, število uporabnih slik in rezultate rekonstrukcije. Pri Gaussian splatting uporabi skupne testne slike zunaj učnega nabora. Nato pripravi metrično vizualno in trkovno mrežo v MJCF, preveri velikost z neodvisno mero in preizkusi stik v MuJoCo. Za oddajo pripravi štiristranski članek, PPTX in video do dveh minut. [Navodila seminarja](../Seminar-IV2627-Simon.pdf)

## Laboratorij

| Čas od začetka | Naloga | Kaj naj ostane zapisano |
| --- | --- | --- |
| 0–15 min | V Motive odpri `TELLO_RB` (pričakovani ID 15), preveri pretakanje in zaženi `check_optitrack.py` z mirujočim dronom. | Veljavna poza, dejanska omrežna konfiguracija in ID. |
| 15–45 min | Z `record_optitrack.py` posnemi označene ročne premike z ugasnjenimi motorji. Pri prvem zasuku izvedi ločeno naprej, desno in gor. Po približno 90° zasuku ponovi naprej in desno. Pred in po vsakem premiku za trenutek miruj. Na tleh še zakrij in znova odkrij markerje. | CSV in oznake časov premikov, predznaki in merilo pri dveh zasukih, izguba in povrnitev veljavnih poz. Če je objekt že postavljen, zabeleži še njegovo središče v Motive ter približen odmik kamere od izhodišča `TELLO_RB`. |
| 45–70 min | Za statični objekt nastavi središče, polmer in višine ter izpiši [načrt večvišinskega zajema](UPORABA.md#načrt-večvišinskega-zajema). Najprej ročno posnemi dva kroga. Če čas dopušča, posnemi še navpični cikcak z istim številom načrtovanih pogledov. Ohrani prekrivanje in ponovi zamegljene poglede. | CSV načrt, fotografije, opomba o napravi in načinu zajema ter znana dolžina za preverjanje merila. |
| 70–100 min | Preglej CSV in preveri smer popravka iz teh poz brez pošiljanja RC. Če so izpolnjeni pogoji v varnostnem dokumentu, lahko ta blok uporabiš tudi za obstoječi ločeni preizkus lebdenja in pristanka brez fotografij ob pasivnem snemanju OptiTracka. | Rezultat preverjanja preslikave. Ob izvedenem letu še čas leta, odmik iz OptiTracka in dnevnik do fizične potrditve pristanka. Ob težavah z Motive ali zajemom uporabi blok za ponovitev. |
| 100–120 min | Odpri in preveri zapise, preglej ostrino vzorčnih slik in naredi kopijo. | Poti do sej, CSV, fotografij in dnevnikov ter kratek zapis odprtih vprašanj. |

Ukaza za pasivni sprejem in snemanje sta v [navodilih OptiTrack](UPORABA.md#optitrack-in-motive). Snemalnik privzeto zapisuje 30 sekund. Uporabi več sej, če v eno ne spraviš jasnih premikov z mirovanjem. Obstoječi [preizkus native pristanka](context/VARNOST_LETENJA.md#laboratorijski-primeri) ne uporablja OptiTracka za vodenje. Foto let prestavi, dokler ni pripravljeno beleženje celotnega pristanka po foto napaki.

### Terenski zapis premikov

V vsaki vrstici vpiši mapo seje in dve časovni okni mirovanja. Vsak premik označi sproti. Izračunaj razliko median po in pred premikom, uporabi samo veljavne poze. Pri vrtenju primerjaj izmerjeni zasuk obeh sej in ga uporabi pri preslikavi popravkov.

| Premik glede na dron | Zasuk | Seja in okni pred/po | Izmerjena dolžina | ΔX, ΔY, ΔZ | Smer popravka |
| --- | --- | --- | --- | --- | --- |
| Naprej | A | | | | |
| Desno | A | | | | |
| Gor | A | | | | |
| Naprej | B ≈ A + 90° | | | | |
| Desno | B ≈ A + 90° | | | | |

## Spiralna pot za pripravo doma

Za osnovo izberi **krog na eni višini**. Za izboljšano različico pripravi **vijačnico s stalnim polmerom**, pri kateri se med obratom okoli objekta višina enakomerno poveča. Če je lažje začeti z ročnim zajemom, uporabi dva kroga na različnih višinah. Za primerjavo uporabi isti objekt in približno enako število slik. Pri vsaki poti gledajo pogledi proti objektu.

Za en obrat v Motive pripravi tabelo ciljnih položajev. Za delež poti `u` od 0 do 1 izračunaj:

```text
θ = θ₀ + 2πu
X = Xc + r cos(θ)
Y = Ymin + (Ymax − Ymin) u
Z = Zc + r sin(θ)
```

`(Xc, Zc)` je vodoravno središče objekta, `r` polmer in `θ₀` začetni kot. Za osnovni krog nastavi `Ymax = Ymin`. Doma nariši tloris XZ in višino skozi pot, preveri, da sta začetek in konec v istem XZ ter da je pri vijačnici višina na koncu večja. Dodaj pogled proti objektu kot smer v svetovnih koordinatah. Preslikava v zasuk drona, dejanski polmer, višine in izhod iz poti so odvisni od izmerjenega prostora, potrjene preslikave ter vidljivosti markerjev. Krog in vijačnica sta za ta obisk priprava za simulacijo oziroma ročni zajem.

Številski primer s središčem `(Xc, Zc) = (0, 0)`, `r = 1 m` in `θ₀ = 0`. Preveril sem devet točk v razmiku 45°. Obe poti ohranita polmer in se vrneta na isto točko v XZ. Vijačnica se dvigne za 0,40 m. Vodoravna smer pogleda v vsaki točki je `(Xc − X, Zc − Z)`.

| Kot | X (m) | Z (m) | Y kroga (m) | Y vijačnice (m) |
| ---: | ---: | ---: | ---: | ---: |
| 0° | 1,000 | 0,000 | 1,00 | 1,00 |
| 45° | 0,707 | 0,707 | 1,00 | 1,05 |
| 90° | 0,000 | 1,000 | 1,00 | 1,10 |
| 135° | −0,707 | 0,707 | 1,00 | 1,15 |
| 180° | −1,000 | 0,000 | 1,00 | 1,20 |
| 225° | −0,707 | −0,707 | 1,00 | 1,25 |
| 270° | 0,000 | −1,000 | 1,00 | 1,30 |
| 315° | 0,707 | −0,707 | 1,00 | 1,35 |
| 360° | 1,000 | 0,000 | 1,00 | 1,40 |

Za naslednji korak primerjaj delež registriranih slik, pokritost zgornjih površin in čas rekonstrukcije. Če oblet na eni višini daje dovolj prekrivanja ob straneh, lahko z vijačnico preveriš, ali višji pogledi zapolnijo manjkajočo geometrijo na vrhu.
