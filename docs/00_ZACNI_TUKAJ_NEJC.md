# Začetna navodila za Nejca Ropiča

## Inteligentno vodenje drona za 3D-rekonstrukcijo objekta

**Predmet:** Seminar iz inteligentnega vodenja, 2026/2027  
**Mentor:** Simon Tomažič  
**Izhodiščno delo:** Jan Titan, poletno delo 2026  
**Datum priprave predaje:** 20. oktober 2026

Ta paket vsebuje predhodno izvedeno laboratorijsko delo, na katerem lahko gradiš svojo seminarsko nalogo. Jan Titan je pripravil povezavo Tello–OptiTrack, regulator za krožni oblet, zajem slik in začetno rekonstrukcijsko verigo. Tvoj prispevek bo razvoj in ovrednotenje izboljšane strategije vodenja in zajema ter priprava uporabnega modela za MuJoCo. Celoten zahtevani obseg določa priloženi **Seminar_IV_2026_2027.pdf**; ta dokument pojasnjuje, kako začeti s priloženim izhodiščem.

**Do uvodnega sestanka je dovolj, da pregledaš gradivo in pripraviš vprašanja. Prvi zagon letalne skripte, preverjanje smeri ukazov in prvi oblet bomo izvedli skupaj v laboratoriju.** Glavna skripta po vzpostavitvi povezav, preverjanjih in potrditvi z ENTER dejansko vzleti; nima posebnega načina za poskus brez letenja.

## 1. Kaj vsebuje paket in kje začeti

| Mapa ali datoteka | Namen |
|---|---|
| `Seminar_IV_2026_2027.pdf` | Uradni opis seminarske naloge, vrednotenja in oddaje. |
| `01_KAJ_JE_BILO_UREJENO.md` | Pojasnilo razlik glede na izvirni ZIP in meja opravljenega pregleda. |
| `IZHODISCE_JAN_TITAN/README.md` | Obsežna izvorna tehnična dokumentacija; vključuje tudi zgodovinske zapiske. |
| `IZHODISCE_JAN_TITAN/README_GAUSSIAN_SPLATTING.md` | Zapis namestitve in uporabe COLMAP/Nerfstudio na predhodnem laboratorijskem računalniku. |
| `IZHODISCE_JAN_TITAN/KODA/` | Regulator, preverjanje poze, osnovni filter slik in podporne datoteke NatNet. |
| `IZHODISCE_JAN_TITAN/DATASET/capture_20260826_172530/` | 150 izvirnih slik, metapodatki slik in opis zajema. |
| `IZHODISCE_JAN_TITAN/REZULTATI/` | CSV dnevnik in JSON povzetek izhodiščnega leta. |
| `IZHODISCE_JAN_TITAN/REKONSTRUKCIJA/` | Redka rekonstrukcija COLMAP, transformacije in konfiguracija Splatfacto. Naučen model ni vključen. |
| `IZHODISCE_JAN_TITAN/MOTIVE_OPTITRACK/` | Predhodno uporabljena konfiguracija Motive; ustreznost za trenutno postavitev preverimo v laboratoriju. |
| `IZHODISCE_JAN_TITAN/requirements-flight-lock.txt` | Zapis različic paketov okolja za letenje; ne opisuje celotnega okolja rekonstrukcije. |
| `IZHODISCE_JAN_TITAN/HANDOFF/` | Dodatne tehnične in zgodovinske razlage posameznih sklopov. Niso prvo obvezno branje. |

**Predlagani vrstni red branja:** najprej ta dokument in opis seminarja; nato uvod ter poglavja 2, 10–13, 18 in 21 v izvirnem README; zatem povzetek leta, slike in struktura glavne skripte. Podrobna navodila za rekonstrukcijo in dodatne HANDOFF zapiske preglej po potrebi. Pred sestankom ni treba prebrati vse dokumentacije ali na novo namestiti celotnega okolja CUDA.

## 2. Kaj je dejansko že na voljo

Obstoječi podatkovni tok je:

1. OptiTrack/Motive meri položaj in orientacijo togega telesa z markerji na dronu.
2. NatNet posreduje meritve Python programu.
3. Zunanji regulator izračunava ukaze za Tello, vodi krožni oblet in usmerja dron približno proti središču obleta.
4. Zajem se sproža glede na dejansko dosežen kot obleta; slike se med letom kopirajo v pomnilnik in po koncu zapišejo na disk skupaj z metapodatki.
5. COLMAP iz slik oceni lege kamer in redko geometrijo; v nadaljevanju se uporablja Nerfstudio/Splatfacto za Gaussian splatting.

Naslednje vrednosti izhajajo iz priloženih podatkov enega leta in spremljajočih datotek. Ne predstavljajo splošno potrjene zmogljivosti sistema v vseh pogojih.

| Podatek | Preverjeno stanje iz priloženega paketa |
|---|---|
| Zajem | 150 JPEG slik, vsaka 960 × 720 pik; 150 zapisov v metapodatkih. |
| Oblet | Zaključen oblet približno 360,26°, polmer 0,50 m. |
| Trajanje | Aktivni del obleta približno 19,43 s; to ni celotno trajanje z vzletom in pristankom. |
| Radialno odstopanje | RMS približno 15,37 mm; največ približno 29,24 mm. |
| Odstopanje višine | RMS približno 28,46 mm; največ približno 52,96 mm. |
| Odstopanje smeri (yaw) | RMS približno 11,53°; največ približno 17,24°. |
| COLMAP | V priloženem modelu je 150 registriranih slik in 21.599 redkih 3D točk. |
| Gaussian splatting | Izvorni README poroča o zaključenem učenju Splatfacto s 30.000 iteracijami. Checkpoint za ponovni ogled v tem ZIP-u ni priložen. |
| MuJoCo | Končna trikotniška mreža, trkovna geometrija in opis MJCF niso priloženi. |

**Pomen oznake `FAIL`:** v povzetku je hkrati zapisano `flight_result: COMPLETED` in `result: FAIL` oziroma `CIRCLE_COMPLETE_NEEDS_TUNING`. Oblet in zajem sta bila dokončana, merila regulatorja za višino in smer pa niso bila v celoti izpolnjena. Oznake ne odstranjuj iz izvornih rezultatov; v analizi pojasni njen pomen.

**Pomen napake 15,37 mm:** v tem regulatorju se referenčna točka na krožnici določa iz trenutnega dejanskega kota. Zato je `path_error` praktično absolutna radialna napaka. To ni napaka sledenja časovno predpisani trajektoriji in tudi ni geometrijska natančnost rekonstruiranega objekta.

## 3. Pomembne omejitve predhodnega dela

### 3.1 Paket je raziskovalno izhodišče z lokalnimi nastavitvami

V kodi, JSON/YAML/INI datotekah in dokumentaciji ostajajo poti do predhodnega laboratorijskega računalnika. Glavna skripta ima posebej določeno pot `CAPTURE_BASE_DIR` za slike; sprememba parametra `--output-dir` sama po sebi ne prestavi tudi zajetih slik. Pred uporabo preverimo računalnik z Motive, naslov NatNet, identifikator togega telesa, izhodne mape ter empirične preslikave osi in ukazov. Privzete nastavitve niso zagotovilo, da ustrezajo novi postavitvi.

### 3.2 Dokumentacija vključuje več razvojnih obdobij

Nekateri starejši odstavki še omenjajo neuspešno registracijo COLMAP, stare skripte, oznako različice 2.9.0 ali nepreverjeno ločljivost. Za priloženi primer imamo 150 registriranih slik, JPEG-i pa imajo 960 × 720 pik. Kjer se besedilo razlikuje od priloženih podatkov, preveri konkreten rezultat in kontekst. Izvorna dokumentacija je ohranjena zaradi sledljivosti; ni v celoti posodobljena za ta študentski paket.

### 3.3 Zajem po kotu še ni izbor slik po kakovosti objekta

Glavni regulator izbira sličico ob doseženem kotnem pragu. To še ne pomeni, da je objekt na njej dovolj oster, primerno osvetljen in dobro viden. `tello_image_filter.py` že vsebuje osnovne meritve ostrine in svetlosti, vendar jih računa na celotni sliki; njegova uporaba tudi še ni povratna informacija za prilagajanje leta. Izboljšava ocenjevanja na območju objekta in povezava ocene z zajemom sta primeren del tvoje naloge.

### 3.4 Nazivna in dejanska hitrost obleta se razlikujeta

Dokumentacija navaja nazivno nastavitev približno 8°/s, priloženi celotni oblet pa traja približno 19,43 s. Zato časa, hitrosti in enakomernosti obleta ne sklepaj samo iz nastavitev. Izračunaj jih iz meritev. Za pošteno primerjavo z osnovno strategijo bo treba preveriti, kako dobro je dejanska hitrost ponovljiva oziroma urejena.

### 3.5 Poza markerjev ni že kalibrirana poza kamere

Skripta ob zajemu shrani trenutno razpoložljivo sličico videotoka in trenutno pozo OptiTrack. V tej predaji ni dokazane natančne časovne poravnave z ekspozicijo niti dokončane kalibracije transformacije od markerjev do kamere. Za začetno rekonstrukcijo zato uporabi COLMAP za oceno leg kamer. Neposredna uporaba OptiTrack leg je morebitna nadaljnja nadgradnja, ki zahteva dodatno preverjanje.

## 4. Priprava pred uvodnim sestankom

Za prvi sestanek pripravi kratek pregled, približno eno stran zapiskov:

1. **Razumevanje arhitekture.** Zapiši, kaj meri OptiTrack, kaj izračuna regulator, kaj shranjujemo ob zajemu ter kakšna sta nadaljnja koraka COLMAP in Gaussian splatting.
2. **Pregled slik.** Odpri posnetke iz več delov obleta in oceni, kaj je v kadru, kako velik je izbrani objekt, ali so površine pokrite in kje nastopajo slabše slike. Razmišljaj tudi o tem, ali se več značilnic nanaša na ozadje kot na predmet rekonstrukcije.
3. **Pregled rezultatov.** Odpri `finalni_let_2_9_1_summary.json` in glavo pripadajočega CSV. Preveri, katere podatke že imamo za analizo poti, višine, smeri in zajema. Če utegneš, pripravi začetni prikaz poti v ravnini XZ in časovnega poteka odstopanj; za jutrišnji sestanek to še ni obvezno.
4. **Predlog izboljšave in vprašanja.** Predlagaj eno glavno izboljšavo, na primer prilagajanje hitrosti in sprožanja zajema glede na napako sledenja, usmerjenost in ostrino objekta. Zapiši, s katerimi meritvami bi pokazal njen učinek.

Pred sestankom ne spreminjaj izhodiščnih meritev ali regulatorja samo zaradi čiščenja. Za lastno analizo uporabi ločeno mapo. Orodja in zahtevnejšo namestitev rekonstrukcije določimo glede na razpoložljiv laboratorijski računalnik.

## 5. Prvi koraki v laboratoriju

Najprej pregledamo trenutno postavitev in opravimo preverjanje poze z `tello_pose_test.py` oziroma `pose_acceptance_test.py`. Ti datoteki sta namenjeni meritvam OptiTrack in ne krmilita leta Tella. Preverimo pravilni rigid body, veljavnost sledenja, osi in orientacijo ter povezavo med smerjo togega telesa in kamero.

Nato skupaj preverimo smeri ukazov, omejitve območja in višine, način ročne prekinitve ter odziv ob izgubi sledenja. Šele po tem ponovimo osnovni oblet. Pri prvih ponovitvah ohranimo razumljivo izhodišče in beležimo spremembe nastavitev, da bo mogoče razločiti vpliv posameznih posegov.

Na istem sestanku preverimo, ali je na laboratorijskem računalniku še na voljo mapa z naučenim modelom, ki jo opisuje izvorni README. Če je, si ga lahko ogledamo in shranimo potrebne rezultate. Če ga ni, se rekonstrukcija ponovno izdela iz priloženih izvirnih slik.

## 6. Kako obravnavati priloženo rekonstrukcijo

Mapa `REKONSTRUKCIJA` je referenčni izvoz delov predhodnega postopka, ne celotna prenosljiva delovna mapa Nerfstudio:

- `transforms.json` in COLMAP model se sklicujeta na imena `frame_00001.jpg` itd. v strukturi obdelanih slik; izvorni zajem v tem paketu uporablja imena `img_0001_angle_000.0.jpg` itd.
- Obdelane mape `images/`, njene pomanjšane različice in naučeni checkpoint niso priloženi.
- `config.yml` vsebuje konfiguracijo in lokalne poti; sam zase ne vsebuje naučenega modela.
- `sparse_pc.ply` je redki oblak točk z barvami. Ni končni model Gaussian splatting in nima trikotniških ploskev za MuJoCo.
- Vrednost `scale` v `dataparser_transforms.json` opisuje normalizacijo podatkovnega postopka. Brez metrične kalibracije je ne uporabljaj kot dokaz velikosti objekta v metrih.

Za obnovo izhodišča je najbolj pregledno iz **izvirnih JPEG-ov** ponovno ustvariti obdelane podatke s postopkom `ns-process-data` v **novi izhodni mapi** in nato izvesti učenje Splatfacto. Ukaze in različice prilagodimo preverjenemu okolju; izvorni `README_GAUSSIAN_SPLATTING.md` je zapis takratne laboratorijske namestitve, ne potrdilo o združljivosti poljubne nove namestitve. Samo prekopiranje `transforms.json` v mapo z drugače poimenovanimi slikami ne zadostuje.

## 7. Predlagani razvojni potek seminarja

### A. Ponovljivo izhodišče

Ponovi osnovni krožni oblet in rekonstrukcijo. Dokumentiraj uporabljeno postavitev, objekt, osvetlitev, dejansko višino in polmer, čas zajema, različice programske opreme ter nastavitve. Izhodišče mora biti dovolj pregledno, da bo kasnejša primerjava razumljiva.

### B. Izboljšano vodenje in zajem

Izberi eno glavno prilagodljivo strategijo. Primer je nadrejeni regulator, ki prilagaja hitrost obleta glede na napako položaja, napako usmeritve in ostrino območja objekta; pri slabem pogledu zmanjša hitrost ali prestavi zajem. Lahko uporabiš mehko logiko, če znaš utemeljiti vhodne spremenljivke, pravila in izhodne omejitve. Mehka logika je v navodilih navedena kot primer, ne kot edina dovoljena rešitev.

Nadgradi izbor slik: ocena ostrine na območju objekta, obravnava izpostavljenosti, zavračanje odvečnih pogledov in beleženje manjkajočih pogledov. Predvidi njihovo ponovno zajemanje. Pri načrtovanju upoštevaj tudi oblete na več ustreznih višinah, velikost objekta in vidno polje nepremične kamere Tella. Dodatne višine izberi tako, da predmet ostane uporaben za rekonstrukcijo in v kadru.

Število 150 je nastavitev predhodnega poskusa, ne vnaprej dokazan optimum. Za svojo strategijo utemelji izbiro števila slik in razmerje med kakovostjo, časom ter številom pogledov.

### C. Rekonstrukcija in geometrija za MuJoCo

Za obe primerjani strategiji uporabi enak postopek in nastavitve rekonstrukcije. Poleg videza preveri registracijo kamer, pokritost dejanskega objekta, luknje, odvečne točke in artefakte ozadja. Visok delež registriranih slik sam po sebi še ne potrdi kakovostne geometrije objekta.

Nadaljnji cilj je pridobiti trikotniško mrežo, na primer s postopkom, navedenim v seminarskih navodilih. Pri izbiri konkretnega orodja za izvoz površine preveri njegovo združljivost z uporabljeno predstavitvijo in učenjem; ne predpostavljaj, da je že sam izhod Splatfacto pripravljen za neposredno pretvorbo z vsakim orodjem. Nato izloči predmet, popravi mrežo in določi merilo z izmerjeno dimenzijo. Pripravi vizualno mrežo s teksturo ter ločeno poenostavljeno trkovno geometrijo iz konveksnih delov. Objekt vključi v MJCF kot statični objekt ter preveri velikost, orientacijo in stik s testnim telesom.

### D. Vrednotenje in oddaja

Po uradnih navodilih izvedi na najmanj enem statičnem objektu **vsaj tri ponovitve osnovne in tri ponovitve izboljšane strategije** v primerljivih pogojih. Beleži uspešne in neuspešne poskuse ter pojasni vzroke; priloženi Janov posamezni let je predvsem razvojno izhodišče.

Primerjava naj vsebuje:

- RMSE položaja in smeri z jasno definiranimi referencami ter ločeno navedeno radialno napako;
- čas zajema in dejansko hitrost obleta;
- število zajetih, zavrnjenih in uporabljenih slik ter pokritost pogledov;
- delež registriranih slik v COLMAP in opis kakovosti rekonstrukcije;
- oceno videza na skupnih testnih slikah, izločenih iz učenja, ob ustrezni poravnavi leg kamer;
- preverjanje geometrije z dodatnimi merami, ki niso bile uporabljene za določitev merila;
- prikaz delovanja modela v MuJoCo in omejitve rezultata.

Če hkrati spremeniš več stvari, na primer število višin, hitrost in izbor slik, jasno povej, da primerjaš celotni strategiji. Za sklep o učinku posamezne izboljšave jo preveri v ločenem poskusu, kolikor dopušča obseg seminarja.

Pričakovani končni izdelki so koda z navodili in konfiguracijami, meritve in izbrane slike, naučen model Gaussian splatting, paket MuJoCo z MJCF in mrežami, primerjalni rezultati, **štiristransko poročilo v obliki strokovnega članka**, predstavitev PPTX in **videoposnetek do dveh minut**. Podrobnosti in končni izbor poskusov uskladimo z mentorjem.

## 8. Avtorstvo, izvorni podatki in sledljivost

Janovo izhodišče ohrani prepoznavno in v poročilu navedi, kaj si prevzel. Svoje spremembe in rezultate vodi ločeno, najbolje z različicami kode in zapisom nastavitev posameznega poskusa. Podporne datoteke NatNet ohrani skupaj z njihovimi izvornimi avtorskimi in licenčnimi glavami.

Izvorni zajem vsebuje tudi laboratorijsko ozadje in prepoznavno osebo na delu slik. Slike so v tej predaji ohranjene nespremenjene zaradi primerljivosti izhodišča. Gradivo uporabljaj za interno seminarsko delo; pred javno objavo slik, videa ali celotnega paketa izbor uskladi z mentorjem.

## 9. Viri za ta začetna navodila

- `Seminar_IV_2026_2027.pdf`: uradni cilji, obseg, primerjava strategij in zahtevani končni izdelki.
- `IZHODISCE_JAN_TITAN/KODA/regulator_2_9_1_capture_150_images_y_down_200.py`: implementacija obleta, zajema, metapodatkov in omejitev.
- `IZHODISCE_JAN_TITAN/KODA/tello_image_filter.py`: dejansko implementirane meritve kakovosti slik.
- `IZHODISCE_JAN_TITAN/REZULTATI/finalni_let_2_9_1_summary.json` in istoimenski CSV: rezultati priloženega leta.
- `IZHODISCE_JAN_TITAN/DATASET/capture_20260826_172530/`: slike, dimenzije in metapodatki zajema.
- `IZHODISCE_JAN_TITAN/REKONSTRUKCIJA/`: prisotni izvozi in konfiguracije rekonstrukcije.
- `IZHODISCE_JAN_TITAN/README.md`, zlasti poglavji 18.4 in 21: navedbe predhodnega izvajalca o zaključenem učenju in odprtih omejitvah.

Pregled za to predajo je obsegal branje datotek, statični pregled kode in preverjanje priloženih podatkov. Letenje, komunikacija z dronom, ponovna namestitev odvisnosti in ponovno učenje modela ob pripravi te kopije niso bili izvedeni.
