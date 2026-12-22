# Varnost letenja, incident in dokazi

Posodobljeno 15. decembra 2026. Pred spreminjanjem strojnega vodenja preberi ta dokument.
Trenutni status je v [PROJECT_CONTEXT](../PROJECT_CONTEXT.md).

## Incident 174906

Seja `data/speed_tests/photo_hover_20261101_174906_675682`: dron je po vzletu ostal
v zraku, uporabnik ga je fizično spravil na tla. Potrjeni programski napaki:

1. preflight.json je bil v isti mapi, za katero je foto runner šele po vzletu
   zahteval praznost; nastal je FileExistsError.
2. Cleanup je zavrgel guard/stanje leta in obnovil Wi-Fi kljub nepotrjenemu pristanku.

send_result=True za LAND ni dokaz pristanka. Zadnji podatki so bili height9,
em_sky1/fly_mode11. Brez packet trace ni mogoče dokazati vseh dejanskih pošiljk.
Vpliv nevtralnega STICK heartbeat ali izgubljenega LAND ostaja hipoteza.

## Obvezna pravila za native

- Preveri argumente, izhodne mape in zapisljivost pred vzletom. Loči preflight/ in capture/.
- Uporabi eno native sejo, svežo telemetrijo, baterijsko mejo in fizično potrditev VZLET.
- En vzletni ukaz; brez samodejnega emergency in brez SDK/native preklopa.
- Watchdog spremlja baterijo, starost telemetrije in čas leta tudi med foto čakanjem.
- Ob napaki/Ctrl+C poskusi pristati. Manjkajoč takeoff ACK ne pomeni, da dron ni vzletel.
- Ob nepotrjenem pristanku ohrani adapter/receiver/Wi-Fi; ne zaključi procesa kot običajno.
- Operaterska zanka mora biti ZNOTRAJ obeh kontekstov: LAND pošlje novo zahtevo,
  PRISTAL po fizični potrditvi tal in mirujočih motorjev dovoli cleanup prek
  confirm_native_landed(). Ta klic ne pošlje LAND in ni senzorski dokaz.
- Samo ohranjen objekt brez živega postopka ukrepanja ni zadostna rešitev.
- Prisilna ustavitev procesa in popolna izguba zveze nista obvladani; firmware
  failsafe za našo uporabo ni strojno potrjen. Potrebno neodvisno fizično obvladovanje.
- Primarna napaka in napaka pristanka naj ostaneta ločeni. Napaka JSON zapisa ne
  sme prikriti prvotne napake; ne spreminjaj izvornih poškodovanih dnevnikov.

## Potrjene omejitve telemetrije

- Na tleh je em_ground pogosto0, ne zahtevaj em_ground1 za predvzletni pogoj.
- electrical_machinery_state je0 tudi med letom; ni dokaz ustavljenih motorjev.
- height0 sam ne potrdi pristanka. Enota višine potrebuje primerjavo z OptiTrackom.
- Ujemajoč generični ACK potrdi opažen odgovor, ne izvedbe fizičnega pristanka.
- Vzorce spremljaj po časovni osi do konca pristanka, ne samo prvih treh po LAND.

## Strojni dokazi

| Seja pod data/speed_tests/ | Ugotovitev | Omejitev |
|---|---|---|
| native_landing_20261101_181357_386153 | 1 takeoff,12 LAND; prvi LAND pri +5.074s; višina0 pri +2.702s po LAND, em_sky0 pri +4.124s; fizična potrditev PRISTAL | En nadzorovan potek, ne test izgube zveze |
| native_landing_20261101_182222_459968 | 1 takeoff,12 LAND;168 vzorcev, spust do0/em_sky0/fly_mode6, operater PRISTAL | Ne potrjuje vseh odpovednih poti |
| photo_hover_20261101_183705_132597 | Foto timeout, LAND in prehod v mode12 | flight.json konča po0.875s, še height10/em_sky1; konca pristanka ne dokazuje |

V prvi pristajalni seji je369 STICK paketov po prvem LAND: spusta niso preprečili.
To ne razloži prejšnjega incidenta in ne dokazuje nujnosti ponavljanja LAND.

## Trenutna programska podpora in naslednji dokaz

photo_hover je po ločenih laboratorijskih pristankih ponovno omogočen, vendar je
eksperimentalen in foto serije še odpovedujejo. laboratory_hover je namenski kratek
preizkus brez fotografij; njegov pristajalni postopek omejeno ponavlja LAND, foto
pot ni nujno enaka. Pred novim preizkusom preveri dejansko kodo in načrt primera.
Native LAND 0x55/type0x68/payload00 se ujema z drugima implementacijama:
[SMerrony](https://raw.githubusercontent.com/SMerrony/tello/master/flightCommands.go),
[TelloLib](https://raw.githubusercontent.com/Kragrathea/TelloLib/master/TelloLib/Tello.cs).

Skupna operaterska zanka v `ui/landing.py` zapiše `flight.json` pred pozivom
in ponovno ob `PRISTAL`, tik pred sprostitvijo nadzora. Tako vključi tudi
telemetrijo med čakanjem na vnos. Ohrani zadnjih 2000 vzorcev. Zapis
`landing_unconfirmed=true` opisuje stanje pred potrditvijo. Izpad diska,
zveze ali ustavitev procesa lahko še vedno pustijo nepopoln zapis.
Preveriti je treba konec spusta in operatersko pot. Simulirani pytest/fake transport
preverjajo programsko vedenje in obliko paketov, ne zanesljivosti fizičnega pristanka.

## Laboratorijski primeri

[photo_preflight.py](../examples/test_speed/photo_preflight.py) shrani
pasivni pregled native telemetrije brez vzleta in zajema slik.

[native_hover_landing.py](../examples/test_speed/native_hover_landing.py) je
nadzorovan preizkus pristanka brez fotografij in brez vodenja prek OptiTracka.
Uporabi ga samo v zavarovanem laboratoriju z neodvisnim fizičnim obvladovanjem
in po ponovnem vklopu drona. Pred vzletom preveri tla, mirujoče motorje in
prostor ter potrdi z `VZLET`. Po poskusu pristanka povezava ostane odprta.
`LAND` zahteva nov poskus, `PRISTAL` dovoli zaključek šele po fizični potrditvi
tal in mirujočih motorjev. Ob prekinitvi ali koncu vhoda v potrditveni zanki
ostane povezava odprta. Rezultate najdeš pod `data/speed_tests/native_landing_*/`.
`flight.json` beleži zgodovino telemetrije, pošiljk in odgovorov.

[photo_hover.py](../examples/test_speed/photo_hover.py) je eksperimentalni
foto let za zavarovan laboratorij z opazovalcem in neodvisnim obvladovanjem.
Pred povezavo pripravi ločeni mapi `preflight/` in `capture/`. Načrt vključuje
15 JPEG low, najmanj 1 s med začetki zahtev in 0,5 s po prejemu. Ob napaki
ali prekinitvi poskusi pristati. Če pristanek ostane nepotrjen, ohrani
povezavo do fizične potrditve operaterja. Foto let odloži do priprave popolnega
beleženja pristanka po foto napaki.

## Preizkus SDK z OptiTrackom

V dnevniku 10. decembra so po prekoračitvi odmika tudi neuspešni poskusi
pristanka SDK brez odgovora. Iz tega zapisa ni mogoče potrditi fizičnega
pristanka. Nova koda ni bila preizkušena na dronu. Pred ponovitvijo potrebuješ
zavarovan laboratorij, opazovalca in dogovorjeno neodvisno fizično obvladovanje.

1. Najprej na tleh potrdi telo, smer nosu, predznake in skalo pri vsaj dveh
   različnih zasukih. Izmeri odmik osi markerjev in optičnega središča kamere.
   Preveri starost in kontinuiteto poz, časovni zamik ter izpad s prekritjem markerjev.
2. Ločeno potrdi zvezo SDK, mirno lebdenje in zapis do fizičnega pristanka.
   Ob nepotrjenem pristanku ali prekinjanju sledenja odloži meritve poti.
3. V nadzorovanem preizkusu izmeri vsak kanal posebej v obeh smereh pri
   dveh zasukih in vsaj treh ponovitvah. Uporabi majhne ukaze znotraj ±10.
   Zapiši čas pošiljanja, poze in odziv po vrnitvi na nič. Od hitrosti odštej
   drift pred ukazom, obrni XZ v okvir telesa in deli z RC. Mediani ustaljenih
   odzivov LR in FB sta stolpca M. Ločeno oceni UD gor/dol in odviti yaw.
   Zabeleži mrtvo območje, zamik do začetka gibanja in čas zaviranja.
   Če odziv ni ustaljen ali se predznaki ne ujemajo, kalibracije ne uporabi.
4. Za vrednotenje kratkega premika po kalibraciji primerjaj vsaj tri ponovitve držanja in kratkega premika
   pri enakih pogojih. Beleži napake po oseh in zasuku, nasičenje, prenihaj,
   doseganje cilja in vrnitev ločeno. Izgubo povezave preverjaj v simulaciji.

Izhodišče za preverjanje v modelu je 20 Hz, Kp/Kd za XZ 0,50/0,04,
Y 0,65/0,36 in yaw 0,60/0,14 (Kp v s⁻¹, Kd brez enote). Filtriranje
hitrosti naj ostane 0,20 s, za Y 0,10 s. Začni z mirujočo referenco brez
predkrmiljenja. Pri uglaševanju lahko ponoviš [preizkus občutljivosti](MERITVE.md#občutljivost-na-ojačenje-in-zamik)
z izmerjenimi odzivi. Ob izgubi obvladljivosti prekini let.

Za kratek preizkus po umiritvi veljajo omejitve 20 cm od prve in od umirjene poze, največ 3 cm
v −X od izhodišča, 15° zasuka, RC ±10, obrat najpozneje pri 4 s in konec
pri 8 s od vrnitve ukaza za vzlet. Veljajo tudi preverjanje baterije, ročna
potrditev in pristanek ob napaki.

### Nadzor enega kroga SDK

[Postopek in ukazi](UPORABA.md#nadzorovani-fizični-oblet) veljajo izključno za
en ali več vodoravnih krogov z operaterjem. [Prvi fizični poskus](MERITVE.md#fizični-poskus-15-decembra-2026)
je pokazal neskladje smeri nosu in izračunanega zasuka. Pred ponovitvijo
razjasni preslikavo osi na tleh. Pred vnosom VZLET preveri naslednje.

- Motive podaja metre in +Y navzgor. Za oblet `physical_orbit.nose_axis`
  določa lokalno smer nosu. Oceno −Z za TELLO_RB preveri na tleh pri
  dveh zasukih po [navodilih](UPORABA.md#nadzorovani-fizični-oblet).
  Potrdi identiteto, predznak yaw, UD
  ter odziv in zaviranje. Lokalna LR/FB preslikava je izbirna in mora ustrezati
  SSID, strežniku in telesu. Brez nje se uporabi edini izmerjeni odziv tega
  drona (FB+10: 1,29 cm/s na enoto RC), enak za LR; LR ni preverjen.
  Pri napačnih oseh lahko regulator poveča odmik. Preveri obvladljivo lebdenje, ročni izhod in pristanek.
  Kalibracija zamika in odmika kamere je potrebna za metrično interpretacijo slik.
- Izmeri dovoljeni kvader za središče telesa. Meje že zmanjšaj za velikost drona,
  zamik, drift in zavorno pot. Prepovedani navpični valj zajema objekt, podstavek
  in dodaten odmik `clearance_m` z enakimi rezervami. Preveri prosto vzletno
  navpičnico ter prosta tla za pristanek kjerkoli vzdolž prihoda in obleta.
  V prostoru leta in padca naj ne bo ljudi. Zagotovi opazovalca in dogovorjeno
  neodvisno fizično obvladovanje. Program drugih ovir ne zaznava.
- Preveri dejansko višino po vzletu in porabo pri primerljivi bateriji z videom.
  Predvidi rezervo za spust. Rok do zahteve LAND teče od zahteve za vzlet.
  Niti izpad niti ročni postopek ne podaljšata časa za RC.

Pred vzletom se preverijo celoten krog tudi med točkami, začetna poza pod
ciljno višino, razdalja do kroga, proračun in svežina meritev.
Pri `height_reference: launch` se cilj in obe meji Y pred potrditvijo enkrat
prištejejo izmerjenemu Y telesa na vzletišču. Preveri izpisani absolutni
interval glede na tla in strop, posebej pri vzletu z dvignjene podlage.
Pri `absolute` ali manjkajočem ključu ostanejo vrednosti v sistemu Motive.
Spodnja meja leta velja po vzletu, ko je zahtevan tudi izmerjen dvig.
Tla in mirujoče motorje potrdi operater. Za delni poskus se čas omeji z
ocenjeno porabo do baterijske meje. Dejanska telemetrija ostane odločilna.
Po vrnitvi vzletnega klica se preverita dejanska višina v dovoljenem območju
in nova zvezna poza istega telesa in seje. Prihod se ponovno izračuna iz
izmerjene poze. Skripta preverja meje med vodenjem pri 20 Hz. Med blokiranim
vzletom in pristajanjem ne more poseči v gibanje. Prezgodnji ACK ali izpad
povezave lahko onemogoči uspešno izvedbo. Obvezno ostani pri konzoli.

Krmilni ukazi so omejeni na ±10, pri obletu na ±20. Zamuda termina RC (pri obletu 0,2 s), iztek časa,
neustrezna baterija, zastarela telemetrija SDK (0,35 s), zamenjava telesa
ali seje, kršitev kvadra ali odmika vodijo v postopek pristanka.
Regulator pri neveljavni, prestari (>80 ms) ali nezvezni pozi zamrzne
napredovanje in zahteva nevtralni RC. Za obnovo potrebuje tri nove skladne
poze v 0,20 s. Nevtralni RC ne jamči mirovanja. Samodejnega reconnecta ni.
Zveza SDK temelji na telemetriji, vsakega posameznega RC ni mogoče potrditi.

Če dron uhaja, se nevarno približuje oviri ali ga ni mogoče obvladovati,
operater zahteva LAND s preslednico ali Esc. Ctrl+C med vodenjem prav tako
sproži poskus pristanka. E izrecno zahteva takojšnjo ustavitev motorjev s
tveganjem padca. Samodejnega EMERGENCY ni. Po vsakem poskusu vzleta ostanejo
SDK, sprejem in Wi-Fi na voljo za LAND, RECONNECT in ročni EMERGENCY do
vnosa PRISTAL po fizičnem pregledu tal in mirujočih motorjev. Tudi uspešen
ACK ne odpravi te zahteve. Tipke med blokiranim klicem niso odzivne.

**Nadzor vzleta, prevzem in sledenje pri obletu.** `physical_orbit fly`
ima eno pot ([PRVI_OBLET.md](PRVI_OBLET.md)). Med blokiranim čakanjem
na ACK vzleta (firmware, 1,7–3,7 s lebdenja brez ukazov) lastniška nit
preverja operaterja, baterijo, rok 8 s, zveznost poz, kvader obleta, valj
objekta in **projekcijo dotika**: LAND brez RC se zahteva, ko krog s
polmerom |v|·T + ½·0,03 m/s²·T² okoli trenutne poze (T = 0,7 s + h/0,38 m/s,
v iz zadnjih 250 ms) ni več v kvadru zunaj valja `object_radius_m + clearance_m`.
Smer gibanja med spustom ni napovedljiva: 17. 12. pri prvem obletu se je
obrnila in točko s konstantno hitrostjo zgrešila za 62 cm; razdalja je v vseh
treh spustih ostala pod |v|·T + ½·a·T². Isto preverjanje velja ob prevzemu in med
stabilizacijo. Laboratorijski radij 0,5 m okoli vzletišča velja samo za
preizkus držanja točke, ne za oblet; oblet uporablja svoj preverjeni kvader.

Po ACK referenca začne v **izmerjeni** pozi in regulator dobi izmerjeno
hitrost. Isti regulator (`_PoseHold`, trenutno RC ±20, Kp 1,5 1/s, Kd 1,0 iz `physical_orbit.controller`, integral 0,1 1/s² z omejitvijo
0,10 m/s in brez navijanja v nasičenju) drži to pozo, dokler odmik ni
≤ 10 cm in hitrost ≤ 4 cm/s 1 s (najmanj 2 s, največ 12 s), sicer LAND.
Izguba sledenja v stabilizaciji prekine let. Med prihodom in obletom
referenca počaka, ko dron zaostaja več kot 12 cm; več kot 30 cm odmika
ali 20 s čakanja vodi v LAND. Let se konča, ko izmerjeni azimut preleti
360° ali referenca (360° + 12°) poteče. Zamuda posameznega termina RC do
0,2 s je pri obletu dovoljena (prejšnji ukaz velja dlje, pri ±20 največ
približno 5 cm); večja zamuda vodi v LAND. Drugi preizkusi ohranijo 25 ms.
**Možnosti leta** ne razširijo nobene meje. `--strategy improved` množi hitrost reference s faktorjem
0,4 do 1,0 glede na napako položaja, zasuk in ostrino; nikoli ne preseže `speed_m_s`, meja 30 cm, čakanje in rok
leta ostanejo. `--heights` in `heights_y_m` zahtevajo, da so vse višine v `y_bounds_m`; menjava višine poteka
navpično na krogu, nikoli čez predmet. Pot, ki ne gre v `max_flight_seconds`, je zavrnjena pred vzletom.
`--recapture` leti po krogu do manjkajočih odsekov in velja za isti predmet, središče in višine. Navpični odziv pri
menjavi višine **ni izmerjen**, zato prve lete opravi z eno višino na let. `physical_orbit record`
odpre video in OptiTrack, ne pošlje vzleta ali RC in traja največ 120 s, ker se Tello na tleh brez pretoka zraka segreva.
Pri kalibraciji z dronom v roki snemi propelerje.

RC je pri obletu omejen na 20 (Janov uspešni oblet je stalno letel LR 18–23, največ 26;
`docs/lab/2026-12-17_flight20.md`), pristanek in fizična potrditev sta nespremenjena.
Program ne zagotavlja zavorne poti ali varnega leta.

Odmik od reference, zameglitev in izgubljene slike so podatki za analizo.
Sami po sebi ne pomenijo izgube obvladljivosti. Ne čakaj na boljši posnetek
ali uspeh simulacije, kadar je potreben pristanek. Ohrani tudi delne rezultate.


### Eksperimentalno jedro kalibracijskega preizkusa

`examples/drone/optitrack_calibration.py` je nadzorovan laboratorijski
preizkus z enim impulzom na vzlet. Uporablja obstoječe `wait_for_stable_hover` in
`within_step_limits`, zahteva eksplicitno potrditev in en izoliran
kanal znotraj obstoječe RC meje. Zapisovalnik je odprt pred vzletom in
med zaključevanjem leta. Napaka sledenja, snemalnika, prekoračitev
mej ali napaka ukaza prekine preizkus. Jedro ne uvaja novega watchdog-a.
Izoliran impulz in nevtralni interval po njem ne pomenita regulirane
vrnitve na začetno točko. Obstoječa asimetrična meja -X ostane; zato
lahko zavrne tudi namerni negativni odziv. Ne sproščaj je brez pregleda.
SDK cleanup ob nepotrjenem pristanku zadrži backend. Po uspešnem ACK
kalibracijska seja ostane odprta do vnosa `PRISTAL` po fizični potrditvi.
Meni zahteva ločeno potrditev pred vsakim vzletom. Pri napaki se seja
zaključi po postopku za pristanek in ne prispeva v preslikavo. Živa
vstopna točka še ni preverjena na dronu.
Pred vzletom mora ukaz prestati tudi nastavljeno mejo gonilnika. Snemalnik
mora v 100 ms zapisati novo meritev. Če zapis zaostaja več kot 100 ms,
se preizkus ob naslednji kontroli prekine. Pri kalibraciji in kratkem premiku
se po poizvedbi o bateriji in premoru SDK tik pred vzletom ponovno preveri
nova zvezna poza istega telesa in seje, stara največ 80 ms. Preverjanje je
sinhrono. Med blokiranim vzletom, pristankom ali operacijo diska ni zagotovila
o odzivnem času. Celoten preizkus na fizičnem sistemu ostaja odprt.


Preslikava za premik +10 cm zahteva po tri sprejete meritve na kanal, smer in
začetni zasuk. Dve skupini morata biti oddaljeni približno 90°. Analiza
zavrne šibek ali slabo določen odziv, neskladne ponovitve in skoraj vzporedna
stolpca. Regulacijski preizkus prebere preslikavo pred odpiranjem povezave.

### Ročni SDK EMERGENCY in kritična meja

Med umirjanjem in RC zanko kratkega preizkusa je v Windows konzoli
tipka E ročni ukaz EMERGENCY. Ustavi motorje brez potrditve in lahko
povzroči padec drona. Po ukazu ali neuspelem pristanku so nadaljnji
RC ukazi in ponovni vzlet blokirani. Povezava ostane odprta do
fizične potrditve PRISTAL. V recovery zanki sta na voljo LAND in
ročni EMERGENCY. Program ob izgubi sledenja ali prekoračitvi omejitve
še vedno samodejno poskusi pristati, ne izključi motorjev.

Obstoječa meja 20 cm ostaja nespremenjena. Odmik 30 cm je kandidat
za kritično mejo v zavarovanem laboratorijskem prostoru, ne potrjen
samodejni prag. Pred avtomatizacijo je treba oceniti hitrost, zamik,
zavorno pot, kakovost meritev in območje varnega padca; pri obletu
uporabiti mejo dovoljenega prostora, ne odmika od začetka.
Tipka ni neodvisni watchdog: med blokiranim SDK klicem, zamrznitvijo
procesa ali izgubo Wi-Fi ne zagotavlja odziva. Potrebna sta opazovalec
in fizično zavarovan prostor brez ljudi v območju leta oziroma padca.
Po blokadi tudi zaključevanje zanke in operaterski LAND ne pošljeta RC=0.
V običajnem letu prekinitev med pošiljanjem RC=0 še vedno sproži poskus LAND.
Primeri `drone_hover`, `drone_movement`, `optitrack_step` in jedro kalibracije
ob nepotrjenem pristanku ohranijo operatersko zanko znotraj kontekstov gonilnika
in Wi-Fi. Pri lastnem klicu `flight()` mora to zagotoviti klicatelj.
Konzolni preizkus tipke in strojna validacija ostajata odprta.


### Eksperimentalna obnova povezav (offline)

`scripts/simulation/connection_recovery.py` je odločitveni avtomat brez strojnega I/O.
Ob izgubi veljavne poze ustavi napredovanje reference in zajem; odločitev
HOLD zahteva nevtralne RC le ob potrjeno razpoložljivi SDK komunikaciji.
Nevtralni RC ni dokaz mirovanja ali držanja položaja. Če manjkajo markerji,
ne zahtevaj ponovnega odpiranja delujočega NatNet sprejema. Pri ugotovljeni
izgubi transporta avtomat izda eno zahtevo za NatNet reconnect na epizodo.
Za Tello izda največ tri zahteve na epizodo, vsaj 0,5 s narazen in brez
vzporednih poskusov. Celotno okrevanje ima največ 5 s in ne podaljša
obstoječega absolutnega roka leta. To so eksperimentalne meje odločanja,
ne zagotovljeni časi omrežnih operacij.

Nadaljevanje zahteva tri nove različne veljavne okvirje istega telesa in
seje, preverjeno varno območje, svežo telemetrijo, stanje leta in
pripravljenost regulatorja na varen ponovni zagon. Avtomat prejme
preverjene pogoje od izvajalnika.
Ob prekoračitvi varnega območja, roka ali proračuna poskusov je ABORT
dokončen. Zunanji izvajalnik mora nato preiti v obstoječi postopek
pristanka/recovery; samodejnega EMERGENCY ni. Pri nedosegljivem dronu
niti LAND niti EMERGENCY nista zagotovljena.

Ponovljeni okvir med normalnim napredovanjem sproži HOLD. Med obnovo
se prej videni okvirji, tudi tisti iz časa nedosegljivosti SDK, ne štejejo
znova. Vrnitev na starejšo sejo ne odobri nadaljevanja. Meja 200 ms v
regulatorju in meje kratkega preizkusa ostajajo nespremenjene.


### SDK reconnect in offline priklop regulatorja

`TelloDriver.reconnect(max_attempts=3, timeout_seconds=5.0)` je
sinhrona operaterska obnova že izbranega SDK backenda izven aktivnega
leta ali v zadržanem stanju po napaki. Ne zapira ali ponovno ustvarja
DJITelloPy objekta, ne spreminja protokola in ne pošilja RC, vzleta,
pristanka ali EMERGENCY. V največ treh poskusih zahteva odgovor
na command in veljaven številski odgovor battery?, nato nov
telemetrijski paket. Omejitev 5 s je logični rok. Čakanje na vsak odgovor
pri obnovi ima svoj monotoni rok do 0,5 s. Čas razporejanja niti,
beleženja ali pošiljanja lahko preseže rok. UDP odgovori niso korelirani s posameznimi
zahtevami, zato niti obnovljena komunikacija ne dokazuje izvedbe
ukaza ali stanja leta. Obnova ne odpravi blokade RC/vzleta ali
potrebe po fizični potrditvi pristanka. V operaterski zanki SDK je
dodan ročni RECONNECT; vsak operaterski klic ima svoj proračun.
Če je WLAN odklopljen, ga mora operater najprej obnoviti.

Zasebni adapter uporablja vtičnico in sprejemnike DJITelloPy 2.5.0.
Pred pošiljanjem ukaza z odgovorom izprazni staro vrsto, zahteva celoten
`ok` pri krmilnih ukazih in obide celoštevilsko omejitev čakanja knjižnice.
Pozen paket, ki prispe po praznjenju vrste, ostaja dvoumen. Ob nepotrjenem
vzletu poskusi pristati in zahteva PRISTAL tudi po prejetem `ok`.
Privzeti `flight()` po uspešnem LAND zaključi na podlagi ACK.
[Horizontalni preizkus](UPORABA.md#horizontalno-držanje-in-vrnitev-nad-vzletišče) tako kot oblet zahteva
PRISTAL tudi po ACK. Med čakanjem na odgovor za vzlet horizontalni preizkus
redno bere predpomnilnik telemetrije in preverja poze ter tipke. Ob prekinitvi
nepotrjenega vzleta najprej zapusti čakanje, nato poskusi LAND brez vmesnega
RC. Po ročnem EMERGENCY ostane samo operaterska obnova. Blokiranega
omrežnega klica ali čakanja na odgovor LAND ta nadzor ne prekine.
Samodejni LAND iz `end()` ali
destruktorja knjižnice je preprečen. Zapiranje je izrecna naloga lastnika
seje. Ponoven vstop v SDK ne ustvari novih sprejemnih niti in ne more
popraviti že ustavljene sprejemne niti knjižnice.

`TelloDriver.telemetry_status()` bere predpomnilnik brez omrežnih
ukazov. Pri pripeti različici DJITelloPy 2.5.0 receiver zamenja slovar
za vsak paket (glej upstream tag 2.5.0), ne doda časa prejema.
Zaznavanje zamenjave objekta in prejšnji monotoni čas branja podata
konservativno oceno starosti ob rednem branju; prvi prebrani paket
ni dokaz svežine. Privzeta eksperimentalna meja je 0,35 s.
To ni neodvisni watchdog ali dokaz zdravja poti ukazov.

`scripts/simulation/recovery_tracking.py` v offline testih poveže avtomat z
dejanskim `_PoseHold` in `TimedTrajectory`. Med HOLD/ABORT
ne napreduje čas reference, zajem je blokiran. Ob vrnitvi treh svežih
poz v istem telesu/seji, veljavnih zunanjih pogojih in varnem območju
se regulator ponovno inicializira, referenčna hitrost naraste v 0,5 s.
Dovoljenje za zajem še ni geometrijska ali časovna potrditev slike.

### Neblokirajoči nadzor v simulaciji

`scripts/simulation/recovery_watchdog.py` izvaja nadzor ob vsakem krmilnem koraku.
Začne z nepreverjeno zvezo. Zahteva razpoložljiv Wi-Fi, živi sprejemni
niti SDK, točen odgovor na `command`, veljavno baterijo in zamenjavo
telemetrijskega slovarja po obeh odgovorih. Za vsako fazo velja največ
0,5 s znotraj skupnega roka. Vsak nov poskus odobri isti avtomat.
Med delovanjem simulacija po približno sekundi znova poizve po bateriji,
da zazna tudi nemo pot odgovorov ob sveži telemetriji. Meritev pod
nastavljeno mejo iz telemetrije ali odgovora sproži dokončno prekinitev.
Posamezne izgube RC brez odgovora tako ni mogoče zaznati.

Stanje NatNeta `NO_DATA`, `STALE` ali ustavljena sprejemna nit sproži
obnovo. Neveljavno sledenje ob živem toku sproži samo premor. Po obnovi
je potrebna novejša seja z meritvijo, prejeto po uspešnem koncu klica.
Simulacija mora ob vsakem koraku izrecno potrditi stanje leta in
pripravljenost regulatorja ter zagotoviti preverjanje območja.
Obnova ne premakne roka leta. Zajem je dovoljen šele po koraku
`recovered`, če so pogoji še vedno izpolnjeni.

Simulirani UDP vsaki poizvedbi dodeli ločen naslov za odgovor v obliki
povratne funkcije. Pozni odgovori ostanejo pri stari zahtevi. Te lastnosti
skupna vrsta DJITelloPy nima. Pošiljatelj zavrže preklicane in prepozne
zahteve, za RC velja 25 ms. Pri blokiranem pošiljanju ne kopiči gibov.
ABORT zahteva LAND. Ročni EMERGENCY ima prednost tudi pred čakajočim LAND.
Že začetega klica ni mogoče prekiniti. Če se ne vrne, se lahko zadrži tudi
nujni ukaz. `stop_call.succeeded` označuje le vrnitev klica pošiljanja.
Nadzor potrebuje delujočo krmilno zanko. Ne varuje pred ustavitvijo procesa.

**Omejitve fizične obnove.** V pregledani DJITelloPy 2.5.0
`threads_initialized` velja za ves proces. Konstruktor ročic niti ne shrani
na objekt. Ob izjemi sprejemna zanka konča delo, zastavica ostane nastavljena.
Ukazna vtičnica je skupna, vtičnica za stanje je lokalna sprejemni niti.
Ponastavitev zastavice ali vzporedna nova seja lahko podvoji sprejemnike
ali povzroči spor za vrata. Simulacija preverja znane ročice niti in
ne posega v globalno stanje knjižnice. Testa uporabljata obe dejanski
sprejemni funkciji s simuliranima vtičnicama.

Windows `drone_wifi` preverja povezavo s SSID in nato pot IPv4 v omrežju
Tella. Vsako čakanje ima po trenutnih nastavitvah do 20 s. Ponovni vstop
v ta kontekst med obnovo bi lahko presegel rok ali obnovil napačno prejšnje
omrežje. Simulacija prejme stanje pripravljenosti omrežja od zunaj in po
vrnitvi zahteva nove odgovore SDK. Dejanskega preklopa Wi-Fi, ponovnega
zagona niti in samodejnega nadaljevanja fizičnega leta ne izvaja.
Ostajajo fizična meja 200 ms, operatersko ukrepanje in zadržanje povezave
ob nepotrjenem pristanku. [Meritve in ponovitev](MERITVE.md#offline-nadzor-povezav).
