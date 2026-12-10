# Native let: incident, varovala in dokazi

Posodobljeno: 1. 11. 2026. Pred spreminjanjem strojnega vodenja preberi ta dokument.
Trenutni status je v [PROJECT_CONTEXT](../../PROJECT_CONTEXT.md).

## Incident 174906

Seja `data/speed_tests/photo_hover_20261101_174906_675682`: dron je po vzletu ostal
v zraku, uporabnik ga je fizično spravil na tla. Potrjeni programski napaki:

1. preflight.json je bil v isti mapi, za katero je foto runner šele po vzletu
   zahteval praznost; nastal je FileExistsError.
2. Cleanup je zavrgel guard/stanje leta in obnovil Wi-Fi kljub nepotrjenemu pristanku.

send_result=True za LAND ni dokaz pristanka. Zadnji podatki so bili height9,
em_sky1/fly_mode11. Brez packet trace ni mogoče dokazati vseh dejanskih pošiljk.
Vpliv nevtralnega STICK heartbeat ali izgubljenega LAND ostaja hipoteza.

## Obvezna pravila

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

Naslednja odprta naloga je beleženje CELOTNEGA pristanka po foto napaki ter
preverjanje operaterske poti in watchdoga. Simulirani pytest/fake transport
preverjajo programsko vedenje in obliko paketov, ne zanesljivosti fizičnega pristanka.

## Laboratorijski primeri

[photo_preflight.py](../../examples/test_speed/photo_preflight.py) shrani
pasivni pregled native telemetrije brez vzleta in zajema slik.

[native_hover_landing.py](../../examples/test_speed/native_hover_landing.py) je
nadzorovan preizkus pristanka brez fotografij in brez vodenja prek OptiTracka.
Uporabi ga samo v zavarovanem laboratoriju z neodvisnim fizičnim obvladovanjem
in po ponovnem vklopu drona. Pred vzletom preveri tla, mirujoče motorje in
prostor ter potrdi z `VZLET`. Po poskusu pristanka povezava ostane odprta.
`LAND` zahteva nov poskus, `PRISTAL` dovoli zaključek šele po fizični potrditvi
tal in mirujočih motorjev. Ob prekinitvi ali koncu vhoda v potrditveni zanki
ostane povezava odprta. Rezultate najdeš pod `data/speed_tests/native_landing_*/`.
`flight.json` beleži zgodovino telemetrije, pošiljk in odgovorov.

[photo_hover.py](../../examples/test_speed/photo_hover.py) je eksperimentalni
foto let za zavarovan laboratorij z opazovalcem in neodvisnim obvladovanjem.
Pred povezavo pripravi ločeni mapi `preflight/` in `capture/`. Načrt vključuje
15 JPEG low, najmanj 1 s med začetki zahtev in 0,5 s po prejemu. Ob napaki
ali prekinitvi poskusi pristati. Če pristanek ostane nepotrjen, ohrani
povezavo do fizične potrditve operaterja. Foto let odloži do priprave popolnega
beleženja pristanka po foto napaki.
