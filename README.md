# Sarsat_RM-08

> **Ce dépôt est le portage sur le Radtel RM-08** (mobile Kediheng C8000,
> AT32F403A, deux BK4829, SI4732, écran paysage) du firmware **Sarsat_RD-55**,
> dont la description suit et reste valable pour les menus et les décodeurs.
> **En cours de développement.** Matériel, état, construction, format .binX et
> flashage : **[README_RM08.md](README_RM08.md)**.

# Sarsat_RD-55

> **Ce dépôt est le portage sur le Baofeng RD-55 Pro** (BF-5RH, microcontrôleur
> de type AIR32F103, circuit radio FD6818 aux registres de BK4819). Il part
> de Sarsat_DM-1701, dont la description suit et reste valable pour
> l'interface et les décodeurs.
>
> **État sur le RD-55 Pro** (essayé sur le poste) : écran, clavier, réception
> FM, tous les décodeurs, réglages et canaux mémoire conservés dans la flash
> externe (200 canaux créés depuis le poste, le n° 200 étant le canal APRS),
> émission au micro avec trois puissances, CTCSS et DCS dans les deux sens,
> 1750 Hz, émission APRS sur le canal 200 avec écoute préalable, GPS et
> SmartBeaconing, **émission SSTV** (Scottie 1, Martin 1, PD90, PD120, Robot 36) d'un
> logo ou d'une **photo reçue par Bluetooth**.
> Pas de DMR sur ce poste.
>
> **SSTV** (Modes → SSTV) : `Send` choisit le mode et émet sur la fréquence
> affichée, avec l'aperçu de l'image à l'écran ; `View` montre l'image ; `Band`
> met ou non le bandeau avec l'indicatif (`Call`) ; `Image` dit ce qui est en
> mémoire (logo du firmware, logo ou photo en flash externe) et y remet le
> logo ; `BT` ouvre la réception d'une image par Bluetooth, et se coupe après
> le transfert ou cinq minutes sans activité ; il est toujours éteint au
> démarrage. `View` se ferme par EXIT. En réception, un départ sur du souffle
> est abandonné après quelques lignes, et une image d'un autre mode qui
> commence pendant une réception prend la place de celle en cours.
> - Photo : JPEG de base (non progressif) jusqu'à 640×496, émis en pleine
>   définition en PD120 et réduit de moitié dans les autres modes ; 124 Ko au
>   plus. Décodeur : `platform/drivers/SSTV/jpgd.c`.
> - Envoi depuis un PC : `python3 tools/rd55_btsend.py photo.jpg` (paquet
>   Python `bleak`). Le protocole est décrit dans
>   `platform/drivers/BT/btlink_RD55.h` ; environ 1,4 Ko/s.
> - Envoi depuis un téléphone : application Android « MultiRX Link » (ex
>   « RD-55 SSTV », pour le RD-55 et le RM-08) du dossier
>   `android/` (photo de la galerie ou de l'appareil, cadrage, 640×496 ou
>   320×256, réglage de la qualité, débit et temps restant affichés).
>   Construction : `cd android && ./gradlew assembleRelease`.
> - Logo : `tools/sstv_logo.py` (table du firmware, ou `--bin` pour l'envoyer).
> - **Module Bluetooth** : pont série BLE « WX_UART2BLE » (service FFE0,
>   caractéristique FFE1) sur USART3, alimenté par PB7. Ce firmware le pilote
>   à **115200 bauds** ; le module sort d'usine à 19200. Le réglage se fait une
>   fois par Service → BTprobe (module relié au câble de programmation, PTT
>   inactif pendant ce temps), module non connecté : `at+baud=115200`. Pour
>   revenir au firmware d'origine : BTprobe sur 115200, puis `at+baud=19200`.
> - **Écran** : l'image écran tient sur un octet par point, faute de RAM.
>   Cet octet désigne une couleur 16 bits d'une palette de 256 tirée des
>   couleurs du thème (`tools/fb_palette.py` → `openrtx/include/core/fb_palette.h`,
>   à relancer après un changement de couleurs) ; les photos (View, aperçu
>   d'émission, image reçue) vont à l'écran en 16 bits sans passer par elle.
> - **APRS** : avec un fix GPS, la fiche d'une station reçue qui donne sa
>   position affiche sa distance et son cap. Quitter un mode ouvert depuis
>   le menu ramène au menu.
> - Tests sur PC : `tests/sstv_tx` (générateur, image, protocole Bluetooth),
>   `tests/jpgd` (décodeur JPEG contre celui de PIL), et l'audio produit se
>   décode avec `tests/decoders/test_dec sstv fichier.wav`.
>
> - Construction : `./build.sh rd55` → `release/sarsat_rd55.dat`
> - Flash : mode bootloader (PTT + les deux touches latérales à l'allumage),
>   puis l'outil `bl_flash.py` par le câble de programmation, 115200 bauds.
> - Sources propres au poste : `platform/targets/RD-55`, `platform/mcu/AIR32F103`,
>   `platform/drivers/*/*RD55*`.
> - Test sur PC du stockage en flash externe (modèle de flash SPI, coupures
>   d'alimentation simulées) : `tests/rd55_nvm`.
> - La flash externe n'est écrite que dans la fenêtre 0x1C0000–0x1CFFFF
>   (réglages, canaux) et dans la zone image 0x1D0000–0x1EFFFF (le firmware d'origine garde son image de démarrage à partir de 0x1F0000), prise seulement
>   si elle est vierge ; 0x190000–0x1BFFFF reste libre ; l'étalonnage d'usine
>   (0xC000–0xC4FF) est seulement lu.

## Sarsat_DM-1701

Firmware maison pour le **Baofeng DM-1701** (clone TYT MD-UV380) : radio FM
avec une interface au fonctionnement du firmware UV-K5 F4HWN v6, dans un thème
couleur « HUD », et six décodeurs qui tournent dans la radio sur l'audio plat
du récepteur :

| Mode | Décodage | Fréquence |
|---|---|---|
| SARSAT | balises de détresse 406 MHz, 1ʳᵉ génération (T.001) | 406.025 si hors UHF |
| APRS | AFSK 1200 Bd, AX.25, positions, statuts, messages | 144.800 si hors 144-146 |
| POCSAG | messageries POCSAG 512 / 1200 / 2400 Bd et FLEX 1600 / 3200 bauds (2 et 4 niveaux), numérique et texte | VFO |
| Sonde | radiosondes RS41, M10, M20 (position, télémétrie) | 403.000 si hors 400-406 et hors 430-440 (sondes modifiées pour usage radioamateur) |
| SSTV | 17 modes : Martin, Scottie, PD, SC2, Robot, N&B | VFO |
| ISM 433 | télécommandes EV1527/PT2262, CAME / Nice FLO 12 bits, codes tournants KeeLoq signalés, 35 sondes météo (inFactory, Nexus, Prologue, Rubicson, Auriol, LaCrosse, TFA…) | 433.920 si hors bande |

Il est construit sur [OpenRTX](https://openrtx.org) (drivers STM32F405,
AT1846S, HR_C6000, écran HX8353E, flash), sans le mode M17. Les décodeurs
viennent des projets [Sarsat_UV-K1-5_RP2040](https://github.com/f4dvk/Sarsat_UV-K1-5_RP2040)
(SARSAT, APRS, radiosondes) et UVLink (POCSAG, détecteur OOK), le SSTV de
[PicoSSTV](https://github.com/dawsonjon/PicoSSTV) (MIT).

> **Réception uniquement dans les modes.** Les décodeurs coupent le PTT. Une
> vraie alerte entendue sur 406 MHz doit être signalée aux autorités SAR
> (CROSS en France).

## Modification matérielle obligatoire

Le STM32 du DM-1701 n'a pas de chemin vers l'audio démodulé : il faut **un fil**
entre la **broche 9 de l'AT1846S** (sortie audio démodulée) et la **broche 18 du
STM32F405 (PC3)**, exactement le fil « RF → MCU » de la modification M17 du
[M17-Project/DM-1701_mod](https://github.com/M17-Project/DM-1701_mod) (étapes 1
à 3 : démontage, fil Kynar, rainure dans le dissipateur). Les autres étapes de
cette modification (micro → MCU, condensateur près du HR_C6000) ne servent qu'à
l'émission M17 et sont **inutiles ici**.

## Retevis RT3S / TYT MD-UV380

Le même firmware existe pour le **RT3S** (clone du TYT MD-UV380, même
électronique que le DM-1701 : STM32F405, AT1846S, HR_C6000, écran 160×128) :
`release/sarsat_rt3s_wrapped.bin`, cible OpenRTX MD-UV3x0, GPS en plus pour
les versions qui en ont un.

- **Modification** : seulement la partie réception de la
  [modification M17 du MD-UV380](https://github.com/OpenRTX/openrtx.github.io/blob/master/M17/mduv380_mods.md) :
  un fil Kynar 30 AWG de l'entrée **ADC_IVINP du HR_C6000** (jonction
  résistance / condensateur sur le dessus de la puce) à la **broche 18 du
  STM32 (PC3)**, en limant une rainure dans le picot du dissipateur. Les
  étapes micro (D102, EC151, C115, résistance de 50 kΩ) ne servent qu'à
  l'émission M17.
- **Touches** : le RT3S n'a pas de touche F2 ; le lanceur de modes s'ouvre
  avec **F1** (annonces vocales coupées, le réglage par défaut) ou par
  **MENU → Modes**.
- **Non testé sur un RT3S** : la loi de volume (registre 0x37 du HR_C6000) et
  les niveaux ont été mesurés sur le DM-1701, à vérifier.

## Compiler

Toolchain Miosix + meson + radio_tool, fournis par l'image Docker d'OpenRTX :

```sh
./build.sh            # les deux firmwares : sarsat_dm1701(_wrapped).bin, sarsat_rt3s(_wrapped).bin
./build.sh dm1701     # DM-1701 seul
./build.sh rt3s       # RT3S seul
./build.sh linux      # émulateur SDL (build_linux/openrtx_linux)
WAV=enregistrement.wav ./build.sh test   # test hôte du moteur SARSAT sur un WAV
make -C tests/decoders                   # banc hôte des six décodeurs (voir plus bas)
```

Taille : ~294 Ko de flash sur 848 Ko, ~23 Ko de RAM statique. Les tampons de
chaque mode ne sont alloués que pendant le mode (SARSAT ~45 Ko, SSTV ~55 Ko
avec l'image, sonde ~30 Ko, les autres moins de 15 Ko).

## Flasher

Le bootloader TYT d'origine reste en place (le firmware est chargé à
`0x0800C000`), le retour au firmware Baofeng est toujours possible.

1. Radio éteinte, maintenir **PTT + touche latérale haute**, allumer : la radio
   est en mode DFU.
2. `radio_tool -d 0 -f -i release/sarsat_dm1701_wrapped.bin`
   (RT3S : `sarsat_rt3s_wrapped.bin`)
   (ou le logiciel de mise à jour Baofeng, ou [dmr.tools](https://dmr.tools)
   avec le `.bin` enveloppé).

Les réglages et le VFO sont stockés dans le secteur 11 de la flash interne.
Après un firmware qui change la structure des réglages (c'est le cas de cette
version : décalage VFO, pas, DCS), ils reviennent une fois aux valeurs par
défaut.

## Affichage

Thème « HUD » commun à tous les écrans, en couleurs vives et contrastées pour
la dalle TFT : fond noir, panneaux bleu nuit à bords fins et coins coupés,
libellés clairs, ambre pour une valeur en cours de modification, barres en
dégradé thermique (bleu, cyan, vert, jaune, orange, rouge).

- **Couleurs** : chaque catégorie du menu a la sienne (Channels cyan, Radio
  vert, Audio ambre, Display violet, Modes magenta, Service orange) pour son
  icône et la barre de titre teintée de ses réglages. Dans les sous-menus,
  chaque réglage a sa propre couleur, d'après ce qu'il règle et non d'après
  sa catégorie (icône, case choisie, valeur, ligne d'aide) : pas en cyan,
  puissance et verrou TX en rouge, tonalités RX en vert, TX en ambre et
  orange, mémoires en bleu, luminosité en jaune, batterie en vert-jaune,
  DbmVHF en vert et DbmUHF en violet comme les bandes du VFO, chaque
  décodeur dans la couleur de son mode, Reset en rouge... Chaque mode a sa
  couleur (SARSAT rouge orangé, APRS magenta, POCSAG ambre, Sonde vert, SSTV
  violet, ISM cyan) dans le lanceur et sur son écran. Sur l'écran VFO / MR, la
  bande donne la teinte de la fréquence, du bandeau et des coins : VHF vert,
  UHF violet, ailleurs orange ; pas en ambre, squelch en vert ou rouge, largeur
  en violet (12,5 kHz en ambre).
- **Barre d'état** : capsule du mode ou du menu, verrou, jauge batterie avec
  le pourcentage de charge à côté (couleur de la jauge : vert, jaune sous
  40 %, rouge sous 20 %) et la tension devant (MENU → Display → BatTxt :
  VOLT+% par défaut, ou PERCENT pour le pourcentage seul) ; l'heure quand il
  reste la place après le titre (elle est toujours en bas de l'écran VFO).
- **VFO / MR**, style HUD futuriste : fond bleu nuit, traits fins et coins
  de visée, néon cyan et magenta, polices lissées (anti-aliasing) avec halo :
  Oxanium pour la fréquence et les valeurs, Rajdhani pour les textes (SIL Open
  Font License, `tools/fonts/`, générées par `tools/fonts.py`). Bandeau : onglet
  VFO / MR n, mode et bande, verrou, batterie. Ligne d'état : RX (vert) / TX
  (magenta) / STBY, fréquence d'émission si décalage, tonalité, sens du
  décalage, puissance. Fréquence en gros chiffres à halo dans un cadre à coins,
  « RX FREQ » ou le nom du canal. Mesures STEP / SQL / OFS (ou BW). Valeur S
  et dBm, puis le spectre audio ou un S-mètre de 22 segments inclinés du cyan
  au magenta avec maintien de crête. Comme sur l'UV-K5, le signal n'est
  affiché que squelch ouvert (« -- » et « --- dBm » sinon). Bas d'écran : APRS
  en fond et nombre de trames, heure.
- **Spectre audio** (MENU → Display → Spectre, ON par défaut) : à la place de
  la barre du S-mètre (une fine barre segmentée de 3 px garde le signal reçu,
  avec maintien de crête, au-dessus du spectre), 51 barres de ~77 Hz de 0 à 4 kHz (repères 1 à
  4 kHz), en dégradé thermique du bas vers le haut, crêtes en blanc qui
  retombent lentement. Il est calculé sur l'audio du discriminateur prise
  avant le squelch (FFT 512 points à 13,2 kHz, 3 raies de 25,8 Hz par barre,
  ~16 spectres par seconde, échelle fixe de -60 à -6 dB de la
  pleine échelle de l'ADC), il tourne donc aussi squelch fermé (souffle). La
  capture est la même que celle de l'APRS en fond, arrêtée en émission ; OFF
  rend la barre du S-mètre.
- **Luminosité** : plus de réglage (2026-11-15). Le rétroéclairage du
  DM-1701 / RT3S est sur une broche sans sortie PWM ; sa gradation par
  interruption de timer à 1 kHz découpait le courant des LED, ce qui
  s'entendait dans l'audio : peigne à 1 kHz à -25 dB sur les émissions
  lancées par le firmware (balise APRS, touche 1750, calibrations, relevé au
  SDR) et bruit en réception. Le rétroéclairage est maintenant allumé en
  continu ou éteint (BLTime), sans découpage ; BLMax et la fonction de
  touche BRIGHT sont supprimés.
- **Extinction de l'écran** (MENU → Display → BLTime, 5 s à 1 h ou OFF) : comme
  sur l'UV-K5, le rétroéclairage s'éteint après ce temps sans touche, se
  rallume sur une touche, en émission, à l'ouverture du squelch par un signal
  ou quand on tourne le volume. Le squelch tenu ouvert (MON, Sql 0) ne garde
  plus l'écran allumé indéfiniment. Le volume suit les zones de la loi de
  volume : à la butée la lecture saute de 0 à ~8 (Pot/reg), ce qui empêchait
  l'extinction ; dans la zone coupée (10 ou moins, audio rétabli à 16 ou
  plus) rien ne compte, en sortir ou y revenir rallume l'écran, au-dessus il
  faut un écart de 4 pas. Dans les
  modes (SARSAT, APRS, POCSAG, Sonde, SSTV, ISM), seul un décodage le
  rallume et relance le temps (trame, balise, lignes SSTV) : une porteuse ou
  le squelch ouvert ne le gardent plus allumé. En FM sur 144-148 MHz avec
  l'APRS en fond, comme le « Light on frame » de la v6 : voir AprsBL.
- **Menus** : grille d'icônes pour les catégories, puis une tuile par
  réglage (icône, nom, valeur courte), six par page avec des points de page ;
  la ligne du bas répète la valeur complète du réglage sélectionné. Un nom
  ou une valeur trop large pour sa tuile est écrit avec les lettres
  rapprochées d'un pixel, et coupé seulement s'il ne tient toujours pas
  (« DMR Mode » sortait de l'écran à gauche, « Repeater » perdait son r).
- **Marges d'écran** (MENU → Service → **Marg H** / **Marg V**) : la fenêtre
  de la façade du DM-1701 est un peu plus petite que la dalle et cache ses
  bords. Marg H laisse 0 à 6 px noirs à gauche et à droite, Marg V 0 à 4 px
  en haut et en bas ; tout l'affichage est dessiné dans la zone restante
  (graphics.c décale et découpe chaque pixel, SCREEN_W / SCREEN_H en donnent
  la taille). Les écrans suivent : largeurs relatives, tuiles et écran VFO
  resserrés en hauteur (le bas remonte davantage, le spectre perd jusqu'à
  2 lignes et ses barres les plus basses en fréquence, sous ~300 Hz), la
  tension puis le pourcentage de la barre d'état, le « MHz » et le point de
  porteuse des modes cèdent la place quand elle manque. Réglage appliqué en
  direct pendant la modification.

![VFO](docs/screenshots/01_vfo.png) ![Saisie](docs/screenshots/02_saisie.png) ![VFO VHF, APRS en fond](docs/screenshots/18_vfo_aprs.png)
![Spectre, souffle squelch fermé](docs/screenshots/22_vfo_spectre_souffle.png) ![Spectre, tons 1, 2, 3 et 3,9 kHz](docs/screenshots/23_vfo_spectre_tons.png)
![Menu](docs/screenshots/04_menu_icones.png) ![Channels](docs/screenshots/05_menu_channels.png) ![Modes](docs/screenshots/25_modes_couleurs.png)

## Fréquence et menu, comme la v6

- **Saisie** : on ne tape qu'**une** fréquence, 6 chiffres MHz.kHz
  (`1 4 5 5 0 0` = 145.500). La radio reste sur l'ancienne fréquence pendant
  la saisie et ne bascule sur la nouvelle qu'une fois celle-ci complète, au
  6ᵉ chiffre, ou sur **MENU** (chiffres manquants lus comme 0) ; la fréquence
  est ramenée dans les bandes et arrondie au pas. **EXIT** efface le dernier
  chiffre et abandonne quand il n'en reste plus ; les flèches, ou 2,7 s sans
  chiffre, abandonnent aussi, sans changer de fréquence.
- **Émission** : la fréquence d'émission suit le décalage réglé dans le menu
  (**TxODir** OFF / + / −, **TxOffs**). Un décalage qui sort des bandes bloque
  l'émission au lieu de passer en simplex en silence.
- **Menu** (touche verte) : grille de catégories, **HAUT/BAS** ou **1-6** pour
  choisir, **MENU** pour ouvrir. Dans une catégorie, **HAUT/BAS** passe d'une
  tuile à l'autre (et d'une page à la suivante), **MENU** passe la valeur en
  édition (tuile et valeur en ambre), **HAUT/BAS** la change, **MENU** valide,
  **EXIT** annule.

| Catégorie | Réglages |
|---|---|
| Channels | Step, Power (L 1 W / M 2,5 W / H 5 W), RxCTCS, RxDCS, TxCTCS, TxDCS, TxODir, TxOffs (chiffres DDD.DDD ou HAUT/BAS), W/N (WIDE / NARROW / DISC W / DISC N), ChList, Banks |
| Radio | Sql, F1Shrt, F1Long, MoShrt, MoLong, F2Shrt, F2Long (boutons latéraux), P1Shrt, P1Long, P2Shrt, P2Long (touches P1 / P2 du DM-1701) |
| Audio | Gain RX, Mic, Voice, Gain dec, DAC test, Pot/reg |
| Display | BLTime, BatTxt, Spectre, BootNm (nom de l'écran d'allumage) |
| Modes | les six décodeurs ; **APRS** ouvre un sous-menu : RX (le mode de réception), Send, Beacon, AprsFM, AprsPop, AprsBL, Call, SSID, Symbol, Lat, Lon, Path |
| Service | SysInf, Time, FrCali, DmrCal, AprCal, PwrL, PwrM, PwrH, Tone, DbmVHF, DbmUHF, BatCal, Marg H, Marg V, F Lock, SqlMes, AMBE, Reset, About |

Depuis un canal mémoire, TxODir et TxOffs agissent sur le canal lui-même ;
depuis le VFO, ils sont gardés dans les réglages comme sur la v6.

**W/N** choisit le mode FM : **WIDE** (25 kHz) et **NARROW** (12,5 kHz) en
audio voix (désaccentuation et passe-haut voix de l'AT1846S), **DISC W** et
**DISC N** en audio discriminateur, plat, sur la même largeur (désaccentuation
et passe-haut voix contournés, passe-bas voix gardé comme anti-repliement de
l'ADC). Le bandeau affiche alors « DISC » au lieu de « FM ». L'émission garde
toujours le profil voix avec pré-accentuation. DISC n'existe qu'en FM ; il
n'est pas lu du codeplug TYT (un canal mémoire s'ouvre en WIDE / NARROW, à
passer en DISC depuis le menu comme Power).

### VFO A / B

Deux VFO, comme la v6 : le bandeau affiche **VFO A** ou **VFO B**, et la ligne
du cadre de fréquence rappelle l'autre VFO à gauche de « MHz » (lettre,
fréquence, « D » s'il est en DMR). La fonction **A/B** (par défaut sur **P1**
court, programmable sur toutes les touches) échange les deux VFO ; chacun
garde sa fréquence, son mode FM / DMR, W/N, puissance, tons, et son propre
décalage d'émission (TxODir, TxOffs) et pas (Step). Chacun garde aussi son
choix VFO / MR, comme la v6 : un VFO laissé sur un canal mémoire y revient
quand on repasse dessus, et ce choix est repris à l'allumage. En MR le bandeau indique le VFO et le canal (« A M12 »), et le rappel de l'autre VFO affiche son canal (« B M5 ») s'il est en MR. Les deux VFO et le VFO affiché
sont enregistrés avec les réglages ; le premier démarrage de ce firmware
relit les réglages et le VFO de l'ancienne version (le VFO B part de la même
fréquence que le A), le premier enregistrement passe ensuite au nouveau
format. Depuis un canal mémoire, c'est le VFO mis de côté qui est enregistré
(avant, le canal mémoire prenait la place du VFO à l'extinction).

### Boutons latéraux et touches P1 / P2 programmables (comme l'UV-K5)

Les trois boutons F1, MONI et F2, et sur le DM-1701 les deux touches de face
**P1** et **P2**, ont chacun une fonction en appui court et une en appui long
(**MENU → Radio**), sur les écrans VFO / MR. Quand une fonction longue est
définie, la courte part au relâchement du bouton. P1 / P2 sont lues aux
positions de la matrice du clavier qu'OpenGD77 utilise pour le DM-1701 ; le
RT3S n'a pas ces touches.

| Fonction | Effet |
|---|---|
| OFF | rien |
| MODES | lanceur des modes |
| MACRO | menu macro d'OpenRTX (sur MONI : MONI maintenu + chiffre, appui long = verrouillé) |
| MON | squelch forcé ouvert / normal (« MON » en ambre dans le bandeau) |
| POWER | puissance L → M → H |
| W/N | largeur 25 / 12,5 kHz |
| LOCK | verrouillage du clavier |
| SPEC | spectre audio / barre du S-mètre |
| VFO/MR | bascule VFO ↔ mémoires |
| APRS / SARSAT | ouvre le mode |
| SCREEN | éteint l'écran tout de suite |
| - | ancienne fonction BRIGHT, sans effet (plus de gradation) |
| VOICE | répète l'annonce vocale |
| A/B | échange VFO A ↔ VFO B |
| BEACON | envoie une balise APRS (canal FM) |
| 1750 | émission de la tonalité 1750 Hz (ouverture de relais) tant que la touche est tenue, canal FM, 30 s au plus. La tonalité est générée par le STM32 sur le chemin étalonné de l'APRS, à 2,85 kHz d'excursion, alignée sur un AT-D878 (mesures au SDR) : à 1,1 kHz, niveau d'un Yaesu FT-2D, la tonalité à 1750 Hz n'ouvrait pas le relais d'essai ; le micro n'est pas transmis pendant ce temps. Sur un appui court elle part tout de suite ; placée sur un appui long, elle part au déclenchement de l'appui long et dure jusqu'au relâchement. Rien dans le haut-parleur : une fenêtre « 1750 Hz » s'affiche à l'écran pendant l'émission. **PTT tenu + touche 1750** : la tonalité remplace le micro sur l'émission en cours, sans couper la porteuse, puis le micro revient au relâchement de la touche (relais qui attendent la porteuse après la tonalité). **Service → Tone** règle la fréquence de la tonalité, 1700 à 1800 Hz (défaut 1750) : certains décodeurs de relais sont décalés (un Yaesu FT-2D qui ouvre le relais d'essai émet 1736 Hz) |

Par défaut : F1 court = MODES, F1 long = LOCK, MONI = MACRO (comme avant),
F2 court = MODES, F2 long = MON, P1 court = A/B, P1 long = VFO/MR, P2 court =
POWER, P2 long = W/N. Dans les modes, F2 garde son rôle de retour au
lanceur. Les fonctions sont rangées dans la fin inutilisée de l'ancien champ
M17 des réglages : pas de remise à zéro. Dans l'émulateur, **o** = P1 et
**p** = P2.

### Écran d'allumage

Logo HUD (globe, satellite sur son orbite, ondes d'une balise ; dessin
original `tools/splash.py`), le nom en grand avec halo (police Oxanium Bold,
`tools/fonts.py`), le modèle en ambre et les modes chacun dans sa couleur,
1,5 s. Le nom se règle dans **MENU → Display → BootNm** (12 caractères :
lettres, chiffres, - . /) : chiffres comme sur un téléphone (2 = ABC2…),
HAUT/BAS pour tous les caractères, # pour avancer, * pour effacer, MENU pour
enregistrer, EXIT pour annuler ; vide = « MULTIRX ».

**À propos** (MENU → Service → About) : le même logo, MULTIRX, la version
du firmware (étiquette git, suivie de « + » quand la compilation contient des
modifications non enregistrées), le modèle, la date de compilation et les
projets d'origine (OpenRTX, rtl_433).

![Allumage](docs/screenshots/26_allumage.png) ![Nom](docs/screenshots/27_nom.png) ![Boutons](docs/screenshots/28_boutons.png) ![À propos](docs/screenshots/29_a_propos.png)

![Édition CTCSS](docs/screenshots/06_edition_ctcss.png) ![Channels page 2](docs/screenshots/07_channels_page2.png)
![Modes](docs/screenshots/16_menu_modes.png) ![Audio](docs/screenshots/17_menu_audio.png)

### Squelch et étalonnages (menu caché de la v6)

- **Squelch** : niveaux **0 à 9** comme la v6 (0 = toujours ouvert). Il ne se
  fie plus au RSSI seul (sans antenne, l'AT1846S lit un RSSI qui ouvrait le
  niveau 1) mais à la **mesure de bruit** de l'AT1846S (octet bas du registre
  0x1B, comme OpenGD77) : une porteuse fait taire le souffle, le bruit chute
  et le squelch s'ouvre. Seuils mesurés sur le DM-1701 (souffle sans antenne
  ~66, signal faible ~62, signal fort ~4, retour au souffle en 0,1 s) :
  ouverture si le bruit reste ≤ 63 au niveau 1 (59, 54, 48, 41, 34, 26, 18,
  10 aux niveaux 2 à 9) pendant 90 ms, fermeture à 2 unités au-dessus du
  seuil ; le même critère allume le voyant de porteuse dans les modes.
- **Squelch en 12,5 kHz (N)** : l'AT1846S y lit le bruit environ 11 dB plus
  bas (seuils d'usine TYT du registre 0x48 : 62/60 en 25 kHz, 51/49 en
  12,5 kHz), le souffle tombe vers 55 et restait sous le seuil du niveau 1 :
  le squelch était toujours ouvert. Table propre au mode N, mêmes niveaux
  ramenés entre le souffle (~55) et le signal fort (~4) : ouverture ≤ 52 au
  niveau 1 (49, 45, 40, 34, 28, 22, 15, 9 aux niveaux 2 à 9). Les modes
  décodeurs restent en 25 kHz. SqlMes indique W ou N à côté du niveau.
- **Service** :

| Réglage | Effet |
|---|---|
| FrCali | calage du quartz de référence, pas de 0,1 ppm (±20 ppm), appliqué à chaque fréquence écrite dans l'AT1846S en réception et en émission ; la ligne du bas donne l'écart en Hz sur la fréquence courante |
| DmrCal | calage fin de la porteuse en émission DMR seule (registre 0x04 du HR_C6000, pas d'environ 20 Hz, ±2 kHz) : la FM se cale avec FrCali, le DMR ensuite avec celui-ci, à l'analyseur ; sans effet sur la réception |
| DbmVHF / DbmUHF | correction du RSSI en dB par bande (S-mètre, modes, champ affiché). Le RSSI est lu comme sur la v6 : moyenne sur 0,5 s, affichée deux fois par seconde ; le filtre RSSI interne de l'AT1846S est contourné (comme sur GD-77), il ne suivait qu'environ 7 dB d'un pas de 10 dB jusqu'au changement de fréquence suivant. Défauts du DM-1701 : -19 dB en VHF, -7 dB en UHF (relevé au banc) ; 0 sur le RT3S. |
| BatCal | correction de la tension batterie, pas de 10 mV (±1 V) |
| Marg H / Marg V | bord noir de 0 à 6 px à gauche et à droite (Marg H), de 0 à 4 px en haut et en bas (Marg V), pour une fenêtre de façade plus petite que l'écran (DM-1701) ; appliqué en direct pendant le réglage |
| F Lock | OFF : émission partout ; HAM : seulement 144-146 et 430-440 MHz |
| SqlMes | écran de mesure : courbes du bruit et du RSSI sur ~14 s (repère chaque seconde, plus long toutes les 5 s), seuils du niveau courant, état ouvert / fermé, niveau moyen du souffle, temps de récupération du bruit après un signal (« recup »), HAUT/BAS change le niveau en direct |

Pour régler le squelch : antenne débranchée, lire le bruit dans **SqlMes**
(il doit rester fermé au niveau 1), puis sur un signal faible noter la valeur
à laquelle il s'ouvre ; ces deux valeurs suffisent à recaler les seuils.

### DCS

Les 104 codes DCS normaux et inversés (D023N … D754I), en réception et en
émission, pour le VFO et pour les canaux mémoire (le codeplug TYT marque le
DCS par les bits 15 et 14 du champ de tonalité). Table et mot de Golay de la
v6 ; séquence de registres de l'AT1846S reprise d'OpenGD77 (bit clock 134,4 Hz
en 0x4A, mot de 23 bits en 0x4B/0x4C, détection par 0x3A, émission par 0x4E,
indicateur de détection en 0x1C). L'AT1846S n'a qu'un jeu de registres de code :
le mot de réception est chargé en réception, celui d'émission en émission.
**Non vérifié sur l'air.**

### Squelch à tonalité (CTCSS / DCS)

L'indicateur de détection de l'AT1846S n'est pas stable : la voix apporte de
l'énergie sous 300 Hz et l'indicateur retombe par moments pendant que la
station parle. Il est donc filtré avant de commander l'audio :

- ouverture après trois lectures positives de suite (environ 90 ms) ;
- une fois ouvert, une perte de l'indicateur est ignorée tant que la porteuse
  est présente, jusqu'à 700 ms ;
- porteuse disparue et indicateur absent : fermeture en 120 ms.

Avec le squelch à 0, la présence de la porteuse est jugée sur le bruit du
récepteur (seuil du niveau 1). Le voyant orange suit l'état filtré.

## APRS en fond, comme la v6

En FM, sur toute fréquence de 144 à 148 MHz (VFO ou canal), la radio décode
l'APRS pendant l'écoute normale, comme la v6 : l'audio du récepteur part aussi
vers l'ADC et le démodulateur APRS tourne en continu, sans seuil d'énergie (le
niveau dépend du Gain RX et de la désaccentuation de la FM ; au banc il décode
encore 12 dB sous le seuil du mode APRS, et 10 min de bruit pur ne donnent
aucune fausse trame). La capture s'arrête pendant l'émission et hors bande.

Deux démodulateurs tournent côte à côte, comme dans les TNC multi-décodeurs
(Dire Wolf) : l'un sur l'audio tel quel, l'autre avec la pente des deux tons
corrigée, une trame entendue par les deux n'étant comptée qu'une fois. En
écoute FM la désaccentuation de l'AT1846S est active (2200 Hz ~5 dB sous
1200 Hz pour un émetteur qui ne pré-accentue pas, digipeaters et igates par
la prise données) : le second chemin la compense. En mode APRS, puce à plat,
il désaccentue pour les émetteurs qui pré-accentuent (AFSK par la prise
micro). Au banc (20 trames, bruit ajouté) : fond VFO, AFSK désaccentuée, 6 →
20 trames à bruit modéré et 6 → 10 à bruit plus fort ; mode APRS, AFSK
pré-accentuée, 17 → 20 ; AFSK à plat inchangée. La v6 restreint aussi l'AFC
du BK4819 sur la bande APRS : l'AT1846S n'a pas de réglage équivalent
documenté. Garder la largeur W (25 kHz) sur 144,800 : en N la déviation
APRS (~3 kHz) est rognée.

- La capsule **APRS n** en bas de l'écran VFO / MR : trames reçues, repère
  magenta vif quand le décodeur voit le canal occupé, « NODEC » en rouge s'il
  ne tourne pas, « n err » en ambre pour les vraies trames (en-tête AX.25
  correct) au CRC faux.
- **Contrôle automatique de gain** : en écoute FM, l'audio capté suit le
  réglage Gain RX (c'est celui du haut-parleur) ; mesuré sur l'air à rms 43 /
  crête ~960 points sur un paquet S9 avec Gain RX baissé, plus rien n'était
  décodé alors que le mode APRS (gain propre) décodait. Les impulsions sont
  maintenant écrêtées à 6 fois le niveau moyen et l'audio ramené à ~400 points
  (gain 1 à 32, ~40 ms) avant les démodulateurs : le décodage ne dépend plus
  de Gain RX. Au banc, AFSK faible avec impulsions : 0-16 → 20 trames sur 20.
- **Fréquences APRS** : l'AGC rattrape le niveau, pas le rapport signal /
  bruit. Avec Gain RX baissé (le DAC du HR_C6000 est déjà à son minimum,
  -31 dB, au premier cran) les paquets tombaient dans le bruit de la carte
  (8/15 : aucun décodage). Sur 144,800, 144,390, 145,175, 144,640, 144,660,
  144,575 et 145,825 MHz (±6 kHz) avec l'APRS en fond, le gain RX de
  l'AT1846S est donc au moins celui des décodeurs (**Gain dec**, comme le
  mode APRS) pour les stations lointaines. L'audio suit le réglage **W/N** du
  VFO ou du canal (depuis le 2026-11-14 il n'est plus forcé à plat sur ces
  fréquences) : en WIDE / NARROW la désaccentuation ôte ~15-20 dB à l'AFSK
  avant l'ADC et le second démodulateur la compense ; en **DISC W / DISC N**
  (audio plat) il désaccentue pour les émetteurs qui pré-accentuent (au banc,
  souffle FM réaliste : AFSK plate 11 → 16 trames sur 20, pré-accentuée
  1 → 12), et les paquets sonnent plus clairs au haut-parleur.
  Le spectre audio est calculé par l'affichage, hors de la boucle audio.
- À chaque trame, l'écran se rallume et une fenêtre montre l'icône du
  symbole de la station, l'indicatif, le type, le chemin, la position et le
  texte, avec un compte à rebours ; une touche la ferme, **MENU** ouvre la
  liste (le mode APRS, qui garde les trames reçues en fond). Masquée pendant
  l'émission.
- Icônes des symboles APRS (fenêtre et cartes du mode APRS), dessinées au
  trait néon (`tools/aprs_icons.py`) aux couleurs standard de chaque symbole,
  celles du jeu de référence qu'utilise aprs.fi (hessu/aprs-symbols, relevées
  par `tools/aprs_colors.py`, seules les couleurs sont reprises) : voiture et
  piéton rouges, maison et digipeater (étoile) verts, météo bleue, etc. ; les
  symboles noirs (iGate, nœud) sont en gris clair, le noir ne se verrait pas
  sur le fond. Messages et télémétrie, sans symbole : couleur de catégorie.
  Symbole à caractère superposé (overlay, ex. `S#`, `1#`, `I&`, `R&`) : le
  caractère au centre de l'étoile ou du losange comme sur aprs.fi, sinon sur
  un badge.
- **MENU → Modes → APRS → AprsFM** : ON (défaut) / OFF ; **AprsPop** : durée de la
  fenêtre, 5 à 60 s ou OFF (défaut 10 s) ; **AprsBL** : FRAME (défaut, le
  « Light on frame » de la v6) : sur 144-148 MHz le squelch n'allume plus
  l'écran, seule une trame décodée l'allume avec la fenêtre, qui reste
  éclairée tout son temps, et l'écran s'éteint ~1 s après sa fermeture
  automatique ; RX : l'ouverture du squelch allume l'écran comme ailleurs.
  Fenêtre sur OFF : comportement normal, comme la v6. La même station
  reçue de nouveau dans les 30 s (son paquet répété par un digipeater) ne
  rouvre pas la fenêtre et ne rallume pas l'écran : seul le compteur de sa
  carte augmente.

![Fenêtre APRS](docs/screenshots/19_aprs_popup.png) ![Réglages](docs/screenshots/20_menu_aprsfm.png)
![Couleurs standard : iGate, maison, voiture](docs/screenshots/24_aprs_couleurs.png)

## Réglage de la puissance (Service → PwrL / PwrM / PwrH)

L'étalonnage d'usine de la puissance peut être loin des valeurs nominales
(relevé sur un DM-1701 : 0,5 W pour 1 W, 1,2 W pour 2,5 W, 3,5 W pour 5 W).
**PwrL**, **PwrM** et **PwrH** corrigent chacun un niveau (1 / 2,5 / 5 W),
en pas du DAC de commande de puissance (-120 à +120), séparément en VHF et
en UHF : la bande réglée est celle de la fréquence d'émission en cours.

Sur un canal FM, antenne fictive et wattmètre branchés : MENU sur la tuile
émet une porteuse pure à ce niveau, ▲▼ changent la correction (appliquée
tout de suite, brève coupure), MENU garde, EXIT annule ; arrêt automatique à
60 s. La correction vaut ensuite pour toutes les émissions (FM, DMR, APRS).

### Changer de fréquence dans un mode

Dans tous les modes sauf SSTV et SARSAT, **#** ouvre la saisie d'une
fréquence : six chiffres MHz.kHz (`4 0 4 5 0 0` = 404.500), appliquée au
sixième chiffre ou sur **MENU** (chiffres manquants lus comme 0) ; **EXIT**
efface un chiffre puis abandonne. Toute fréquence des bandes du poste est
acceptée, le mode ne la ramène pas dans sa plage : une radiosonde modifiée
pour l'usage radioamateur s'écoute ainsi entre 430 et 440 MHz. À la sortie
du mode, le VFO retrouve sa fréquence d'avant. Le mode Sonde garde aussi la
fréquence du VFO à l'ouverture si elle est déjà entre 430 et 440 MHz.

## Modes ajoutés le 2026-11-15 (non vérifiés sur l'air)

Sources : les applications de F4HWN pour l'UV-K5
(`armel/uv-k1-k5v3-firmware-custom`, Apache-2.0, dont des parties sont
reprises avec leurs mentions) et, pour FLEX, multimon-ng (GPL-2.0+).
Chaque démodulateur a son test sur PC, qui module des trames construites
indépendamment et vérifie tous les champs décodés ; **aucun n'a été essayé
sur un signal réel**.

- **POCSAG + FLEX** : le mode POCSAG écoute aussi FLEX sur le même audio.
  La deuxième ligne de la carte dit le protocole et son débit (« POCSAG
  1200 alpha », « FLEX 1600/2 ALN »), le titre l'adresse (RIC ou CAP). FLEX
  1600 et 3200 bauds en 2 et 4 niveaux, adresses courtes et longues,
  messages alphanumériques, numériques et tonalité seule ; les fragments
  d'un long message arrivent chacun dans sa carte (« part »), les appels de
  groupe sont marqués « grp » sans liste de membres. Les modes à 4 niveaux
  ont peu de marge sur notre chaîne audio. Test : `make -f Makefile.flex`
  dans `tests/decoders` (contre-vérifié avec le décodeur de multimon-ng).
- **Marine** : AIS, DSC et ATIS écoutés ensemble ; `*` passe d'AIS 1
  (161,975) à AIS 2 (162,025) puis au canal 70 (156,525). L'ATIS s'entend
  sur le canal de phonie accordé avant d'ouvrir le mode.
  - AIS : une carte par navire (MMSI), les messages de position (1, 2, 3,
    18, 19) et les données statiques (5, 24 ; aides à la navigation 21) du
    même navire sont fusionnés : nom, classe, position, vitesse, route, cap,
    type, indicatif, destination. Test : `make -f Makefile.ais`.
  - DSC : catégorie (DISTRESS, URGENCY, SAFETY, routine), MMSI appelant et
    appelé, nature de la détresse, position, heure, canal de dégagement.
    Une trame dont le contrôle global échoue est affichée « doubtful ».
  - ATIS : indicatif reconstitué et identité à 10 chiffres. Test des deux :
    `make -f Makefile.dsc` (codeur comparé bit à bit aux générateurs de
    F4HWN).
- **ISM 433** : en plus d'EV1527 / PT2262, les trames PWM de 12 bits sont
  nommées CAME (impulsion ~320 µs) ou Nice FLO (~700 µs), familles du
  Sub-GHz du Flipper Zero, et les trames de 64 à 66 bits signalées comme
  code tournant KeeLoq. Sans contrôle d'intégrité, la famille est une
  hypothèse. Les TPMS ne sont pas reçus : leurs impulsions de 120 µs sont
  sous la résolution du détecteur d'enveloppe (200 µs), et leurs versions
  FSK sont plus larges que le canal.

## Couleurs des cartes de décodage

Le titre d'une carte est en blanc sur un bandeau sombre teinté de la couleur
du mode (rouge pour une alerte), souligné d'un trait vif de cette couleur.
Chaque ligne prend la couleur de sa catégorie, avec un petit repère de la
même couleur à gauche : **position en vert**, **altitude et vitesse
verticale en bleu**, **déplacement (vitesse, route, cap) en ambre**, **météo
(température, humidité) en rose**, **heure GPS et satellites en gris clair**,
alertes en rouge, le reste en gris. Dans ces lignes de données, les libellés
(« alt », « vs », « hs », « hdg », « RH », « sats »...) sont en gris et
seules les valeurs prennent la couleur : un mot sans chiffre est un libellé.
Un libellé placé devant une valeur est suivi de deux-points (« alt: 20996m »)
et une position est précédée de « lat: » et « lon: ». Si la ligne ne tient
plus dans la largeur, les deux-points sont retirés, puis les libellés de
position. Les teintes sont saturées : sur l'écran
du poste, les nuances pâles se lisent toutes comme du blanc, et le cyan se
confond avec le vert. Les cartes des sondes M10 / M20 sont rangées ainsi,
une catégorie par ligne ; l'APRS et l'AIS suivent le même code.

## Niveau reçu de chaque décodage

Chaque trame décodée garde le niveau du récepteur au moment du décodage, en
dBm (corrigé par DbmVHF / DbmUHF) : le plus fort relevé des 1,5 dernières
secondes, car une salve courte (balise 406, capteur 433) est diluée dans la
moyenne de 0,5 s du S-mètre. Il s'affiche :

- dans la **fenêtre APRS** de l'écran VFO / MR, en haut à droite sous le
  compteur de répétitions ;
- dans les modes **APRS, POCSAG, Sonde, ISM 433, Marine** : ligne du bas de
  la liste (« -87dBm 1/2 6s ») et de la vue détaillée, le niveau en premier
  pour qu'une fenêtre étroite ne le coupe pas ;
- en **SARSAT** : ligne du bas, après le numéro du décodage.

Le SSTV (image) n'en a pas. Sur le balayage ISM, la valeur peut venir d'un
canal voisin balayé juste avant.

## Émission APRS (balise de position fixe)

La radio n'a pas de GPS : la balise porte une position saisie au menu. La
trame est une position APRS sans horodatage (`!DDMM.hhN/DDDMM.hhEs`),
destination `APZDM1`, AFSK 1200 Bd générée par le STM32 (24 kHz, 20
échantillons par bit) et envoyée au modulateur par la sortie PWM `BEEP_OUT`,
le chemin MCU → émetteur d'OpenRTX (celui du M17). Le HR_C6000 est en
entrée ligne, 25 kHz, sans sa préaccentuation : le générateur met lui-même
le 1200 Hz 5 dB sous le 2200 Hz, comme une radio attaquée par son micro. Pas
de CTCSS / DCS sur la trame.

**MENU → Modes → APRS** ouvre le sous-menu APRS (EXIT revient aux modes) :

| Entrée | Rôle |
|---|---|
| RX | ouvre le mode de réception APRS (144,800) |
| Send | envoie une balise tout de suite ; la ligne du bas suit l'état |
| Beacon | balise automatique : OFF, 1, 2, 5, 10, 30, 60 min |
| AprsFM, AprsPop, AprsBL | réception en fond (voir plus haut) |
| Call | indicatif, 6 caractères (éditeur du nom d'allumage : 0-9 lettres, # suivant, * efface) |
| SSID | -0 à -15 |
| Symbol | Person, Car, House, Bike, Moto, Truck, Van, Boat, Yagi, Digi, Dot, X |
| Lat / Lon | position en degrés et minutes décimales, tapée au clavier : DDMM.hh et DDDMM.hh ; ▲▼ changent l'hémisphère (N/S, E/W) |
| Path | DIRECT, WIDE1-1, W1+W2 (WIDE1-1,WIDE2-1), WIDE2-1 |

- **Excursion** : **MENU → Service → AprCal**. MENU émet un 2200 Hz continu
  au niveau des trames sur le canal FM en cours ; ▲▼ changent le gain
  d'entrée du HR_C6000 (-12 à +30 dB par pas de 3 dB, défaut +6 dB), appliqué
  tout de suite (brève coupure) ; MENU garde, EXIT annule ; arrêt automatique
  à 60 s. Viser 3 kHz d'excursion sans entrer dans le limiteur du HR_C6000, qui écrête vers 3 kHz : +9 dB donnait 3,1 kHz mais écrêtait l'AFSK, le défaut est +6 dB.
- **À la main** (Send ou la fonction de touche **BEACON**) : sur le canal
  FM en cours, quel qu'il soit, si l'émission y est autorisée (F Lock).
- **Automatique** (Beacon) : seulement quand la fréquence d'émission est une
  fréquence APRS (144,800 / 144,390 / 145,175 / 144,640 / 144,660 / 144,575 /
  145,825 MHz), première balise 30 s après l'arrivée sur la fréquence.
- La balise attend un canal libre (squelch fermé) : 10 s au plus, puis elle
  est abandonnée (nouvel essai 1 min plus tard en automatique). Squelch à 0,
  elle part sans attendre.
- Refusée sans indicatif valable (N0CALL, vide, sans chiffre ou sans lettre)
  ou sans position saisie. Durée sur l'air : environ 1 s (300 ms de drapeaux
  puis la trame), arrêt forcé à 3 s.
- Pas de commentaire, de message ni de réponse ADRASEC dans cette version.

### Digipeater et modem KISS (MENU → Modes → APRS)

Les deux fonctionnent là où l'APRS est décodé en fond, c'est-à-dire en FM
sur 144-148 MHz avec **AprsFM** sur ON, et émettent comme la balise (canal
libre attendu 10 s, puis abandon).

- **Digi** : OFF, WIDE1 ou W1+W2. Digipeater d'appoint, règle de
  l'application APRS DIGI de F4HWN : une trame UI est répétée quand la
  première adresse de chemin non encore utilisée est WIDE1-1 (ou WIDE2-1 en
  W1+W2) ; cette adresse est remplacée par l'indicatif-SSID du poste, marquée
  utilisée. Le même paquet (source, destination, contenu, quel que soit son
  chemin) n'est pas répété une seconde fois pendant 30 s, et le poste ne
  répète jamais ses propres trames. Sans indicatif valable, rien n'est
  répété. Réglage conservé à l'extinction.
- **KISS** : ON / OFF, remis à OFF à chaque allumage. La radio sert de modem
  (TNC KISS) sur son port série USB, pour APRSdroid ou tout client KISS :
  chaque trame AX.25 reçue intacte part vers le client, chaque trame de
  données reçue du client est émise en AFSK 1200 Bd. Les commandes KISS de
  réglage (TXDELAY...) sont ignorées. Le port USB sert aussi au traçage en
  DMR : ne pas utiliser les deux à la fois.
- Une trame qui n'a passé le contrôle qu'après réparation d'un bit est
  affichée, mais ni répétée ni transmise au client.
- Vérifié sur PC : `make -C tests/decoders test_aprsdigi` (règle du
  digipeater, doublons, tramage KISS). **Pas encore vérifié sur la radio.**
- Vérifié sur PC : `make -C tests/decoders test_aprstx` module une balise et
  la fait décoder par le récepteur APRS du firmware. **Pas encore vérifié
  sur la radio** : niveau et qualité de la modulation à contrôler au banc.
| Marine | AIS (GMSK 9600 bit/s), DSC canal 70 et ATIS fluvial (FSK 1200 Bd) | 161.975 si hors 156-162.1 |

## Modes

**F2** (touche latérale, par défaut ; voir les boutons programmables) ouvre
le lanceur, l'équivalent du F+7 de la v6 (aussi **MENU → Modes**). **HAUT/BAS** ou **1-7**, **MENU** pour ouvrir ; sept modes sur deux pages.

![Lanceur](docs/screenshots/08_lanceur_modes.png)

Un mode passe la radio en audio plat (profil AT1846S sans filtre vocal ni
désaccentuation, bande 25 kHz), coupe le PTT et laisse le haut-parleur en
écoute (le potentiomètre règle le volume, sans effet sur le décodage). Si la
fréquence est hors de la plage du mode (tableau du haut), le mode s'accorde sur
sa fréquence par défaut et la radio revient sur la fréquence et le mode
d'origine à la sortie ; une coupure de la radio pendant un mode garde aussi la
fréquence d'origine.

Écran d'un mode : fréquence, RSSI, voyant de porteuse et état du décodeur en
haut ; la carte du dernier message reçu (elle clignote à l'arrivée), les plus
anciens en dessous sur une ligne. Un message qui revient (même station APRS,
même sonde, même télécommande, même message POCSAG) met sa carte à jour et
compte les répétitions (« x3 »).

| Touche | Effet |
|---|---|
| HAUT / BAS | message précédent / suivant |
| MENU | toutes les lignes du message |
| 5 | vue niveau : rms, crête, dc, écrêtage, gain du décodeur (HAUT/BAS) |
| F2 | retour au lanceur |
| EXIT | quitte le mode |

Réglage du niveau, commun à tous les modes : volume au maximum, fréquence
sans porteuse, ajuster le gain du décodeur dans la vue niveau pour lire
« OK level » sur le souffle.

![APRS](docs/screenshots/09_aprs.png) ![POCSAG](docs/screenshots/11_pocsag.png)
![Sonde M10](docs/screenshots/12_sonde_m10.png) ![ISM](docs/screenshots/13_ism_ev1527.png)
![SSTV](docs/screenshots/14_sstv.png) ![Niveau](docs/screenshots/10_niveau.png)

- **SARSAT** (16 kHz) : écran inchangé, bandeau « SARSAT 406 », lignes en
  couleur, vue niveau sur **5**. Touche **#** : saisie de la fréquence en
  six chiffres MHz.kHz (400 à 480 MHz), au kHz près quel que soit le pas du
  VFO, pour les balises sur 406.028, 406.037, 406.040… Le bandeau affiche
  alors « SAR 406.028 » ; le VFO retrouve sa fréquence en quittant le mode.
  ![SARSAT](docs/screenshots/sarsat_decodage.png)
- **APRS** (13,2 kHz) : une carte par station (indicatif, type, chemin complet
  des digipeaters qui ont répété la trame, dans l'ordre, ou « direct »,
  position, cap et vitesse, altitude, commentaire), demande de position
  ADRASEC signalée. Le chemin passe à la ligne après une virgule (4 lignes au
  plus, « +N » au-delà) ; les alias WIDEn / TRACEn / RELAY n'y figurent pas.
- **POCSAG** (32 kHz) : 512, 1200 et 2400 Bd en parallèle, RIC et fonction,
  texte ou numérique, mots corrigés par le BCH signalés.
- **Sonde** (48 kHz : à 32 kHz le récepteur M10 ne décode rien) : RS41
  (position, altitude) et M10/M20 (numéro de série, position, altitude,
  température, humidité, vitesses, cap, satellites, heure GPS).
- **SSTV** (30 kHz filtré puis décimé à 15 kHz, l'ADC n'ayant pas de filtre
  anti-repliement) : l'image se construit en plein écran, avec le mode et
  l'avancement ; **5** masque le bandeau.
- **ISM 433** (32 kHz) : la porteuse OOK fait taire le souffle du
  discriminateur ; le détecteur d'enveloppe d'UVLink en tire les durées
  d'impulsions, le paquet est découpé en répétitions, chacune lue en PWM
  (télécommandes, au moins 15 % d'impulsions longues : un préambule
  d'impulsions longues devant une sonde PPM ne la fait plus passer pour du
  PWM) ou PPM (sondes), les répétitions votent bit à bit. En PWM à période
  fixe (EV1527), les impulsions courtes manquées sont réinsérées sur la
  grille du débit ; pas en PWM à intervalle fixe (LaCrosse TX), où un bit long
  n'est pas une impulsion perdue.
  **Valeurs réelles des sondes** : 34 décodeurs de
  [rtl_433](https://github.com/merbanan/rtl_433) (commit 59133f4), compilés
  tels quels (`openrtx/src/protocols/DECODERS/rtl433/`, couche de
  compatibilité `decoder.h` + `rtl433_glue.c`), plus Rubicson (code maison, y
  compris la variante 32 bits reçue sur l'air). La carte montre le modèle et
  le canal, l'id, la température en °C (convertie si la sonde émet en °F),
  l'humidité, la pile, la pluie ou le vent selon la sonde, et le contrôle
  d'intégrité du protocole au bout de la ligne de timing (CRC, SUM, PAR).
  Liste, du contrôle le plus fort au plus faible : Auriol AFT77B2, LaCrosse TX,
  Auriol 4-LD5661, Solight TE44, Auriol AHFL, Bresser 3CH, Rubicson,
  LaCrosse TX141 (40 bits), TFA Drop, GT-WT-03, Eurochron EFTH800, TFA
  30.3221, Rubicson 48659, Auriol HG02832, Auriol AFW2A1, Oregon SL109H, Vauno
  EN8822C, Springfield, GT-WT-02, AlectoV1, Esperanza EWS, Missil ML0757,
  Kedsum / Pearl NC-7415, inFactory / nor-tec / FreeTec NC-3982, Conrad
  S3318P, WEC-2103, TFA Twin Plus, Inovalley KW9015B, Eurochron, TFA Pool,
  Companion WTR001, Nexus, Prologue, ThermoPro TX2. Seuls les décodeurs dont
  la modulation et le timing (intervalles ou impulsions courts / longs)
  correspondent à la trame sont essayés.
  Choix vérifiés avec le vrai rtl_433 (bibliothèque compilée pour UVLink) sur
  des trames aléatoires : les décodeurs sans contrôle (ThermoPro TX-2C,
  Biltema, Baldr, WS SENZOR, RF-tech, détecteur GS558, sonde générique)
  acceptent presque 100 % des trames et ne sont pas compilés ; pour les autres,
  le taux d'acceptation est noté dans le tableau de `rtl433_glue.c`. Les 3721
  trames acceptées par rtl_433 donnent exactement les mêmes champs dans le
  firmware. Une valeur hors plage (température hors -40…70 °C, humidité hors
  0…100 %, pluie, vent) fait passer au décodeur suivant : rtl_433 lui-même
  affiche -178 °C ou 217 % sur des trames aléatoires.
  La longueur de trame est choisie parmi trois candidates (les longueurs que
  portent le plus de répétitions) : la première qu'un protocole reconnaît est
  affichée. En PPM, une répétition d'un bit trop courte (premier ou dernier
  bit perdu) ou trop longue (bit en trop au début ou à la fin : inFactory
  reçue sur l'air en « rows 41 41 40 41 41 40 ») rejoint le vote, alignée comme
  elle correspond le mieux. Des répétitions envoyées en paquets séparés (plus de
  30 ms de silence, Auriol HG02832 : 61 ms) votent ensemble pendant 250 ms.
  Hors protocole connu : « PWM n bits » / « PPM n bits » et le code
  hexadécimal ; la fiche détaillée (MENU sur la carte) ajoute de quoi
  identifier la sonde : largeur d'impulsion et intervalle de synchro, longueur
  de chaque répétition (« rows 31 31 ... », une répétition coupée en deux s'y
  voit), et les bits en binaire.
  Seules les trames valides sont affichées : le code doit être confirmé par
  les répétitions (deux répétitions identiques, ou au moins trois avec une
  majorité des deux tiers sur chaque bit et au plus un bit corrigé sur huit, la
  carte indique alors « n bit(s) corrected » ; trois répétitions ont toujours
  une majorité des deux tiers, d'où cette limite : « 14 bit(s) corrected » sur
  36 bits était du bruit sur l'air), puis passer les contrôles du protocole.
  Les salves de bruit ou de parasites sont seulement comptées sur la ligne
  d'état (« ok » / « rej »). Au banc : 120 salves parasites aléatoires, aucune
  carte ; 300 trames aléatoires bien répétées (timings 2000/4000 et
  1000/2000 µs), 4 prises pour une sonde connue (1,3 %), les autres en
  « PPM n bits » ; trois répétitions de 36 bits à 15 % de bits faux rejetées.

  ![ISM inFactory](docs/screenshots/30_ism_infactory.png)
- **Balayage ISM 433** (touche **\***) : la radio parcourt la bande SRD
  433,050-434,775 MHz par pas de 25 kHz (70 canaux, environ 0,5 s par
  passage), lit le RSSI de chaque canal et s'arrête sur un canal 10 dB
  au-dessus de son bruit : le décodeur OOK tourne là jusqu'à 1,5 s de silence,
  puis le balayage reprend. Une porteuse continue sans trame valide en 6 s
  (talkie LPD, brouilleur) est sautée pendant 30 passages. Écran : spectre de
  la bande (niveau instantané et crête), canal en cours, marques magenta sur
  les canaux qui ont donné des trames valides, durée d'un passage ou canal
  d'arrêt, dernière trame. Le haut-parleur est coupé pendant le balayage et
  revient à l'arrêt sur un canal. **\*** arrête le balayage et garde comme
  fréquence du mode le canal de la dernière trame valide. Les cartes
  indiquent la fréquence où la trame a été trouvée. 868 / 869 MHz : hors de
  portée du DM-1701 et du RT3S (AT1846S limité à ~520 MHz, entrée UHF
  400-470 MHz).

## Volume et sauvegarde

- **Volume** : sur le DM-1701 le potentiomètre fournit une valeur numérique
  écrite dans le registre 0x37 du HR_C6000. Cartographié à l'oreille : niveau
  en paliers de 32 valeurs, 0xDF est le maximum utile, le bouton parcourt
  0xA1-0xDF sans recul, DAC coupé en bas de course avec hystérésis. En bas
  de course, le haut-parleur reste aussi muet (ligne de coupure) : plus de
  résidu à l'ouverture du squelch ; il revient dès que le bouton remonte.
  L'ampli, lui, suit la réception comme dans OpenRTX (l'éteindre à volume 0
  coïncidait avec la perte du décodage APRS en fond). **Premier cran plus
  doux** : le DAC est déjà à son minimum (0xA1, -31 dB) et le gain de sortie
  du HR_C6000 (0xE4 bits 7:6, 0 à +6 dB d'après OpenGD77) aussi ; en bas de
  course le gain d'entrée du HR_C6000 (0xE4 bits 5:0, entrée de l'audio reçu)
  descend donc de -3 à -12 dB par pas de 3 dB, puis le DAC prend le relais.
  Il n'agit pas sur l'entrée des décodeurs (sortie de l'AT1846S) ; -3 dB est
  remis pour l'émission (c'est aussi le gain de modulation).
  **Audio → Gain RX** (0-15) baisse toute la courbe en amont du DAC, sans
  toucher au micro ni aux décodeurs. **DAC test** et **Pot/reg** servent au
  diagnostic.
- **Micro** (**Audio → Mic**, -9 à +39 dB par pas de 3, 0 par défaut) : gain
  d'entrée du HR_C6000 en émission FM, au-dessus du niveau du firmware TYT
  (-3 dB) que garde OpenRTX ; appliqué à chaque passage en émission. Le
  limiteur de modulation du HR_C6000 borne l'excursion : monter le gain
  jusqu'à un niveau correct sur un récepteur de contrôle, sans saturation.
- **Sauvegarde** : VFO et réglages écrits en flash 3 s après le dernier
  changement et à l'extinction, usure répartie sur 644 blocs, chaque écriture
  relue, reprise sur un secteur effacé si un bloc est sale. **Service →
  SysInf** affiche « NVM save » et « Flash opt ».

## DMR (en cours) : codec AMBE+2

Le DMR demande le vocodeur AMBE+2 de DVSI, propriétaire : il **n'est pas
dans ce dépôt**. `./build.sh dmr` le recopie depuis **votre** firmware
officiel Baofeng (`DM-1701(noCSV)-V02.06.bin`, seule version reconnue, par
empreinte SHA-256) dans une zone réservée de la flash, et produit
`sarsat_dm1701_dmr_wrapped.bin` à côté du fichier officiel (hors dépôt).
Ce fichier contient du code Baofeng/DVSI : il est pour votre radio, ne le
diffusez pas. Sans codec, tout le reste du firmware fonctionne et l'écran de
test indique « ABSENT ».

```sh
./build.sh dmr "DM-1701(noCSV)-V02.06.bin"        # [dossier de sortie]
radio_tool -d 0 -f -i sarsat_dm1701_dmr_wrapped.bin
```

- **Zone codec** : 0x080A0000-0x080C3840 (secteurs 9-10), flashée comme un
  second segment de l'image TYT. Le firmware est limité à 0x080A0000
  (592 Ko, ~386 Ko utilisés) ; les réglages restent dans le secteur 11.
  Le firmware est complété par des 0xFF jusqu'au Ko suivant : le fichier TYT
  est chiffré par une clé de 1 Ko qui court sur tous les segments, alors que
  la radio déchiffre chaque bloc de 1 Ko depuis le début de la clé ; sans
  cela le second segment est écrit brouillé (constaté le 12/11/2026, « codec
  absent »). L'écran AMBE affiche le premier mot de la zone (FFFFFFFF = rien
  d'écrit, 32424D41 = en-tête présent).
- **Ce que fait `tools/dmr_codec.py`** : il prend le code du codec
  (0x080770F0-0x080867C0, 186 fonctions) et ses tables (0x080D4790-0x080E6840)
  dans l'image officielle, les déplace et corrige les 74 adresses absolues
  qu'ils contiennent, puis écrit un en-tête (points d'entrée, tailles, CRC-32)
  que le firmware vérifie avant tout appel (`protocols/DMR/ambe.c`).
- **Validé hors radio** (émulation Cortex-M4 du code officiel) : chaîne
  complète encodage → FEC (49 → 72 bits) → décodage FEC → décodage, comme le
  firmware officiel ; 598 trames identiques sans erreur ; bits émis lus par la
  méthode DSD/mbelib (ordre DMR standard) ; à 1-5 % de bits faux, seules les
  25 positions non protégées par la norme restent fausses ; codec déplacé
  identique à l'échantillon près sur 973 trames (voix, tonalités, DTMF,
  bruit, saturation, 0 et 8 % d'erreurs). RAM : 5,9 Ko encodeur, 2 Ko
  décodeur, 2 × 80 octets FEC, 3,8 Ko de pile.
- **Service → AMBE** (« perroquet ») : MENU enregistre le micro à travers
  l'encodeur (10 s max), MENU rejoue les trames décodées sur le haut-parleur.
  Rien n'est émis. ^v change le gain micro (x32 par défaut, comme le codec2
  d'OpenRTX) ; l'écran montre le niveau, le temps d'encodage et de décodage
  d'une trame (temps réel si < 20 ms) et les trames que la FEC n'a pas pu
  corriger.
- **Réception DMR** (simplex, fonctionnelle) : le HR_C6000 fait
  la couche physique, les slots et la FEC du LC ; le firmware suit ses
  interruptions (PC0 timeslot, PC1 système), lit l'appelant et le groupe et
  passe les trames vocales (SPI2) au décodeur AMBE+2. Testé avec un AnyTone
  AT-D878UV en DMO (CC1, TS1) : 16-17 bursts vocaux par seconde (le débit
  plein), audio continu. Ce qui l'a rendu fiable, relevé dans le firmware
  officiel (émulé) :
  - mode « exact » : init, sélection de canal et commandes de slot du
    firmware officiel rejouées telles quelles (0x41 = 40/48 au repos, 50/40
    pendant un appel) ;
  - correction de fréquence du VCXO (0x47/0x48) réappliquée après chaque
    réglage du HR_C6000 ;
  - AT1846S en réception numérique comme l'officiel : 0x30 = 6026 (au lieu du
    4026 de la FM 12,5 kHz) et 0x05 = 8643 jusqu'à 455 MHz (8763 au-dessus,
    valeur laissée par OpenRTX) ; la FM retrouve 8763 ;
  - les bursts vocaux n'ont pas le drapeau « données reçues » (0x82 = 0) :
    leurs trames sont lues dans le tampon du vocodeur à chaque burst de notre
    slot (0x51 = séquence 1 à 6), la parité étant donnée par le burst A
    (synchro) ; les fausses détections du slot vide sont ignorées.

  L'écran de test « Modes → DMR RX » a été retiré du menu (le DMR se fait
  depuis le VFO et les canaux). Une trace texte de chaque événement sort sur
  le port série USB (0483:5740, /dev/ttyACM0) quand un PC lit le câble (le
  haut-parleur est alors coupé par la prise).
- **Menu → Channels → DMR ID / DMR TG / DMR CC / DMR TS / Call** (après
  Mode) : ID radio (saisie au clavier, ENTER valide, EXIT efface),
  destination (TG 9 par défaut), color code (1 par défaut, appliqué aussi à
  la réception), slot et type d'appel (groupe / privé). Ouvert depuis un
  canal DMR du codeplug, CC et TS modifient ce canal (jusqu'à son
  rechargement, comme Power ou W/N) ; sinon ce sont les réglages du VFO et
  des canaux sans contact. Sans ID, le PTT est refusé (« no DMR ID »).
- **Émission DMR** (PTT sur l'écran principal, testée : l'AT-D878 affiche l'ID,
  le TG et restitue la voix) : séquence du firmware officiel et d'OpenGD77 :
  HR_C6000 en émission (0x40 = E3, ID source 0x14-0x16, destination
  0x61-0x63, encodage vocodeur démarré), microphone numérisé par le codec du
  HR_C6000 (I2S) et encodé en AMBE+2 par le MCU, 3 en-têtes vocaux (LC en
  page 2, 0x50 = 0x10), supertrame A..F (0x50 = 08 19 2B 3B 4A 58) avec les
  trames vocales écrites sur le SPI2, terminateur (0x50 = 0x20) au
  relâchement ; une émission tous les 60 ms (0x41 = 80 / 00 alterné).
  L'ampli est commuté burst par burst sur l'interruption RF TX du HR_C6000
  (PC2) : 0,4 ms puis 29 ms d'émission, comme l'officiel. Modulation deux
  points avec les deux amplitudes numériques de l'étalonnage (0x45 / 0x46) ;
  0x01 = 0xF0 (le bit 1, test d'équilibre I/Q, coupait toute modulation).
  AT1846S en émission comme l'officiel (0x30 = 4046, 0x40 = 0030,
  0x44 = 04FF). Sécurités : refus sans ID, arrêt si la puce ne cadence pas
  (0,3 s), coupure à 180 s. La ligne du bas montre `TX>tg b u m k`
  (destination, bursts écrits, sans trame prête, niveau micro, impulsions
  PC2).
- Rampe de puissance de l'ampli comme l'officiel : montée et descente en
  16 pas de 100 µs (tables de puissance du firmware officiel).
- Fréquence d'émission DMR (DM-1701) : le réglage d'usine du VCXO était
  aussi écrit dans le centre Q d'émission du HR_C6000 (0x04), où il s'ajoute
  au biais deux points (0x47 / 0x48) : la porteuse DMR sortait 3,2 kHz trop
  bas à 431,85 MHz (mesuré à l'analyseur et au SDR contre un AT-D878) et le
  relais ignorait le réveil. 0x04 = 0 en émission DMR : le DMR rejoint la
  fréquence de la FM à ~0,5 kHz près, le reste se cale avec Service →
  DmrCal (pas d'environ 20 Hz, DMR seul).
- Appel privé (Call = Private, DMR TG = ID du destinataire) : en-tête FLCO 3
  vérifié au récepteur SDR et reçu par l'AT-D878.
- Écran DMR : vue simple par défaut (fréquence, RSSI, appelant ou émission
  en cours, destination, CC/TS, qualité de réception ou niveau micro, propre
  ID) ; la touche 0 affiche les détails de test, seuls à réagir aux touches
  de réglage.
- **DMR sur les écrans VFO et canaux** : les canaux numériques du codeplug
  passent en DMR (réception et PTT) avec leur color code, leur slot et leur
  contact (ID et type groupe / privé lus dans la liste des contacts ; sans
  contact, la destination du menu DMR TG / Call). **Menu → Channels → Mode**
  bascule FM / DMR sur le VFO (qui prend alors CC, TS, TG et type d'appel des
  réglages DMR) ou sur le canal en cours. L'écran principal montre en DMR
  l'appelant et sa destination sur la ligne d'état (atténués après l'appel),
  la destination du PTT (TG, ID privé ou nom du contact), CC et TS dans la
  bande de données, et en bas le propre ID, la raison d'un refus du PTT ou,
  en émission, le niveau micro (TX MIC). Le PTT coupe d'abord la lecture du
  dernier appel reçu (sa fin d'une seconde) : en émission le HR_C6000 ne lit
  plus l'OpenMusic.
- Lectures de registres du HR_C6000 : le premier octet lu d'un registre de
  configuration revient parfois faux (0xF0 lu 0x70, 0x21 lu 0x00), les
  octets suivants d'une rafale sont justes. Le registre 0x06 (vocodeur
  V_SPI, OpenMusic) n'est donc plus jamais relu : une copie en mémoire sert
  à toutes ses écritures (la relecture fausse du lecteur OpenMusic effaçait
  le bit V_SPI : première réception après l'allumage non décodée, première
  émission après un appel sans voix). Les autres lectures-modifications du
  DMR lisent en rafale depuis le registre précédent.
- **Menu → Channels → Access** (tuile Access : DMO, DCDM, Split,
  Rptr ; la ligne du bas donne le nom complet) : DMO (simplex, le slot de
  l'appel entendu), DCDM (direct à deux slots : seuls les bursts du TS
  choisi, reconnus à leur synchro TDMA directe, 0x5F bits 1:0 = 2 TS1 / 3
  TS2), TS split (DCDM, émission sur DMR TS, réception sur l'autre slot),
  Repeater (émission et réception sur DMR TS,
  émission sur la fréquence d'entrée : TX ≠ RX, réglée par TxODir /
  TxOffs). Un canal du codeplug prend Repeater si TX et RX diffèrent de plus
  de 41 kHz (règle du firmware officiel), sinon DCDM si le CPS l'autorise,
  sinon DMO ; Access ouvert depuis lui modifie ce canal.
  Relais : le timecode du CACH (0x52 bit 2) est suivi slot par slot et
  verrouillé après 5 slots concordants (comme OpenGD77) ; réception du seul
  TS choisi, émission dans son slot en synchro passive (0x40 = C3). Lu à
  l'interruption de slot, 0x52 donne encore le TC du slot précédent (vu à la
  trace sur un relais simulé), et l'interruption d'une trame reçue tombe
  4,5, 12 ou 21 ms après un front selon le verrouillage : le slot d'une
  trame reçue est donc pris dans 0x52 lu à sa propre interruption (avant,
  nos trames étaient rejetées une fois sur deux ou toutes). Émission :
  0x41 = 80 au front où le TC lu est notre slot ; au PTT, le récepteur
  repart avec l'émetteur en synchro passive (0x40 = C3) et l'émission ne
  commence qu'une fois le timecode verrouillé (150 ms au moins ; sans
  verrouillage en 1 s, trame de réveil) : le rythme d'émission du HR_C6000
  n'est juste que sur un rythme du relais fraîchement acquis (sinon nos
  trames arrivaient de 6 à 30 ms à côté du slot, souvent dans l'autre).
  Après l'émission, le récepteur repart comme après la trame de réveil, et
  s'il reste « accroché à rien » (une interruption à chaque slot, notre
  code couleur sur moins de 8 trames sur 32, ~1 s), il est relancé
  (événement 14). Relais au
  repos : le PTT envoie d'abord une trame de réveil (CSBK BS_Dwn_Act avec
  notre ID, adresse cible FFFFFF comme l'AT-D878, sur l'entrée), écoute la
  sortie 600 ms et recommence jusqu'à 3 fois (« WAKING REPEATER », puis
  « NO REPEATER »). En bas de l'écran :
  RPT SYNC quand le relais est verrouillé. Réglages de registres repris de
  la sélection de canal du firmware officiel (émulée) : relais 0x10 = 4F,
  DCDM 0x40 = C3, 0x41 = 48, 0x56 = 04, 0x5C bit 4, 0x5F = 30, synchro de
  données TDMA directe du TS d'émission en page 1. En cours de mise au
  point sur l'air.
- Lectures du HR_C6000 : horloge bit-à-bit ralentie (~300 ns à l'état haut
  au lieu de 70 ns) ; à 70 ns les registres de configuration et 0x52
  revenaient souvent faux.
- Aucune écriture des réglages en flash interne pendant le DMR (un
  effacement de secteur fige le processeur 1 à 2 s) : sauvegarde 3 s après
  la sortie du DMR ou à l'extinction. La trace USB ne s'envoie que si un PC
  est présent sur le bus et qu'un programme a ouvert le port (DTR) ; après un
  envoi resté sans lecture (500 ms), plus rien jusqu'à la réouverture du
  port. Des envois sans lecteur avaient figé la radio en DMR (sans PC, puis
  câble branché sur un PC port fermé).
- **Écran FREEZE** : un chien de garde (minuterie 10 Hz à la priorité
  maximale, plus le watchdog indépendant à 10 s) redémarre la radio si le
  fil système ne tourne plus pendant 6 s ; au démarrage suivant, l'écran
  FREEZE montre le PC interrompu, l'étape de chaque fil (UI, RTX, DEV, DMR,
  AUD), les compteurs d'interruptions du HR_C6000 et l'état du NVIC
  (registres de sauvegarde du RTC), puis la radio repart en FM.

## Tests

`tests/decoders` nourrit les décodeurs avec un WAV, rééchantillonné au débit
du mode et converti en pas d'ADC comme la prise de la radio :

```sh
make -C tests/decoders
tests/decoders/test_dec sonde enregistrement.wav       # [décalage] [débit]
tests/decoders/test_dec sstv image.wav                 # écrit sstv_out.ppm
```

| Mode | Fichier | Résultat |
|---|---|---|
| SARSAT | balise réelle du 13/08/2026 | ID 1C72091A2B3FDFF |
| APRS | trames générées, souffle ajouté | positions et statuts |
| POCSAG | enregistrement 1200 Bd | 2 messages (SDIS, numérique) |
| Sonde | M10 réelle (Aisne, 44 s) | 42 trames sur 49, comme la référence PC |
| SSTV | fichiers de test PicoSSTV | Martin M1, Scottie DX, SC2-120, PD120 |
| ISM | inFactory (trame réelle, rangs 41/40), Rubicson 32 bits, Nexus, LaCrosse TX, EV1527 générés, FI 60 µs ; 61 ms entre paquets | décodés, valeurs comme rtl_433 |

Tous les écrans ont été vérifiés dans l'émulateur avec ces signaux.
`tools/icons.py` génère les icônes 24×24 à deux couleurs (`openrtx/include/ui/ui_icons_data.h`).

### Tests automatiques GitHub

`.github/workflows/sarsat.yml` remplace les tests hérités d'OpenRTX (contrôle
de mise en forme clang-format, compilation de tous les postes OpenRTX, robot
des tickets inactifs, symboles), qui ne s'appliquent pas à ce fork. À chaque
push : compilation du RD-55 Pro avec `./build.sh rd55` (même commande que sur
le PC, `.bin` et `.dat` gardés 30 jours dans l'onglet Actions), puis tests PC
de l'émission APRS, du digipeater / KISS, de FLEX, de l'AIS et du DSC. Le banc
`test_dec`, le moteur SARSAT et le test du stockage (`tests/rd55_nvm`) ne sont
que compilés : leurs enregistrements WAV et la copie de la flash externe ne
sont pas dans le dépôt.

## État et limites

- **Validé sur la radio** : décodage SARSAT, sauvegarde du VFO, loi de volume.
- **Non vérifié sur l'air** : émission APRS (balise), APRS (mode et écoute en fond), POCSAG, sondes,
  SSTV et ISM (validés sur PC et dans l'émulateur), DCS, nouvelle saisie et
  nouveau menu.
- ISM : le détecteur d'enveloppe a été réglé sur le souffle de l'UV-K5 ; celui
  du DM-1701 peut demander un nouvel ajustement des seuils (`ookpulse.c`).
- Balises SARSAT 2ᵉ génération (T.018) hors périmètre. Pas de GPS pour
  l'instant (prévu sur l'UART).

## Licence

GPL-3.0-or-later (OpenRTX, moteurs et écrans). Décodeur T.001 / BCH sous MIT
(moricef/Decode_sarsat_406_v1g_v2g, F4EHY), voir
`openrtx/src/protocols/SARSAT/LICENSE.moricef-upstream`. PicoSSTV sous MIT,
voir `openrtx/src/protocols/DECODERS/LICENSE.PicoSSTV-MIT`. Table DCS d'après
le firmware UV-K5 (Dual Tachyon, Apache-2.0), séquence DCS AT1846S d'après
OpenGD77 (GPL-2.0+). Décodeurs de sondes ISM de rtl_433 (GPL-2.0-or-later,
copyright des contributeurs de rtl_433, en-têtes conservés dans chaque
fichier de `openrtx/src/protocols/DECODERS/rtl433/`).
Le codec AMBE+2 (DVSI, via le firmware Baofeng) n'est pas fourni : il est
copié localement depuis le firmware officiel de l'utilisateur.
