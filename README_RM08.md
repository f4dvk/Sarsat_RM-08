# Sarsat RM-08 — firmware OpenRTX/Sarsat sur le Radtel RM-08

> **En cours de développement.** Ce firmware tourne sur un RM-08 réel, mais
> l'émission reste en mode « banc d'essai » (voir plus bas). À utiliser en
> connaissance de cause : le chargeur d'usine n'est jamais écrasé, le firmware
> Radtel peut toujours être remis.

Ce dépôt porte sur le **Radtel RM-08** (mobile Kediheng « C8000 ») le firmware
Sarsat, un fork d'[OpenRTX](https://openrtx.org) issu du portage Baofeng
RD-55 Pro : mêmes menus et mêmes décodeurs, plus le récepteur HF SI4732. La
plateforme s'appelle `RM-08` ([platform/targets/RM-08/](platform/targets/RM-08/)).
La description des menus et des décodeurs se trouve dans [README.md](README.md).

## Ce qui marche (essayé sur le poste)

- Démarrage, écran paysage, toutes les vues adaptées, deux VFO (A et B).
- Réception FM/AM sur les deux BK4829, squelch temporisé, audio.
- Décodeurs (SARSAT 406, APRS, POCSAG, sondes, SSTV, ISM, ACARS…).
- Récepteur HF SI4732 : AM/FM. La BLU demande le patch Silicon Labs, **non
  fourni** (voir plus bas).
- GPS (activé par défaut).
- Bluetooth (module à commandes AT du poste, menu Service → BT) :
  - mode **Phone** : liaison de données avec l'appli Android MultiRX Link
    (écran du poste, canaux, décodeurs, messages APRS…) ;
  - **son par l'appli** : le module ne transporte aucun son vers un téléphone
    (vérifié aussi avec le firmware Radtel). Le son passe donc en données sur
    la même liaison : réception échantillonnée à 8 kHz et compressée (ADPCM
    IMA 4 bits, 4,2 ko/s, squelch ouvert seulement), émission par le micro du
    téléphone, décompressée et envoyée au modulateur par le DAC du
    processeur. L'appli met en forme la voix (300–3000 Hz, préaccentuation,
    gain automatique, limiteur) ; le poste fixe le plafond d'excursion selon
    la largeur du canal. Tuile PTT de l'appli en bascule, coupée après 6 min ;
  - mode **Headset** : le poste se relie à une oreillette Bluetooth classique
    (recherche avec liste des appareils, appareils connus mémorisés). Écoute
    dans l'oreillette et émission par son micro.
- Micro à main : LED verte en réception, clavier, réglage de gain (Mic,
  MicAGC).
- Mémoire SPI du poste : en plus des réglages, des canaux et de l'historique,
  l'appli y envoie la table des satellites, une photo pour l'émission SSTV et
  le patch BLU. Chacune de ces zones n'est prise que si elle est entièrement
  vierge ou déjà à ce firmware : rien du firmware Radtel ne peut y être
  effacé (ses données vont de 0x07F000 à 0x082FFF sur le poste d'essai, nos
  zones de 0x040000 à 0x079FFF).
- Émission **sur charge 50 Ω** :
  - puissances (H / M / L, mesurées sur charge) : VHF 25 / 10 / 5 W,
    UHF 22 / 10 / 5 W, 26-30 MHz 7 / 2,5 / 1 W (prise 27 MHz) ;
  - bande étroite conforme ; profil FM d'usine en émission ;
  - 1750 Hz (touche sous le PTT), CTCSS et DCS ;
  - DTMF : pendant une émission FM au PTT, tenir une touche 0 à 9, * ou #
    du micro envoie ses deux tons à la place de la voix. Ils sont fabriqués
    par le processeur et sortent par le DAC (rangée 0,9 kHz, colonne 2,1 kHz
    d'excursion, mesurés sans raie parasite) : la paire de générateurs du
    BK4829, qu'emploie le firmware Radtel, donnait des produits
    d'intermodulation 17 à 19 dB sous les tons ;
  - balise APRS par le générateur de tonalité du BK4829, excursion fixée à
    3,0 kHz (`AFSK_DEV` dans `radio_RM08.c`) ;
  - SSTV par le même générateur, au même niveau : les tons sont mis en file
    et joués par TMR5 à 2 MHz (`radio_rm08Sstv*`). Robot 36, Scottie 1 et
    PD120 reçus au LibreSDR et décodés (images droites, durées exactes),
    Martin 1 et PD90 décodés au banc PC (`tests/sstv_tx/bk.c`). Le BK
    préaccentue ces tons comme la voix (1,6 kHz d'excursion à 1200 Hz,
    3,1 kHz à 2300 Hz).
- Enregistreur de plantage : la cause d'un redémarrage s'affiche sur l'accueil.

## Défauts connus

- Un sifflement aigu peut s'entendre dans le haut-parleur quand le micro à
  main est en veille (son rétroéclairage éteint). Il vient du micro lui-même
  et existe aussi avec le firmware Radtel.
- La tension d'alimentation n'est pas affichée : l'entrée de mesure sature
  vers 12 V.

## Pas encore essayé

- Digipeater APRS (WIDE1, badge RPT).
- Mode Bluetooth **Dual** (appli et oreillette à la fois).
- La balise APRS depuis le **build 46** : il retire le réglage de niveau APRS
  des menus et fixe l'excursion ; la balise n'a pas été réessayée sur l'air
  depuis le build 43.

## Émission de banc (`RM08_TX_BENCH`)

L'option `RM08_TX_BENCH` de
[platform/targets/RM-08/hwconfig.h](platform/targets/RM-08/hwconfig.h) limite
l'émission au PTT tenu, à la touche 1750 et à l'audio du MCU (balise APRS),
**sur 144–146 et 430–440 MHz uniquement**. Toute émission se fait sur charge
fictive 50 Ω.

## Compiler

Avec le conteneur de développement d'OpenRTX :

```sh
IMG=ghcr.io/openrtx/openrtx-devcontainer:latest
RUN="docker run --rm --user $(id -u):$(id -g) -e HOME=/tmp \
     -e PATH=/usr/local/bin:/usr/bin:/bin:/opt/arm-miosix-eabi/bin \
     -v $PWD:/work -w /work $IMG"
$RUN meson setup --cross-file=cross_cm3.txt build_cm3
$RUN meson compile -C build_cm3 openrtx_rm08_bin
```

L'image brute est `build_cm3/openrtx_rm08_bin`, à charger en 0x08004000 (le
chargeur Radtel occupe le début de la flash).

## Format .binX et empaquetage

Le chargeur Radtel attend un fichier `.binX`. À partir de l'offset 0x800, par
blocs de 168 octets : 56 octets en clair, 56 octets XOR `KDHT`, 56 octets XOR
`RBGI` (clé indexée par `offset % 4`). **Les 10 derniers paquets de 56 octets
ne sont pas déchiffrés** par le chargeur : ils restent en clair dans le fichier
(c'est ce qui empêchait la lecture linéaire du .binX d'usine).

```sh
# compléter à un multiple de 168 octets avec 0xFF, puis chiffrer
python3 -c "d=open('build_cm3/openrtx_rm08_bin','rb').read(); \
d+=b'\xff'*((-len(d))%168); open('sarsat_rm08.bin','wb').write(d)"
python3 tools/rm08/rm08_binx.py --skip sarsat_rm08.bin sarsat_rm08.binX
```

`--skip` laisse les octets 0x00/0xFF tels quels, comme le firmware d'usine.

## Flasher

1. Poste éteint, tenir **EXIT + BAND**, allumer : l'écran reste noir et le
   poste apparaît en USB comme « KEDIHENG Tech / KD32 Custm HID ».
2. Envoyer le `.binX` :
   - sous Linux : `python3 tools/rm08/rm08_flash.py sarsat_rm08.binX` (accès à
     `/dev/hidrawN` requis ; `--dry-run` vérifie le fichier sans rien envoyer) ;
   - sous Windows : l'outil Radtel `BT-C8000_HidBootloader.exe`.
3. Vérifier l'heure de compilation dans « À propos » : le chargeur acquitte
   parfois sans écrire.

## Revenir au firmware Radtel

Au premier démarrage, ce firmware passe le processeur en mode 224 Ko de
mémoire vive (octet d'option EOPB0). **Le firmware Radtel ne démarre pas dans
ce mode : envoyé tel quel, le poste reste noir** (constaté le 18/12/2026 ; le
chargeur n'est pas touché, le poste se récupère toujours par EXIT + BAND).
Le retour se fait donc en deux temps :

1. Flasher l'image de retour usine `rm08_retour_usine.binX` (jointe aux
   releases). Elle ne fait qu'une chose : remettre la mémoire vive à 96 Ko,
   comme à la sortie d'usine. Les autres octets d'option sont réécrits tels
   quels, la protection en lecture n'est jamais touchée.
2. Attendre le résultat : **rétroéclairage allumé, écran vide et LED verte
   fixe = fait**. LED rouge clignotante = l'écriture a échoué (reflasher ce
   firmware). Un appui sur la touche marche/arrêt éteint le poste.
3. Rallumer avec EXIT + BAND et flasher le `.binX` d'usine de Radtel.

Pour revenir ensuite à ce firmware, il suffit de le flasher : il se remet seul
en 224 Ko à son premier démarrage.

### En un seul fichier

Le fichier `rm08_retour_usine_unique.binX`, joint aux releases, fait les deux
étapes d'un coup : c'est le firmware Radtel V0.15 avec, en plus, de quoi
remettre la mémoire à 96 Ko à son premier démarrage. Il est fabriqué par
`tools/rm08/rm08_usine_unique.py` à partir du `.binX` de Radtel, et se refait
de même avec une autre version :

```sh
python3 tools/rm08/rm08_usine_unique.py RM08_V0.15_xxxxxx.binX rm08_retour_usine_unique.binX
```

Il ajoute 484 octets de code à la fin de l'image Radtel (source :
`tools/rm08/usine_unique/stub.c`) et y fait pointer le vecteur de démarrage ;
rien d'autre n'est modifié. À chaque démarrage, ce code regarde le mode
mémoire : en 96 Ko il passe aussitôt la main au firmware Radtel ; en 224 Ko il
remet d'abord les 96 Ko (même procédure, même règle pour la protection en
lecture que l'image de retour usine) et redémarre. Le fichier s'envoie comme
tout firmware, par EXIT + BAND. Au premier allumage, le poste peut s'éteindre
après la remise à 96 Ko si la touche a été relâchée : le rallumer. LED rouge
clignotante = l'écriture a échoué.

État : logique vérifiée en émulation sur l'image V0.15 (96 Ko, 224 Ko avec et
sans protection en lecture), **pas encore essayé sur un poste** ; en cas
d'échec, la méthode en deux temps ci-dessus reste valable (l'image
`rm08_retour_usine.binX` est jointe aux releases jusqu'à rm08-v2026.12.26).

L'image de retour usine se compile avec l'option `rm08_factory_return` :

```sh
$RUN meson configure build_cm3 -Drm08_factory_return=true
$RUN meson compile -C build_cm3 openrtx_rm08_bin
$RUN meson configure build_cm3 -Drm08_factory_return=false
```

puis s'empaquette comme ci-dessus.

## Patch BLU du SI4732

Le patch BLU appartient à Silicon Labs : il n'est **pas** dans ce dépôt ni dans
les binaires publiés. Sans lui, la HF fonctionne en AM/FM.

## Licence

GPL-3.0-or-later, comme OpenRTX (voir [LICENSES/](LICENSES/)).
