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
- GPS (activé par défaut), liaison Bluetooth avec l'appli MultiRX Link.
- Émission **sur charge 50 Ω** :
  - puissances mesurées : VHF 7,7 / 17 / 22,4 W, UHF 3,7 / 14,5 / 15,5 W ;
  - bande étroite conforme ; profil FM d'usine en émission ;
  - 1750 Hz (touche sous le PTT), CTCSS et DCS ;
  - balise APRS par le générateur de tonalité du BK4829, excursion fixée à
    3,0 kHz (`AFSK_DEV` dans `radio_RM08.c`).
- Enregistreur de plantage : la cause d'un redémarrage s'affiche sur l'accueil.

## Pas encore essayé

- Digipeater APRS (WIDE1, badge RPT), icônes GPS/BT de la barre d'état.
- SSTV en émission par le DAC (le firmware d'usine ne pilote jamais PC12).
- Le **build 46** (pré-release) : il retire le réglage de niveau APRS des menus
  et fixe l'excursion ; le dernier build essayé sur l'air est le 43.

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

Pour revenir au firmware Radtel, flasher le `.binX` d'usine de la même façon.

## Patch BLU du SI4732

Le patch BLU appartient à Silicon Labs : il n'est **pas** dans ce dépôt ni dans
les binaires publiés. Sans lui, la HF fonctionne en AM/FM.

## Licence

GPL-3.0-or-later, comme OpenRTX (voir [LICENSES/](LICENSES/)).
