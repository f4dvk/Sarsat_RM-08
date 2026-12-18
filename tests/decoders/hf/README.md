# Bancs hôte des décodeurs HF (FT8, CW, RTTY)

Le code exact du poste (`openrtx/src/protocols/DECODERS/dec_ft8.c`,
`dec_cw.c`, `dec_rtty.c`, `hfspec.c`, `dec_hftext.c`), compilé pour le PC.

## FT8 sur des enregistrements

Les enregistrements de référence (et les décodages de WSJT-X, fichiers .txt)
sont dans `test/wav` du dépôt https://github.com/kgoba/ft8_lib.

```
R=../../..
gcc -O2 -I$R/openrtx/include -I$R/lib/ft8_lib -DPLATFORM_RM08 -o ft8_bench ft8_bench.c \
    $R/openrtx/src/protocols/DECODERS/dec_ft8.c $R/openrtx/src/protocols/DECODERS/dec_ft8_ui.c \
    $R/lib/ft8_lib/ft8/constants.c $R/lib/ft8_lib/ft8/crc.c \
    $R/lib/ft8_lib/ft8/message.c $R/lib/ft8_lib/ft8/text.c -lm -lpthread
python3 wav_to_adc.py 191111_110645.wav 800 | ./ft8_bench 0
```

`wav_to_adc.py` passe le fichier à 12,8 kHz au niveau de l'ADC du poste
(repos 1208) ; l'argument de `ft8_bench` décale le début de la période (ms).
Options de compilation du banc : `-DFT8_HOST_DEBUG` (candidats et LDPC),
`-DTOSR=` / `-DFOSR=` (lignes par symbole, colonnes par 6,25 Hz),
`-DFT8_BYTE` (niveaux sur 8 bits), `-DQSTEP=` / `-DQLOW=` (quantification).

Signal synthétique : `ft8_gen <snr dB 2500 Hz> <Hz> <dt s> [graine]`
(encodeur de ft8_lib, `lib/ft8_lib/ft8/encode.c`), puis le même banc ;
`ldpc_test` vérifie le décodeur LDPC sur le mot de code émis (`tones.bin`).

## CW et RTTY

```
gcc -O2 -I$R/openrtx/include -DPLATFORM_RM08 -o text_bench text_bench.c \
    $R/openrtx/src/protocols/DECODERS/dec_cw.c $R/openrtx/src/protocols/DECODERS/dec_rtty.c \
    $R/openrtx/src/protocols/DECODERS/hfspec.c $R/openrtx/src/protocols/DECODERS/dec_hftext.c -lm -lpthread
python3 text_gen.py cw 5 | ./text_bench cw                  # SNR 5 dB dans 500 Hz
python3 text_gen.py rtty 6 | ./text_bench rtty 0            # USB
```

Résultats du 6 décembre 2026 : FT8 178 messages sur les 362 de WSJT-X
(22 enregistrements), synthétique décodé jusqu'à -16 dB ; CW complet à 5 dB,
lisible à 2 dB ; RTTY propre à 3 dB.
