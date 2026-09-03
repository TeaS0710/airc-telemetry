# Bibliotheque partagee du noyau commun, pour le PC (cffi).
# Le PC decode donc avec EXACTEMENT le meme code que la carte encode.
CC     ?= gcc
CFLAGS := -std=c99 -O2 -fPIC -Wall -Wextra -Werror
SRC    := airc_trames.c airc_crc.c airc_plausibilite.c airc_registre.c airc_estimateur.c \
          trame_lien.c
# ⚠️ trame_lien.c EST INDISPENSABLE ICI. Sans lui, `pc/protocole.py` declare
# `airc_lien_deserialiser` a cffi, dlopen() ne le trouve pas, et le PC redevient
# incapable de lire le RSSI que la station emet a chaque paquet (EF-309).

libairc.so: $(SRC) *.h
	$(CC) $(CFLAGS) -shared -o $@ $(SRC) -lm

.PHONY: clean
clean:
	rm -f libairc.so
