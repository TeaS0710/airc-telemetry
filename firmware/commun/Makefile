# Bibliotheque partagee du noyau commun, pour le PC (cffi).
# Le PC decode donc avec EXACTEMENT le meme code que la carte encode.
CC     ?= gcc
CFLAGS := -std=c99 -O2 -fPIC -Wall -Wextra -Werror
SRC    := airc_trames.c airc_crc.c airc_plausibilite.c airc_registre.c airc_estimateur.c

libairc.so: $(SRC) *.h
	$(CC) $(CFLAGS) -shared -o $@ $(SRC) -lm

.PHONY: clean
clean:
	rm -f libairc.so
