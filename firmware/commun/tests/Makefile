# ===========================================================================
#  AI_RC — build natif de firmware/commun/
#
#  Aucune dependance. C'est le principe du jalon J1 : ce module compile et se
#  teste sur desktop en millisecondes, avant tout materiel.
# ===========================================================================

CC      ?= gcc
CLANG   ?= clang
SRC     := ../airc_trames.c ../airc_crc.c ../airc_plausibilite.c \
           ../airc_registre.c ../airc_estimateur.c
LDLIBS  := -lm

# Discipline de compilation — cf. stack.md §4
CFLAGS  := -std=c99 -Wall -Wextra -Wshadow -Wconversion -Wsign-conversion \
           -Wdouble-promotion -Wformat=2 -Wundef -Wcast-qual -Wpointer-arith \
           -Wstrict-prototypes -Wmissing-prototypes -Werror -O2 -g

# Desinfecteurs : c'est eux qui transforment « ca n'a pas plante » en preuve
SAN     := -fsanitize=address,undefined -fno-omit-frame-pointer \
           -fno-sanitize-recover=all

.PHONY: all test fuzz fuzz-long clean

all: test

test: test_commun
	@./test_commun

test_commun: test_commun.c $(SRC)
	$(CC) $(CFLAGS) $(SAN) -o $@ $^ $(LDLIBS)

# Fuzzing autonome — sans clang ni libFuzzer
fuzz: fuzz_autonome
	@./fuzz_autonome 1000000

fuzz-long: fuzz_autonome
	@echo "CDC ENF-304 : >= 10^8 entrees. Ceci en fait 10^8 sur plusieurs graines."
	@for graine in 1 7 13 42 99 1234 31337 65537 999983 2147483647; do \
		echo "--- graine $$graine ---"; \
		./fuzz_autonome 10000000 $$graine || exit 1; \
	done
	@echo "OK — 10^8 entrees, aucun plantage"

fuzz_autonome: fuzz_analyseur.c $(SRC)
	$(CC) $(CFLAGS) $(SAN) -o $@ $^ $(LDLIBS)

# Fuzzing guide par couverture, si clang est disponible
fuzz_libfuzzer: fuzz_analyseur.c $(SRC)
	$(CLANG) -std=c99 -O2 -g -DAIRC_LIBFUZZER \
	    -fsanitize=fuzzer,address,undefined -fno-sanitize-recover=all \
	    -o $@ $^ $(LDLIBS)

clean:
	rm -f test_commun fuzz_autonome fuzz_libfuzzer *.o
	rm -rf corpus-fuzz
