/* Faux <SPI.h> pour banc natif — voir tests/faux/SdFat.h.
 * `journal.h` ne fait que porter un `SPIClass*` : depuis la suppression de
 * `Journal::monter_carte()`, plus une seule ligne de `journal.cpp` n'appelle
 * quoi que ce soit dessus. Une classe vide suffit donc, et le fait qu'elle
 * suffise est en soi une propriete verifiee par la compilation de ce banc. */
#ifndef AIRC_FAUX_SPI_H
#define AIRC_FAUX_SPI_H

class SPIClass {
public:
    void begin() {}
};

#endif /* AIRC_FAUX_SPI_H */
