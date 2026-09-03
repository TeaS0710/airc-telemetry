"""AI_RC — decodeur COBS du pont USB station sol -> PC.

CDC IF-02 : « Sol <-> PC : USB CDC, trames encadrees (COBS). »

⚠️ POURQUOI CE FICHIER EXISTE, ET POURQUOI SI TARD.
`firmware/sol/src/pont_usb.h` portait, ecrit noir sur blanc, cet avertissement :

    « ECART CONNU AVEC pc/ingest.py DANS SON ETAT ACTUEL. Ce module ecrit du
      COBS, comme l'exige IF-02 ; pc/ingest.py alimente aujourd'hui l'analyseur
      avec les octets bruts du port, sans etape de decapsulation. [...] C'est
      signale ici parce que c'est le genre d'ecart qui, non dit, se decouvre au
      premier essai sur piste. »

La prediction etait exacte. Constat du 2 septembre 2026, les deux cartes
alimentees, le lien radio etabli :

    station sol -> USB : 151 blocs COBS en 15 s, tailles stables (34 et 115 o)
    pc/protocole.Analyseur : trames_ok=0, crc_faux=152, octets_rejetes=11323

Aucune trame n'a JAMAIS traverse la chaine complete vehicule -> radio -> sol ->
USB -> PC. Le lien radio marchait, la station relayait, le PC lisait — et le
CRC echouait sur 100 % des trames parce que l'analyseur voyait des octets
encore encadres. Un ecart connu, ecrit, et jamais comble.

⚠️ CE DECODEUR EST UNE TRANSCRIPTION, PAS UNE REECRITURE. Il suit pas a pas
`firmware/sol/src/cobs.cpp` — meme decoupage en cas, memes refus, memes
compteurs. Toute divergence entre les deux serait exactement le genre de
defaut que ce projet combat : deux implementations d'un meme contrat qui
derivent l'une de l'autre sans que rien ne le dise. `pc/test_cobs.py` les
confronte sur les memes vecteurs.

⚠️ ENTREE HOSTILE (CDC EF-505). Ce flux vient d'un cable : il peut etre
tronque, bruite, ou repris en cours de bloc. Le decodeur ne livre JAMAIS un
bloc partiel — un bloc partiel passerait pour une trame courte parfaitement
plausible, et le CRC ne le rattraperait pas toujours. Chaque rejet est compte.
"""

from __future__ import annotations

from dataclasses import dataclass, field

# Meme borne que le C (`AIRC_COBS_BLOC_MAX`). Un bloc plus long est refuse
# entier, jamais tronque.
BLOC_MAX = 300


@dataclass
class StatistiquesCobs:
    """Compteurs, un par cause de rejet. Aucun rejet n'est silencieux."""

    blocs_livres: int = 0
    blocs_malformes: int = 0
    blocs_trop_longs: int = 0
    octets_rejetes: int = 0


@dataclass
class DecodeurCobs:
    """Decodeur incremental : on l'alimente par morceaux de taille quelconque.

    Les frontieres de blocs ne coincident pas avec les lectures du port serie ;
    l'etat est donc porte entre deux appels, exactement comme dans le C.
    """

    stats: StatistiquesCobs = field(default_factory=StatistiquesCobs)
    _bloc: bytearray = field(default_factory=bytearray)
    _code: int = 0xFF
    _reste: int = 0
    _debut_groupe: bool = True
    _bloc_perdu: bool = False

    def _reinit_bloc(self) -> None:
        self._bloc = bytearray()
        self._code = 0xFF
        self._reste = 0
        self._debut_groupe = True
        self._bloc_perdu = False

    def alimenter(self, octets: bytes) -> list[bytes]:
        """Rend la liste des blocs COMPLETS decodes dans ce morceau."""
        livres: list[bytes] = []

        for b in octets:
            # ---- delimiteur : fin de bloc ---------------------------------
            if b == 0:
                if self._bloc_perdu:
                    # Deja compte au moment du debordement.
                    self._reinit_bloc()
                    continue
                if not self._debut_groupe:
                    # Le delimiteur tombe au milieu d'un groupe : l'emetteur a
                    # annonce plus d'octets qu'il n'en a envoyes. Bloc refuse
                    # ENTIER.
                    self.stats.blocs_malformes += 1
                    self.stats.octets_rejetes += len(self._bloc)
                    self._reinit_bloc()
                    continue
                if self._code == 0xFF and len(self._bloc) == 0:
                    # Deux delimiteurs de suite : resynchronisation volontaire
                    # de l'emetteur, pas une erreur.
                    self._reinit_bloc()
                    continue
                livres.append(bytes(self._bloc))
                self.stats.blocs_livres += 1
                self._reinit_bloc()
                continue

            # ---- bloc deja condamne : on attend le delimiteur -------------
            if self._bloc_perdu:
                self.stats.octets_rejetes += 1
                continue

            # ---- octet de code --------------------------------------------
            if self._debut_groupe:
                # L'octet nul implicite appartient au groupe PRECEDENT, et il
                # n'existe que si un groupe suivant arrive. `code == 0xFF`
                # marque a la fois « groupe plein, pas de zero implicite » et
                # l'etat initial.
                if self._code != 0xFF:
                    if len(self._bloc) >= BLOC_MAX:
                        self.stats.blocs_trop_longs += 1
                        self._bloc_perdu = True
                        self.stats.octets_rejetes += 1
                        continue
                    self._bloc.append(0)
                self._code = b
                self._reste = b - 1
                self._debut_groupe = self._reste == 0
                continue

            # ---- octet de donnee ------------------------------------------
            if len(self._bloc) >= BLOC_MAX:
                self.stats.blocs_trop_longs += 1
                self._bloc_perdu = True
                self.stats.octets_rejetes += 1
                continue
            self._bloc.append(b)
            self._reste -= 1
            if self._reste == 0:
                self._debut_groupe = True

        return livres


def encoder(charge: bytes) -> bytes:
    """Encode un bloc, delimiteur 0x00 compris.

    Present pour que les tests puissent faire l'aller-retour et pour la voie
    montante PC -> station. Meme algorithme que `airc_cobs_encoder`.
    """
    sortie = bytearray()
    groupe = bytearray()

    def vider(code_plein: bool) -> None:
        sortie.append(len(groupe) + 1)
        sortie.extend(groupe)
        groupe.clear()

    for octet in charge:
        if octet == 0:
            vider(False)
        else:
            groupe.append(octet)
            if len(groupe) == 254:
                vider(True)
    vider(False)
    sortie.append(0)
    return bytes(sortie)
