# Řízení pohledu (Gaze control)

Cílem této úlohy je implementovat řízení pohledu (gaze controller) pro robota iCub,
které dokáže sledovat míček pohybující se po stole. Úloha je zjednodušena na 2D případ
(míček se pohybuje v osách *x* a *y*). K dispozici máte vektor z hlavy k míčku (kam se
má robot dívat) a vektor směru, kam se robot dívá právě teď.

![Řízení pohledu](../../exercises/exercise_3/exercise_3.gif)

## Úkol
Implementujte funkci `gaze()` v souboru [exercise_3.py](https://github.com/rustlluk/pycub/blob/master/exercises/exercise_3/exercise_3.py), která bude řídit pohled robota při sledování míčku.

- Funkce přijímá tři argumenty:
  - `client` – instance třídy `pyCub` ovládající simulaci
  - `head_direction` – normalizovaný vektor představující aktuální směr pohledu robota
  - `head_ball_direction` – normalizovaný vektor z hlavy robota směrem k míčku (cílový směr pohledu)
- Funkce má ovládat krční klouby robota tak, aby sledoval míček:
  - pohyb **musí** být neblokující. Použijte parametr `wait=False` u polohového řízení nebo použijte rychlostní řízení.
  - v této funkci **nevolejte** `update_simulation()`

## Bodování
Každý běh trvá 10 sekund. Tester v každém kroku měří úhlovou chybu ve stupních. Samostatný tester ve výchozím nastavení spustí 10 běhů. Tlačítko **Spustit tester cvičení** ve Studiu spustí 3 běhy pro rychlejší kontrolu. Každý běh je za 1 bod.

| Ztráta za běh | Průměrná absolutní chyba | Maximální chyba |
| --- | --- | --- |
| 0 % | Méně než 0,5° | Méně než 2° |
| 25 % | | Od 2° do méně než 5° |
| 50 % | Od 0,5° do méně než 1° | Od 5° do méně než 10° |
| 75 % | Od 1° do méně než 5° | |
| 100 % | 5° a více | 10° a více |

Obě ztráty sečtěte a odečtěte od bodu za běh. Výsledek za každý běh je nejméně 0 bodů.

## Požadavky
**Pro správnou funkci testeru** [exercise_3_tester.py](https://github.com/rustlluk/pycub/blob/master/exercises/exercise_3/exercise_3_tester.py):
- nevytvářejte nového klienta, použijte předaný argument `client`
- nepřejmenovávejte funkci ani soubor
- **používejte neblokující pohyby**, tj. parametr `wait=False` nebo rychlostní řízení
- v žádném místě kódu **nevolejte** `update_simulation()`

**Pro správné splnění úlohy:**
- **Nevypínejte** gravitaci
