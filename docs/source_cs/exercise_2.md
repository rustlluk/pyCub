# Plynulé pohyby (Smooth movements)

Úkolem je provádět plynulé pohyby rukou robota. Robot má být schopen pohybovat se po
přímce nebo po kružnici s plynulou trajektorií — pohyb tedy musí být spojitý a bez trhání.

![Plynulé pohyby](../../exercises/exercise_2/exercise_2.gif)

## Úkol
Implementujte funkci `move()` v souboru [exercise_2.py](https://github.com/rustlluk/pycub/blob/master/exercises/exercise_2/exercise_2.py), která bude pohybovat rukou robota po přímce nebo kružnici.

- Funkce přijímá čtyři argumenty:
  - `client` – instance třídy `pyCub` ovládající simulaci
  - `action` – řetězec `"line"` (přímka) nebo `"circle"` (kružnice)
  - `axis` – seznam indexů os (0 = x, 1 = y, 2 = z). Pro úsečku zadejte jednu až tři různé osy. Pro kružnici zadejte jednu osu kolmou k její rovině.
  - `r` – seznam v metrech s jednou hodnotou pro každou zadanou osu. Pro úsečku zadejte posuny včetně znaménka, pro kružnici kladný poloměr.
- Ukázkové vstupy:
  - `action="circle", axis=[0], r=[0.01]` – koncový efektor opíše kružnici kolem osy x s poloměrem 0,01 m
  - `action="line", axis=[1], r=[-0.05]` – koncový efektor se posune po přímce v ose y o −0,05 m
  - `action="line", axis=[0, 1], r=[0.05, -0.05]` – koncový efektor se posune současně v ose x o 0,05 m a v ose y o −0,05 m (výsledkem je jedna šikmá přímka)
- Funkce **musí** vrátit dvě hodnoty: počáteční a koncovou pózu trajektorie
  - obě získejte pomocí `client.end_effector.get_position()`

## Bodování
Po nastavení ruky do výchozí polohy změřte počáteční pózu. Koncovou pózu změřte po dokončení pohybu v pozdějším kroku simulace. Tester hodnotí obě vrácené pózy a polohy ruky zaznamenané mezi těmito dvěma kroky.

- Tester spustí 10 náhodných případů. Za každý získáte 1 bod při splnění všech tří kritérií.
- Kruhové i přímkové pohyby se vyhodnocují podle tří dílčích kritérií:
  - **kružnice**:
    - za střed se bere průměrná poloha všech měřených bodů. Směrodatná odchylka jejich vzdáleností od tohoto středu musí být `< r * 0.125`
    - absolutní rozdíl mezi průměrným naměřeným a požadovaným poloměrem musí být `< r * 0.1`
    - průměrná vzdálenost bodů od očekávané roviny musí být menší než 0,1 m
  - **přímka**:
    - rozdíl délky změřené dráhy a očekávané délky úsečky musí být menší než 0,0075 m
    - úhel mezi požadovaným směrem a součtem jednotkových směrových vektorů všech nenulových posunů musí být menší než 0,1 rad
    - průměrná vzdálenost všech bodů od očekávané přímky musí být menší než 0,01 m
- **Plynulost pohybu není automatickým testerem kontrolována!**
- U kružnice také ověřte, že ruka opíše celou kružnici a vrátí se do výchozí polohy. Tři bodovaná kritéria hodnotí pouze poloměr a odchylku od roviny.
- Pokud při importu nebo volání `move()` či při vyhodnocení případu dojde k výjimce, tester skončí a zapíše celkové skóre 0, i když předchozí případy uspěly. Podrobnosti o chybě najdete v souboru `results/results.html`.
- **Kód by měl být co nejobecnější**, aby fungoval pro jakýkoli povolený vstup (nepište např. dlouhé `if/else` větvení pro každou kombinaci os).

## Požadavky
**Pro správnou funkci testeru** [exercise_2_tester.py](https://github.com/rustlluk/pycub/blob/master/exercises/exercise_2/exercise_2_tester.py):
- nevytvářejte nového klienta, použijte předaný argument `client`
- nepřejmenovávejte funkci ani soubor
- **vraťte dvě hodnoty:** počáteční a koncovou pózu trajektorie typu `utils.Pose`

**Pro správné splnění úlohy:**
- **Nevypínejte** gravitaci
- Udělejte pohyb co nejplynulejší
