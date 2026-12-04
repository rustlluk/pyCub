# Uchopení míčku (Grasp It!)

Cílem úlohy je uchopit míček ze stolu. Úloha je rozdělena na dvě části:
- najít míček na stole v obrazové rovině kamery (míček je v zorném poli robota a je zelený)
- uchopit míček: pomocí polohy míčku v obrazu a hloubkové mapy spočítat jeho 3D polohu a uchopit jej rukou

![Uchopení míčku!](../../exercises/exercise_5/exercise_5.gif)

## Úkol
Implementujte metody `find_the_ball()` a `grasp()` v souboru [exercise_5.py](https://github.com/rustlluk/pycub/blob/master/exercises/exercise_5/exercise_5.py). Obě jsou metodami třídy `Grasper`, která již obsahuje několik užitečných pomocných metod. Po uchopení zvedněte míček tak, aby byl alespoň 5 cm nad stolem.

Třída přijímá dva argumenty:
- `client` – instance třídy `pyCub` ovládající simulaci
- `eye` – název oka s kamerou (`'l_eye'` je výchozí oko testeru, `'r_eye'` je druhá možnost)

Předepsané rozhraní obou metod:
- `find_the_ball()` – bez argumentů, vrací `(u, v)` (střed míčku v obrazové rovině)
- `grasp(center)` – přijímá jeden argument `center` (2D střed z `find_the_ball()`) a při úspěšném uchopení vrací `0`

Do třídy můžete libovolně přidávat vlastní metody a atributy, tester však volá pouze `find_the_ball()` a `grasp()`. Třída `Grasper` obsahuje pomocné metody pro získání RGB a hloubkového obrazu, zpětnou projekci 2D bodu do 3D i zavření prstů.

Míček má poloměr 2,5 cm a zelený materiál s hodnotami RGB `(0, 255, 0)`. Osvětlení může změnit hodnoty pixelů v obraze.

## Bodování
- Pro úspěch vraťte z `grasp()` hodnotu `0` se spodním okrajem míčku alespoň 5 cm svisle nad deskou stolu. Tester při návratu ověří silový kontakt s dlaní nebo prstem.

## Požadavky
**Pro správnou funkci testeru** [exercise_5_tester.py](https://github.com/rustlluk/pycub/blob/master/exercises/exercise_5/exercise_5_tester.py):
- nevytvářejte nového klienta, použijte předaný argument `client`
- zachovejte názvy `Grasper`, `find_the_ball()`, `grasp()` a `exercise_5.py`
- při návratu z `grasp()` držte míček v ruce v požadované výšce

**Pro správné splnění úlohy:**
- **Nevypínejte** gravitaci
