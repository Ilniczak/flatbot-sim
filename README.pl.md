# Will it carry?

**Czy robot domowy przyniesie Ci kubek do kuchni? Sprawdź, zanim go kupisz.**

**[Zobacz robota w 3D](https://ilniczak.github.io/will-it-carry/)** · **[Sprawdź własne mieszkanie](https://ilniczak.github.io/will-it-carry/planner.html)** · [Film](media/film-pl.mp4) · [In English](README.md)

[![Robot przewraca się bez obciążnika, potem chwyta kubek i odstawia go na wyspę](media/robot.gif)](media/film-pl.mp4)

*Kliknij, aby obejrzeć film (75 s, bez dźwięku). Mieszkanie jest wymyślone. Żaden prawdziwy robot jeszcze tego nie zrobił.*

To symulacja fizyki. [XLeRobot](https://github.com/Vector-Wangel/XLeRobot), czyli dwa ramiona na wózku, ma przenieść kubek ze stołu na wyspę kuchenną. Silniki, tarcie, luzy i błędy czujników liczy [MuJoCo](https://mujoco.org). Kubek i krawędzie blatów robot znajduje na obrazie z własnej kamery, za pomocą dwóch małych sieci neuronowych.

| | Udane próby |
| --- | --- |
| Ramiona na fabrycznej wysokości | **0 z 60** |
| Ramiona 13 cm wyżej | **59 z 60** (przedział 95%: od 91% do 100%) |

Co symulacja pokazała, zanim ktokolwiek wydał pieniądze:

- **Ramiona są za nisko.** Z fabrycznej wysokości ramię nie obsłuży i stołu (75 cm), i wyspy (92 cm).
- **Po podniesieniu ramion robot łatwo się przewraca.** W osobnym obliczeniu wystarczy pociągnąć go do przodu z siłą ok. 0,4 kg. Z 7 kg obciążenia nisko z tyłu wytrzymuje ok. 1,6 kg.
- **Potrzebny jest skaner laserowy**, którego nie ma w zestawie. Bez niego robot nie wie dokładnie, gdzie jest.

## Własne mieszkanie

[![Kreator mieszkania: plan z trasą robota, widok 3D i wynik sprawdzenia](media/planner-pl.jpg)](https://ilniczak.github.io/will-it-carry/planner.html)

**[Otwórz kreator](https://ilniczak.github.io/will-it-carry/planner.html)**, ustaw wymiary pokoju i przesuń meble. Od razu zobaczysz, czy robot się zmieści, przejedzie i dosięgnie. Niczego nie instalujesz, a plan zostaje w Twojej przeglądarce.

Ile prób się uda, policzy dopiero symulacja, którą uruchamia się na komputerze. [Zainstaluj ją](#uruchom-symulację), pobierz z kreatora `place.json` i `boxes.json` do folderu `moje` i uruchom:

```bash
FLATBOT_PLACE=moje/place.json .venv/bin/python sim/evaluate.py --trials 20 --raise-arms 0.13
```

## Uruchom symulację

Potrzebujesz programu Git, Pythona 3.13 i Node 20.11 lub nowszego. Komendy są na Maca i Linuksa, a na Windowsie użyj WSL.

```bash
git clone https://github.com/Ilniczak/will-it-carry
cd will-it-carry
python3 -m venv .venv && .venv/bin/pip install -r sim/requirements.txt
sh tools/fetch-robot.sh
npm run trials -- --trials 12 --raise-arms 0.13
```

`pip` instaluje silnik fizyki, a `fetch-robot.sh` pobiera kształty robota (19 MB) z repozytorium XLeRobot. W tych próbach robot dostaje położenie kubka z niewielkim błędem.

Żeby powtórzyć wynik z tabeli, w którym robot szuka kubka kamerą (około 15 minut):

```bash
npm install && npx playwright install chromium
npm run trials -- --trials 60 --first 91000 --raise-arms 0.13 --eyes
```

`npm test` uruchamia testy. `npm start` pokazuje strony z Twojej kopii pod adresem `http://localhost:4173`, dopóki działa.

Co robi który plik: **[jak to działa](docs/how-it-works.md)** (po angielsku). Dla kogoś, kto chce złożyć prawdziwego robota: [lista zakupów i pomiarów](docs/lista-do-robota.md) oraz [sterownik](docs/sterownik.md).

## Na co uważać

- **To symulacja.** Tarcie, masy i część błędów czujników to szacunki. Przedział w tabeli obejmuje tylko przypadek, a nie trafność tych szacunków.
- W próbach wózek nie może się przewrócić. Przewracanie policzono osobno (`flat/tip.py`).
- Podwyższenie o 13 cm to plan. Nikt go nie wydrukował ani nie sprawdził, a projektu tu nie ma.
- Robot nie rozpoznaje ludzi ani zwierząt. Sterownik nie działał jeszcze na prawdziwym sprzęcie. Przy próbach trzymaj rękę na wyłączniku zasilania silników.
- Sieci uczyły się na rysowanych obrazach innego mieszkania, za zgodą właściciela. Tego mieszkania tu nie ma.

## Drugi robot

Robot sprzątający musi się tylko zmieścić. [Will it vacuum?](https://github.com/Ilniczak/will-it-vacuum/blob/main/README.pl.md) to jego symulator w przeglądarce: rysujesz mieszkanie i widzisz, czy robot wszędzie wjedzie, a jeśli nie, to co przesunąć.

## Licencja i autorzy

Projekt i symulacja: **Dominik Ilnicki / Ilniczak**. Kod jest na [licencji MIT](LICENSE).

Robot to [XLeRobot](https://github.com/Vector-Wangel/XLeRobot), licencja Apache 2.0, tutaj zmieniony. Cudze części i ich licencje: [THIRD_PARTY.md](THIRD_PARTY.md). Duża część kodu powstała z pomocą Claude Code.
