# flatbot-sim

**Czy robot domowy da sobie radę w tym mieszkaniu? Symulacja fizyki, która odpowiada, zanim ktoś go kupi.**

[In English](README.md)

[![Robot przewraca się bez obciążnika, potem chwyta kubek i odstawia go na wyspę](media/robot.gif)](media/film-pl.mp4)

*Kliknij, aby obejrzeć film (75 s, bez dźwięku). Mieszkanie jest wymyślone. Żaden prawdziwy robot jeszcze tego nie zrobił.*

[XLeRobot](https://github.com/Vector-Wangel/XLeRobot), czyli dwa ramiona na wózku, ma przenieść kubek ze stołu na wyspę kuchenną. Silniki, tarcie, luzy i błędy czujników liczy [MuJoCo](https://mujoco.org). Kubek i krawędzie blatów robot znajduje na obrazie z własnej kamery, za pomocą dwóch małych sieci neuronowych.

| | Udane próby |
| --- | --- |
| Ramiona na fabrycznej wysokości | **0 z 60** |
| Ramiona 13 cm wyżej | **59 z 60** (przedział 95%: od 91% do 100%) |

Co symulacja pokazała, zanim ktokolwiek wydał pieniądze:

- **Ramiona są za nisko.** Z fabrycznej wysokości ramię nie obsłuży i stołu (75 cm), i wyspy (92 cm).
- **Po podniesieniu ramion robot łatwo się przewraca.** W osobnym obliczeniu wystarczy pociągnąć go do przodu z siłą ok. 0,4 kg. Z 7 kg obciążenia nisko z tyłu wytrzymuje ok. 1,6 kg.
- **Potrzebny jest skaner laserowy**, którego nie ma w zestawie. Bez niego robot nie wie dokładnie, gdzie jest.

## Zobacz

- **[Robot w 3D](https://ilniczak.github.io/flatbot-sim/)**: nagrana próba. Możesz oglądać całe mieszkanie, jechać za robotem albo patrzeć jego oczami.
- **[Własne mieszkanie](https://ilniczak.github.io/flatbot-sim/planner.html)**: narysuj je i sprawdź, czy robot się zmieści i dosięgnie.

Obie strony otwierają się w przeglądarce, bez instalowania. Żeby uruchomić je na własnym komputerze, potrzebujesz programu Git i Node 20.11 lub nowszego:

```bash
git clone https://github.com/Ilniczak/flatbot-sim
cd flatbot-sim
npm start
```

Dopóki ta komenda działa, strony są pod adresem `http://localhost:4173`, tylko na Twoim komputerze.

## Uruchom symulację

W tym samym folderze (`git clone` wyżej). Potrzebne są Python 3.13, Node, a do nagrywania także ImageMagick.

```bash
python3 -m venv .venv && .venv/bin/pip install -r sim/requirements.txt
sh tools/fetch-robot.sh                                   # kształty robota, 19 MB
npm install && npx playwright install chromium            # rysuje obraz z kamery robota
npm run trials -- --trials 12 --raise-arms 0.13
npm test
```

## Własne mieszkanie

Narysuj je w **[kreatorze](https://ilniczak.github.io/flatbot-sim/planner.html)**: ustaw wymiary pokoju, przesuń meble, wpisz dokładne liczby. Strona pokazuje mieszkanie w 3D i od razu mówi, czy robot się zmieści, przejedzie i dosięgnie. Liczy to tymi samymi regułami co symulacja. Plan nie opuszcza Twojej przeglądarki.

Ile prób się uda, policzy dopiero symulacja. Zainstaluj ją jak wyżej, pobierz z kreatora `place.json` i `boxes.json` do folderu `moje` i uruchom:

```bash
FLATBOT_PLACE=moje/place.json .venv/bin/python sim/evaluate.py --trials 20 --raise-arms 0.13
```

Robot podjeżdża do stołu od lewej strony planu, a do blatu od dołu. Innego układu na razie nie obsługuje. W Twoim mieszkaniu dostaje położenie kubka z niewielkim błędem, zamiast szukać go kamerą.

Co jest w którym pliku, opisuje [README po angielsku](README.md#how-it-works).

Dla kogoś, kto chce złożyć prawdziwego robota: [lista zakupów i pomiarów](docs/lista-do-robota.md) oraz [sterownik](docs/sterownik.md).

## Na co uważać

- **To symulacja.** Tarcie, masy i część błędów czujników to szacunki. Przedział w tabeli obejmuje tylko przypadek, a nie trafność tych szacunków.
- W próbach wózek nie może się przewrócić. Przewracanie policzono osobno (`flat/tip.py`).
- Podwyższenie o 13 cm to plan. Nikt go nie wydrukował ani nie sprawdził, a projektu tu nie ma.
- Robot nie rozpoznaje ludzi ani zwierząt. Sterownik nie działał jeszcze na prawdziwym sprzęcie. Przy próbach trzymaj rękę na wyłączniku zasilania silników.
- Sieci uczyły się na rysowanych obrazach innego mieszkania, za zgodą właściciela. Tego mieszkania tu nie ma.

## Licencja i autorzy

Projekt i symulacja: **Dominik Ilnicki / Ilniczak**. Kod jest na [licencji MIT](LICENSE).

Robot to [XLeRobot](https://github.com/Vector-Wangel/XLeRobot), licencja Apache 2.0, tutaj zmieniony. Cudze części i ich licencje: [THIRD_PARTY.md](THIRD_PARTY.md). Duża część kodu powstała z pomocą Claude Code.
