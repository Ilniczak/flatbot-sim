# Lista do prawdziwego robota

Stan na 27 grudnia 2026. Zadanie: przenieść kubek ze stołu na wyspę robotem XLeRobot 0.4 na dwóch kołach. Wysokości blatów w tym dokumencie dotyczą wymyślonego mieszkania z `flat/`. W innym mieszkaniu wpisz własne w `flat/place.json`.

Ceny pochodzą z wyników wyszukiwarki, nie z koszyka. Sprawdź je przed zakupem. Kwoty w euro przeliczyłem po 4,43 zł.

## Zanim coś kupisz

1. **Zmierz mieszkanie** (część 2A). To nic nie kosztuje, a może wykluczyć robota.
2. **Zdecyduj: zestaw czy części osobno.** Zestaw oszczędza druk i składanie ramion, części osobno są tańsze.
3. **Nie kupuj na początek:** drugiej pary ramion do sterowania ręcznego, kamer na nadgarstki, kamery głębi. Program ich nie używa.

Program pracuje tylko lewym ramieniem. Prawe jest potrzebne dopiero do innych zadań, ale w zestawie i tak są dwa.

## 1. Zakupy

### Robot: wybierz jedną drogę

| | A. Zestaw | B. Części osobno |
| --- | --- | --- |
| Co to jest | „Combo” XLeRobot 0.4.0 z OpenELAB: dwa złożone ramiona, serwa kół i głowy, koła, części podstawy, zasilacze, 3 kamery | Lista części autorów projektu, druk 3D i składanie po Twojej stronie |
| Cena | ok. 760–800 € (3400–3550 zł) | ok. 680 € (3000 zł) z wózkiem, akumulatorem i kamerą, bez druku, narzędzi i wysyłki |
| Uwaga | Sklep podaje sprzeczne ceny, a część wariantów jest wyprzedana. Napisz do nich przed zakupem. | Lista z cenami opisuje starszą wersję na trzech kołach. Do dwóch kół potrzebne są koła 5 cali i łożyska, bez podanej ceny. |

Serwa muszą być na **12 V** (Feetech STS3215, 30 kg·cm, przełożenie 1:345). Wersja na 7,4 V jest za słaba i nie była sprawdzana w symulacji.

### Dokupić

| Co | Po co | Cena | Przy A | Przy B |
| --- | --- | --- | --- | --- |
| **Lidar 2D RPLIDAR C1** | Robot poznaje po nim, gdzie jest. Bez niego program nie działa jak w testach. | ok. 380–390 zł (Kamami) | tak | tak |
| **Kamera Logitech C920** na głowę | Sieć szukająca kubka uczyła się na jej kącie widzenia. Kamera z zestawu może mieć inny. | ok. 290–360 zł | tak | jest na liście |
| **Wózek IKEA RÅSKOG 35 × 45 × 77 cm** (większy z dwóch) | Podwozie | ok. 35 € (155 zł), cena z Finlandii | tak | jest na liście |
| **Anker SOLIX C300 DC** (288 Wh) | Zasilanie w ruchu. Na pierwsze próby na stole wystarczy zasilacz. | ok. 750–1100 zł | tak | jest na liście |
| **Podwyższenie ramion i głowy o 13 cm** | Na fabrycznej wysokości dłoń nie sięga nad wyspę: 0 udanych prób. | druk z PETG: ok. 1,7 kg materiału i 20 śrub M5 z nakrętkami samohamownymi i szerokimi podkładkami. Projektu do druku nie ma w tym repozytorium: nikt go jeszcze nie wydrukował ani nie sprawdził. | tak | tak |
| **Obciążniki 3 kg i 4 kg, 2 pasy z klamrą** | Bez nich robot z wyciągniętymi ramionami łatwo przewraca się do przodu. 3 kg na najniższej półce, 4 kg na środkowej, przy brzegu po stronie przeciwnej do ramion. | np. szczelne worki z suchym piaskiem w pudełkach; ceny nie sprawdzałem | tak | tak |
| **Uchwyt lidaru** | Z przodu wózka, środek 20 cm nad podłogą, widok po 120° w lewo i w prawo | druk | tak | tak |
| **Cienka guma lub miękkie nakładki na palce** | Śliskie palce pogarszają wynik | ok. 20–50 zł, mój szacunek | tak | tak |
| **Wyłącznik awaryjny** na przewodzie 12 V | Ma odciąć silniki jednym ruchem | ok. 50 zł, mój szacunek | tak | tak |
| **Komputer** | Na początek Twój laptop, do 2 kg, na środkowej półce wózka (do 6 kg na półkę, 18 kg łącznie). Raspberry Pi 5 8 GB kosztuje ok. 840–900 zł; nie sprawdzałem, czy nadąży z obrazem. | 0 zł na start | – | – |

**Razem, bez komputera, druku i wysyłki: droga A ok. 5100–5700 zł, droga B ok. 3500–3600 zł plus koła i łożyska.**

Zamiast RPLIDAR C1 może być D500 (ok. 430–600 zł). Oba mają w opisach błąd do około 3 cm.

## 2. Pomiary

W symulacji zwiększałem po jednym błędzie i patrzyłem, ile prób z 40 się uda. Bez zmian: 39. Mierzyłem to w modelu innego mieszkania, którego tu nie ma. Próby były bez obrazu z kamery, a różnice 1–3 prób mogą być przypadkiem.

| Co pogorszyłem | Udane z 40 | Wniosek |
| --- | --- | --- |
| Kamera 1,5 cm od miejsca, gdzie program ją ma (było 0,5) | **30** | Mierz bardzo dokładnie |
| Wysokości blatów z błędem 1,2 cm (było 0,4) | **31**, dotknięcia mebli w 6 | Mierz bardzo dokładnie |
| Położenie kubka z obrazu 2,5 raza gorsze (ok. 2 cm) | **31** | Sprawdź na prawdziwej kamerze |
| Zera przegubów 2° obok (było 0,7°) | **32** | Kalibruj starannie |
| Tarcie palców 0,15 (było ok. 0,35) | **34** | Daj gumę na palce |
| Serwa o 40% bardziej miękkie | **35** | Zmierz ugięcie |
| Szczęka prawie o połowę słabsza | 38 | Mało ważne |
| Lidar z błędem 2 / 3 cm (było 1) | 38 / 40 | Tani lidar wystarczy |
| Lidar 3 cm i meble przesunięte o 4 cm | 40 | Ustawienie mebli może się lekko różnić |
| Luz w przekładniach 0,8° w każdą stronę (było 0,3) | 39 | Mało ważne |

Liczby w nawiasach i w pierwszej kolumnie to typowy błąd, pojedynczy może być dwa razy większy.

### A. Mieszkanie: miarka, przed zakupem

- [ ] Wysokość stołu, w planie 75,0 cm. **Dokładność 3 mm**, w miejscu, gdzie stoi kubek: ______
- [ ] Wysokość wyspy, w planie 92,0 cm. **Dokładność 3 mm**: ______
- [ ] Najwęższe przejście na trasie: ______
- [ ] Jak daleko blaty wystają poza nogi i szafki: ______
- [ ] Progi, dywany i kable na trasie, wysokość w mm. Nikt nie podaje, co robot przejedzie: ______
- [ ] Kubek: wysokość 8,2–9,8 cm, średnica 7,7–8,5 cm, ścianka 4–5 mm. Inne nie były sprawdzane: ______
- [ ] Szkło, lustra i czarne błyszczące powierzchnie 20 cm nad podłogą. Lidar może ich nie widzieć: ______

### B. Wózek: przed zaprojektowaniem podwyższenia

- [ ] Wysokość brzegu górnej półki i grubość pręta: ______
- [ ] Długość i głębokość górnej półki w środku: ______
- [ ] Rozstaw kół przód–tył, w symulacji 215 mm. Mniejszy oznacza, że robot łatwiej się przewróci: ______

### C. Robot: po złożeniu

- [ ] **Położenie kamery** względem lewego ramienia, do 5 mm i 0,5°. Najlepiej kalibracją z tablicą w kratkę: ______
- [ ] **Zera przegubów** lewego ramienia, każdy do 0,7°: ______
- [ ] Wysokość podstawy ramienia nad podłogą, w symulacji 91,2 cm z podwyższeniem: ______
- [ ] Ugięcie wyprostowanego ramienia z ciężarem 300 g, w mm: ______
- [ ] Średnica kół i rozstaw. Mierzy je krok `kola`: ______
- [ ] Masa całości, w symulacji ok. 20 kg z obciążnikami: ______
- [ ] Lidar: 20 odczytów ściany z 0,5, 1 i 2 m, średni błąd: ______
- [ ] Siła pchania wózka wagą do bagażu, w symulacji 30–50 N: ______

### D. Tarcie: 10 minut, bez elektroniki

Połóż kubek na desce z materiałem palców i podnoś jeden koniec, aż kubek ruszy. Zapisz kąt.

- [ ] Kubek na materiale palców. **Co najmniej 19°** (tarcie 0,35). Poniżej 11° daj gumę: ______
- [ ] Kubek na kamieniu takim jak wyspa, w symulacji ok. 17°: ______

## 3. Pierwsze uruchomienie

Przechodź dalej dopiero po zaliczeniu kroku. Przez cały czas trzymaj rękę na wyłączniku.

1. **Ramię na stole, bez wózka.** Chwyta i odstawia kubek, którego położenie wpisujesz ręcznie. Cel: 18 z 20.
2. **Kamera.** Robot podaje położenie kubka, a Ty mierzysz miarką. Cel: zwykle do 1 cm.
3. **Jazda bez ramion**, najpierw po pustej podłodze. Hamowanie po dotknięciu pudła kartonowego. Cel: 10 z 10.
4. **Lidar w mieszkaniu.** Położenie podane i zmierzone. Cel: do 3 cm.
5. **Całość z plastikowym kubkiem.** Cel: 18 z 20.
6. **Całość z ceramicznym**, pustym kubkiem. Koc na podłodze przy stole i wyspie.

## 4. Czego jeszcze nie ma w programie

- **Próby na prawdziwym sprzęcie.** Sterownik jest napisany ([sterownik.md](sterownik.md)), ale działał dotąd tylko na udawanym sprzęcie.
- **Szukania miejsca od zera.** Robot musi ruszać z zaznaczonego miejsca, np. taśmą na podłodze, z dokładnością ok. 30 cm.
- **Reakcji na ludzi i zwierzęta.** Robot ich nie rozpoznaje. Uruchamiaj go tylko pod nadzorem.
- **Pewności, że wózek się nie przewróci.** Podwyższenie jest zaprojektowane i policzone na wytrzymałość, ale nikt go jeszcze nie wydrukował. Bez obciążników robot z wyciągniętymi ramionami przewracał się w obliczeniach już przy pociągnięciu z siłą ok. 0,4–0,5 kg. Z obciążnikami wytrzymuje w symulacji 14 N (ok. 1,4 kg), a przewraca się przy 17 N. To szacunek na przyjętych masach i rozstawie kół. Symulacja w mieszkaniu nie pokazuje przewracania. Przed pierwszą jazdą zrób próbę z kroku „Sprawdź, czy się nie przewraca” w instrukcji i nie woź gorących napojów.

## Źródła

- Zestaw: [OpenELAB, XLeRobot 0.4.0](https://openelab.io/products/wowrobo-robotics-xlerobot-dual-arm)
- Lista części: [dokumentacja XLeRobot](https://xlerobot.readthedocs.io/en/latest/hardware/getting_started/material.html), [wersja na dwóch kołach](https://xlerobot.readthedocs.io/en/latest/hardware/getting_started/assemble_2wheel.html)
- Lidar: [RPLIDAR C1, Kamami](https://kamami.pl/en/laser-scanner/1189121-slamtec-rplidar-c1-laser-ranging-sensor-360-omnidirectional-lidar-millimeter-level-high-definitio-5906623483501.html), [D500, Kamami](https://kamami.pl/en/laser-scanner/1188450-d500-developer-kit-dtof-laser-ranging-sensor-360-omni-directional-lidar-uart-bus-5906623483419.html), [dokładność C1, Waveshare](https://www.waveshare.com/rplidar-c1.htm)
- Kamera: [Logitech](https://www.logitech.com/pl-pl/shop/p/c920-pro-hd-webcam.960-001055), [x-kom](https://www.x-kom.pl/p/78034-kamera-internetowa-logitech-c920-pro-full-hd.html)
- Akumulator: [Ceneo](https://www.ceneo.pl/175862485), [Amazon](https://www.amazon.pl/zasilania-Anker-przeno%C5%9Bna-akumulator-bezladowarki/dp/B0D62PMB3R)
- Wózek: [IKEA Finlandia](https://www.ikea.com/fi/en/p/raskog-trolley-white-30586783/)
- Raspberry Pi 5: [Botland](https://botland.com.pl/1655-moduly-i-zestawy-raspberry-pi-5)
- Dane robota: `robots/sources.md` i `robots/xlerobot.json`
