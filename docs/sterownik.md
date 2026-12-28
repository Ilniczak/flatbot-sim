# Sterownik prawdziwego robota

Program, który przenosi kubek w symulacji, steruje przez ten plik także prawdziwym XLeRobotem 0.4 na dwóch kołach. **Na prawdziwym sprzęcie nikt go jeszcze nie uruchomił.** Sprawdzony jest na udawanym: serwa, lidar i kamera odpowiadają tymi samymi bajtami co prawdziwe, a za nimi działa symulacja mieszkania. Tak przeniósł kubek w wymyślonym mieszkaniu w 57 z 60 prób z obrazem z kamery i niczego nie dotknął.

Co kupić i zmierzyć, jest w [lista-do-robota.md](lista-do-robota.md).

## Przygotowanie laptopa

Laptop jedzie na wózku, z Linuksem albo macOS i Pythonem 3.13. Symulator nie jest potrzebny.

```bash
python3 -m venv .venv
.venv/bin/pip install -r sim/requirements-robot.txt
.venv/bin/python sim/setup_robot.py            # wypisuje kroki
```

Podłącz oba łańcuchy serw, lidar i kamerę. Wyłącz usypianie laptopa. Na Linuksie dodaj się do grupy `dialout`, inaczej porty będą niedostępne.

**Zasada:** przy każdym kroku, w którym coś się rusza, trzymaj rękę na wyłączniku zasilania silników. Ctrl+C zatrzymuje koła, ale nie zastępuje wyłącznika.

## Kroki

Każdy uruchamia się tak: `.venv/bin/python sim/setup_robot.py porty`. Wyniki trafiają do `robots/real.json`. Krok nie ruszy, jeśli brakuje wcześniejszego.

| Krok | Co robi | Co jest potrzebne | Kiedy jest dobrze |
| --- | --- | --- | --- |
| `porty` | Znajduje serwa i lidar, pokazuje napięcie | Zasilanie 12 V | Łańcuch 1: serwa 1–8, łańcuch 2: serwa 1–6, 9, 10, ok. 12 V |
| `zera` | Kierunki i zera silników. Silniki są luźne, przeguby ruszasz ręką | Druga osoba do podparcia ramion | Program nie każe powtarzać przegubów |
| `punkty` | Dokładniejsze zera lewego ramienia. Dotykasz palcami ośmiu zmierzonych punktów | Kartka z punktami, miarka | Zostaje błąd do 5 mm |
| `kola` | Kierunek kół, długość metra i pełnego obrotu | 2 m podłogi, taśma, miarka | Promień ok. 6,35 cm |
| `meble` | Zapisuje wysokość stołu i wyspy | Miarka, 3 mm | – |
| `kamera` | Gdzie jest kamera i dokąd patrzy | Szachownica 10 × 7 pól wydrukowana i przyklejona do tektury, na stole przed robotem | Zostaje błąd poniżej 1 piksela |
| `gdzie` | Sprawdza, czy lidar rozpoznaje mieszkanie | Robot na znaku startu | Do kilku cm od znaku |
| `kubek` | Podaje, gdzie widzi kubek | Robot przy stole | Do 1 cm od zmierzonego |
| `chwyt` | Podnosi kubek i odstawia, wózek stoi | Plastikowy kubek | 18 z 20 |
| `jedz` | Całe zadanie | Pusta droga, nikogo obok | – |

Jeśli prawego ramienia nie ma, ustaw `"right_arm": false` w `robots/real.json`.

**Znak startu:** x = 3,7 m, y = 1,0 m na planie, przodem w stronę rosnącego y (`start` w `robots/real.json`). Lidar poprawi do ok. 30 cm i 14 stopni. Gdy błąd jest większy, robot nie ruszy.

## Kiedy zatrzymuje się sam

- serwo nie odpowiada albo zgłasza błąd, jest gorętsze niż 65 stopni albo napięcie spada poniżej 10,8 V na sekundę,
- lidar albo kamera milknie,
- koła pchają, a wózek stoi: wycofuje się i szuka innej drogi, za trzecim razem kończy,
- ramię dostałoby polecenie skoku,
- program zawiesi się na 0,4 s podczas jazdy.

Po zatrzymaniu koła stoją, a ramiona trzymają dalej, żeby nie upuścić kubka. Silniki wyłączają się dopiero po Twoim Enterze.

**Tego nie robi:** nie rozpoznaje ludzi, zwierząt ani rzeczy, których nie ma na planie. Gdy zawiesi się cały laptop albo wypadnie kabel, koła mogą kręcić się dalej. Dlatego potrzebny jest wyłącznik.

## Co może nie zgadzać się z prawdziwym sprzętem

- **Siła szczęki.** Program poznaje ją po tym, jak mocno serwo napędza silnik, a przelicznik (`jaw_effort`) pochodzi z jednego cudzego pomiaru. Jeśli kubek się wyślizguje, zwiększ siłę, zmniejszając tę liczbę, np. z 1,44 na 1,2.
- **Opóźnienie kamery** (`delay`, 0,08 s) jest założone. Za małe sprawi, że wózek staje przy stole o kilka mm za blisko lub za daleko.
- **Ostrość kamery** (`focus`) jest ustawiona na daleko. Jeśli obraz kubka jest nieostry, spróbuj 10–40.
- **Obiektyw kamery przed osią szyi** (`ahead_of_neck`) trzeba zmierzyć linijką w metrach i wpisać przed krokiem `kamera`.
- **Lidar** ma być z przodu wózka, w połowie szerokości, 20 cm nad podłogą. Inne miejsce wpisz w `lidar`; `turn` to kierunek, w który patrzy jego zero, w radianach w lewo.
- **Opór szczęk i przegubów** zależy od wydruku. Dlatego po kroku `zera` ważny jest krok `punkty`.

## Dla programisty

| Plik w `sim/` | Zadanie |
| --- | --- |
| `real.py` | Sterownik: te same metody co `robot.py` |
| `parts.py` | Bajty serw STS3215 i lidaru RPLIDAR C1, kamera USB |
| `setup_robot.py` | Kroki z tabeli |
| `bench.py` | Udawany sprzęt i próby na nim: `.venv/bin/python sim/bench.py --trials 8 --eyes` |
| `test_real.py` | Testy: `npm run test:robot` |
| `basics.py` | Stałe wspólne dla programu, symulacji i sterownika |
