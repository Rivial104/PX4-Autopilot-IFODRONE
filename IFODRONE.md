# IFODRONE Changelog and Documentation file

Plik który zbiera informacje o zmianach `CHANGELOG` oraz służy jako dokumentacja oprogramowania dla platformy IFODRONE.

## CHANGELOG

Added:
- Initial commit, dodano IFODRONE.md [08.12.2025]
- Dodano gałąź ifo-model oraz odpowiedni fork submodułu gz [08.12.2025]
- Dodano gałąź ifo-airframe [08.12.2025]
- Pionowy booster 4× EDF (jeden sygnał PWM S7): alokator `IFO_BST_ROTOR`/`IFO_BST_RATIO`, tryb deweloperski `IFO_DEVEL`, model gz (4 linki `booster_0..3`, `SIM_GZ_EC_*7`), parametry 49000/4072 (`CA_ROTOR6_*`, `PWM_MAIN_FUNC7 107`); real 4072 w trybie `IFO_DEVEL 1` do kalibracji, opis w `IFODRONE-params.md` §15 [11.11.2026]
- `Tools/ifodrone/booster_tune.py` (raport z logu: parametry, łańcuch ciągu drążek→Fz→booster→PWM→bateria, zawis → `IFO_THR_HOVER`, współczynnik k kompensacji yaw) + procedura strojenia na żywo i tabela „dron się nie unosi” w `IFODRONE-params.md` §15 [02.12.2026]
- `IFO_EDF_CM_MAX`, `IFO_EDF_CM_TH` – doładowanie bocznych EDF-ów dla orientacji: od 80 % (`IFO_EDF_CM_TH`) wychylenia serw wspólny ciąg pary tej osi rośnie z trymu proporcjonalnie do żądania (trym·|τ|/0.8) (obie EDF-y jednakowo, bez wypadkowej siły bocznej), do tego sufitu; orientacja przed siłą boczną; 4072: `IFO_EDF_TRIM` 0.2 → 0.4 (stała baza), `IFO_EDF_CM_MAX` 0.8 [19.12.2026]
- `IFO_COAX_EN` (0 = coax zatrzymane, kolumny coax wyzerowane, brak sterowania yaw – testy bez coax) [02.12.2026]
- `IFO_TILT_THR_W` (udział ciągu EDF w autorytecie serwa – większe wychylenia serw przy pracujących EDF-ach) i `IFO_EDF_SLEW` (ograniczenie szybkości zmian ciągu bocznych EDF-ów, serwa przejmują moment); 4072: 0.3 / 0.5 s [02.12.2026]

Changed:
- SITL: skala jednostek Fz s = 0.72 (`CA_ROTOR*_CT` ×s, coax KM ÷s, `IFO_THR_*` ×s) – z boosterem hover > `IFO_THR_MAX`, dron nie startował [11.11.2026]

- Booster = Fz, coax = tylko yaw: fizyczna kolumna boostera w pseudo-inwersji, kolumny coax tylko z momentem reakcyjnym; jeden silnik coax naraz (górny +yaw, dolny −yaw), jego Fz odejmowany od boostera (priorytet ciągu); modele krzywej ciągu `IFO_CX_TMF`/`IFO_BST_TMF`; usunięty `IFO_BST_RATIO`; SITL: coax CT 0.616 / KM 0.71, booster CT 1.5, TMF 0.82/0.78, hover 0.48; real 4072: przy `IFO_DEVEL 1` w locie bez zmian, przy `IFO_DEVEL 0` wymaga kalibracji z §15 (CT boostera, `IFO_THR_MAX`, TMF); opis `IFODRONE-params.md` §15 [02.12.2026]

- **Architektura v3 – serwa wprost z orientacji** (`plan.md`): stała, blokowo-diagonalna macierz alokacji = mikser bezpośredni. Roll/pitch → serwa, symetrycznie w parach, moment 1 = pełny kąt `CA_SV_TL*_MAXA`, niezależnie od ciągu EDF. Fx/Fy → różnica w parach bocznych EDF-ów (trym `IFO_EDF_TRIM`, podłoga `IFO_EDF_MIN`). Fz → booster (wykrywany z geometrii). Yaw → jeden silnik coax. Pseudo-inwersja z `setMetricAllocation` (skala ciągu 1 jawnie); `ActuatorEffectivenessRotors` i pseudo-inwersja wróciły do treści upstreamu. `ifo_pos_control`: obrót NED → body samym kursem (pełna orientacja sprzęgała siłę boczną z przechyłem). SITL: zakres serw ±60°, `IFO_EDF_TRIM` 0.2 jak real, model serw w gz (inercja linków 0.001, tarcie 0.25). Nowe wzmocnienia roll/pitch (SITL 2.5/0.7/I 0.4, real te same), `IFO_THR_XY_MAX` ≤ pojemność pary (real 0.064, SITL 0.046) [02.12.2026]

- Airframe 4072 kompletny pod reset parametrów: przypięte ustawienia, które były tylko na płycie (`SENS_BOARD_ROT 2`, `EKF2_MULTI_IMU 3`, `SENS_IMU_MODE 0`, `IMU_GYRO_FFT_EN 1`, `CBRK_SUPPLY_CHK`), `SYS_HAS_MAG` 1 → 0 (kompas nie odpowiada, z 1 nie dałoby się uzbroić), referencje ciągu z logów 32–36: `IFO_THR_HOVER`/`MPC_THR_HOVER` 0.5 → 0.45, `IFO_THR_MAX` 2.2 → 0.5 (= `CA_ROTOR6_CT`); procedura resetu w `IFODRONE-params.md` [08.12.2026]

- Stabilized i Altitude bez sterowania prędkością/pozycją w poziomie: siła boczna Fx/Fy wyłącznie z drążka (otwarta pętla, ramka kadłuba; w Altitude automatyczna tylko oś Z), przy drążkach w środku Fx/Fy = 0 ⇒ obie EDF-y pary pracują z tym samym ciągiem, wychylenie serw daje czysty moment bez wypadkowej siły bocznej. Sterowanie prędkością/pozycją XY tylko w Position (Hold). Powód: tłumienie z akcelerometru zadawało Fy w fazie z przechyłem – logi realu 19.12 (27–34), drążki 0, para 0.71/0.10 [19.12.2026]

- Airframe 4072 pod lot w Stabilized z yaw na coax: `PWM_MAIN_FUNC3..6` 105/103/104/106 (jak na płycie od 19.12), `CA_ROTOR0/1_CT` 0.6 → 0.15 i `KM` ±0.4 → ±1.6 (mniejsza utrata ciągu przy yaw), yaw `MC_YAW_P` 1.0 / `MC_YAWRATE_P` 0.4 / `I` 0.1, `IFO_EDF_TRIM` 0.4 → 0.6, `MC_ROLL/PITCHRATE_I` 0.4 → 0.2, `MPC_MANTHR_MIN` 0.13 (integratory nie nabijają się na ziemi), `COM_FLTMODE1..6` = Stabilized. Prędkość kursu z pełnego drążka 1.5 → 0.5 rad/s we wszystkich trybach ręcznych. Wartości z SITL, na realu nie sprawdzone [29.12.2026]

Removed:
- `IFO_TILT_HOVER`, `IFO_CA_LIN_TAU`, `IFO_EDF_GAIN`, `IFO_TILT_GAIN`, `IFO_TILT_THR_W`, `IFO_EDF_SLEW` (zastąpiony stockowym `CA_R2..5_SLEW`), `IFO_CA_PAIR` (odsaturowanie par zawsze włączone), `IFO_BST_ROTOR` (booster wykrywany z geometrii), `IFO_DEVEL` (tryb deweloperski), `IFO_TKO_SPEED` (nieczytany); punkt linearyzacji, re-solve serw, skalowanie kolumn serw ciągiem EDF [02.12.2026]
- `IFO_STB_VD_P`, `IFO_STB_VD_TAU` – tłumienie prędkości z akcelerometru w Stabilized (także fallback Alt/Pos bez estymaty prędkości) [19.12.2026]

Fixed:
- Trzymanie kursu w trybach ręcznych nigdy nie włączało się na realu: środek drążka yaw po kalibracji RC to 1.425e-07 (zaokrąglenie), a warunek wymagał < `FLT_EPSILON`; dodana martwa strefa 0.1 jak na roll/pitch. SITL tego nie pokazywał, bo wysyła dokładne 0 [29.12.2026]
- Serwa wychylały się za mało (logi realu 02.12: żądany moment 1.7–2×, serwa 1–9°): wychylenie było dzielone przez ciąg EDF-a, a min-norm oddawał moment serwu mocniejszego EDF-a (10 : 1) [02.12.2026]
- Booster: wyciek yaw → Fz (średnia przyciętych komend coax ×g dawała ~2 g wznoszenia przy pełnym yaw); para coax odsaturowana z zachowaniem średniej [11.11.2026]


## Dokumentacja

### GIT Workflow

Struktura projektu przedstawia się w następujący sposób:
1. Główną gałęzią do rozwijania aktualnej, działającej wersji kodu jest `ifodrone`.
2. Chcąc dodać nową funkcjonalność wychodzimy z nowym branchem z linii `ifodrone`.
3. Gdy uznamy, że funkcja jest gotowa to pytamy szanownego kolegi czy jest okej i czy akceptuje.
4. Po Approvalu mergujemy zmiany do gałęzi `ifodrone` (po drodze rozwiazując konfliky jeśli takie nastąpią).
5. Jest porządek i sigma.

### Zmiany w submodułach (to do Ciebie Mikololus szczególnie)

W PX4 pracujemy często z submodułami, to znaczy zagnieżdżonymi repozytoriami. Przykładem jest repozytorium `gazebo`, którym dodaje się swoje modele do symulacji. Stąd należało dodać i również forka dla tego repozytorium, żeby móc dodawać zmiany. Poniżej znajduje się instrukcja, jak poprawnie pracować z submodułem `Tools/simulation/gz`, wprowadzać zmiany, commitować je i wysyłać do własnego forka.

#### Aktualizacja submodułów na początku pracy
Po pobraniu lub przełączeniu się na gałąź w głównym repozytorium PX4 zawsze wykonuj:
```
git submodule update
```
To powinno zaktualizować zmiany (jeśli robiłbym coś w innych submodułach).

### Przejście do submodułu
Wejdź do katalogu `Tools/simulation/gz` i sprawdź na jakim jesteś commicie i czy nie jesteś w detached HEAD:
```
git status
```
Koniecznie przełącz się na swój branch - stworzyłem `ifo-model`.
```
git checkout ifo-model
```
Jeżeli gałąź nie istnieje lokalnie, ale jest w Twoim forku, pobierz ją:
```
git fetch ifo-fork
```
^ TO POWINNO WYSTARCZYĆ, KOMENDĄ PONIŻEJ ROBISZ NOWY BRANCH CO NIE POWINNO MIEĆ RACZEJ MIEJSCA PRZY POPRAWNIE ZPULLOWANYM SUBMODULE I ZROBIEBNIU UPDATE'A
```
git checkout -b ifo-model ifo-fork/ifo-model
```

#### Wprowadzanie zmian w submodule
Zmieniasz pliki jak zwykle — np. dodajesz modele. Następnie dodajesz i commitujesz.

#### Wypchnięcie zmian do forka submodułu
Wysyłasz swoją gałąź do forka:
```
git push ifo-fork ifo-model
```

### Powrót do PX4 repo i sprawdzenie zmian
Wróć do głównego repo i sprawdź status. Powinieneś widzieć:
```
modified: Tools/simulation/gz (new commit)
```
Dodaj swoją aktualizacje:
```
git add Tools/simulation/gz
```
i zatwierdź ją:
```
git commit -m "Dodano kolejną cześć modelu IFO"
```
Wypchnij zmiany w głównym repo PX4:
```
git push origin ifo-model
```

Można przejsć do testowania modelu w SITL.

### Podłączenie kontrolera lotu (USB) do WSL — usbipd

```
usbipd list
```

```
usbipd bind --busid 2-3
```

```
usbipd attach --wsl --busid 2-3 --auto-attach
```
