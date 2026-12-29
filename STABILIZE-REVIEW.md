# IFODRONE – przegląd trybu Stabilized (29.12.2026)

Plik do wczytania w nowej sesji. Cel: **dziś stabilny lot tylko w Stabilized, na głównych silnikach (`IFO_COAX_EN 1`)**.

Kod: gałąź `feature/servo-att-mapping`, commit `2f05a57935`, bez zmian w `src/` i w airframe'ach.
Ten firmware **jeszcze nie leciał** – ostatnie loty (19.12, `LOGS/19-12`, logi 25–43) były na `f18566e2bc`.

## Aktualizacja 29.12, 15:30 – poprawki yaw (niezacommitowane)

- **Trzymanie kursu nigdy nie działało na realu:** środek drążka yaw to 1.425e-07, a kod wymagał < 1.19e-07. Dodana martwa strefa 0.1.
  Dowód: 56 logów 02–19.12, w 51 z nich setpoint kursu jechał za dronem (< 1° różnicy). SITL tego nie pokazywał, bo wysyłał dokładne 0.
- Nastawy yaw 1.0 / 0.4 / 0.1, coax CT 0.15 / KM ±1.6, pełny drążek yaw = 0.5 rad/s. Airframe 4072 poprawiony, także mapowanie S3–S6 (pkt 5).
- SITL (`cases_yaw`, drążek 0.001, stały moment 0.1–0.2 Nm, coax 0.5× / 1× / 2×): odchyłka kursu ≤ 8°, po ustaleniu ≤ 5°.
- Lista `param set` i TODO niżej są już zaktualizowane; wnioski w pkt 1–8 opisują stan **sprzed** poprawek.

## TODO

### A. Na stole, przed lotem (kolejność ma znaczenie)
- [ ] **Kopia parametrów** z płyty: QGC → Parameters → Tools → Save to file. Nie robić resetu (pkt 5).
- [ ] **Flash** `build/matek_h743-slim_default/matek_h743-slim_default.px4` (przebudowany 29.12 15:27: `2f05a57935` + poprawki yaw).
- [ ] **Wkleić listę `param set`** (niżej), `param save`, `reboot`. Po restarcie sprawdzić `param show IFO_*`, `param show MC_*RATE*`, `param show CA_ROTOR0*`.
- [ ] `param show PWM_MAIN_FUNC*`: S3–S6 mają być **105 / 103 / 104 / 106**. Jeśli są inne – stop, nie lecieć.
- [ ] **Kill switch:** `RC_MAP_KILL_SW` = wolny kanał (zajęte: 1–4 drążki, 5 arm, 7 tryb). Sprawdzić, że faktycznie zatrzymuje silniki.
- [ ] Przełącznik trybu w każdej pozycji pokazuje **Stabilized**.
- [ ] **Śmigła główne zdjęte:** test silników w QGC na małym gazie. 1/2 = coax góra/dół, 3 = przód, 4 = prawo, 5 = tył, 6 = lewo, 7 = booster.
- [ ] Nadal bez śmigieł: uzbroić i przechylić drona ręką. Serwa mają przeciwdziałać i **wracać do środka** po wyrównaniu.
- [ ] Nadal bez śmigieł, uzbrojony, gaz lekko w górę (~1/4 drążka, żeby „landed” zniknęło): obrócić drona ręką w poziomie o ~20°. Jeden silnik coax ma ruszyć
  i kręcić się, dopóki dron nie wróci na kurs; obrót w drugą stronę = drugi silnik.
- [ ] Zmierzyć, czy boczne EDF-y i ich zasilanie nie grzeją się po ~1 min na trymie 0.6 (~1610 µs).
- [ ] Bateria pełna, sprawdzona miernikiem – odczyt w PX4 jest martwy i nie ostrzeże.

### B. Pierwszy lot, na uwięzi
- [ ] Założyć śmigła główne, sprawdzić kierunek i dokręcenie. Równe podłoże.
- [ ] Uzbroić i startować w ciągu 10 s (potem dron sam się rozbroi, pkt 2). Gaz płynnie do środka.
- [ ] **Zawis 20–30 s, roll/pitch/yaw w środku.** Kołysanie rośnie albo przechył > 15° ⇒ kill switch.
- [ ] Wylądować, sprawdzić temperatury i napięcie, dopiero potem drugi start.
- [ ] Mały ruch roll i pitch, puścić drążek: ma wrócić do poziomu bez dobijania.
- [ ] Na końcu **delikatnie yaw** i patrzeć na wysokość.

### C. Co zmienić, gdy coś jest nie tak (tylko na ziemi, jedna rzecz naraz)
| Objaw | Zmiana |
|---|---|
| szybkie drgania | `IFO_EDF_TRIM` 0.6 → 0.5 |
| powolne kołysanie, ucieka na bok | `IFO_EDF_TRIM` w górę (0.7), nie RATE_P |
| opada przy yaw | `CA_ROTOR0/1_CT` 0.10, `KM` ±2.4 |
| wznosi się przy yaw | `CA_ROTOR0/1_CT` 0.24, `KM` ±1.0 |
| kurs kołysze się | `MC_YAW_P` 1.0 → 0.5 |
| nie odrywa się na pełnym gazie | brak zapasu ciągu: zdjąć masę; nie da się tego nastroić |

### D. Po locie
- [ ] Zgrać log `.ulg` do `LOGS/` i porównać z tabelami w pkt 1–3.
- [x] Airframe 4072: `PWM_MAIN_FUNC3..6` jak na płycie i wartości z listy (29.12). Po locie poprawić to, co się nie sprawdziło.
- [ ] Zmierzyć ciąg coax, boostera i bocznego EDF-a na wadze, wpisać prawdziwe `CA_ROTOR*_CT`.
- [ ] Naprawić pomiar baterii, ustawić `COM_LOW_BAT_ACT`.
- [ ] Ustalić `NAV_RCL_ACT` **przed pierwszym lotem bez uwięzi** (teraz Return, bez GPS).
- [ ] Zacommitować `STABILIZE-REVIEW.md` i `Tools/ifodrone/sitl_stabilized/` (gotowe do commitowania).

## Decyzje i fakty od użytkownika

- Yaw różnicą boostera (podział na S7/S8) – **nie robimy**, zmiana wycofana.
- Lata tylko w Stabilized.
- Serwa i EDF-y obracają się na realu **poprawnie** (przeciwdziałają przechyłowi). Nie wracać do tematu znaku serw;
  z logów i tak nie da się go wyznaczyć (próbowane, grupa kontrolna daje to samo).
- 19.12 latał bez śmigieł głównych (`IFO_COAX_EN` 0).

## Wnioski, od najważniejszego

### 1. Yaw z coax zrzuca drona (dotyczy dzisiejszej konfiguracji)
Alokator odejmuje od boostera ciąg pracującego coax: `Δbooster = CT_coax/CT_booster · u`. Na realu 0.6/0.5 = **1.2**,
w SITL 0.616/1.5 = 0.41 (plus model krzywej ciągu), dlatego SITL z własnymi parametrami tego nie pokazywał.
- SITL z parametrami realu, siła pionowa rzeczywista minus żądana podczas yaw (coax ~0.5, pomiar niezależny od pilota):

| `CA_ROTOR0/1_CT` / `KM` | brak ciągu przy yaw |
|---|---|
| **0.6 / 0.4 (teraz)** | **−4.6 m/s²** (prawie pół ciężaru drona; booster schodzi do ~0) |
| 0.24 / 1.0 | −1.1 m/s²; gdy coax jest 2× mocniejszy: +1.5 m/s² |
| 0.15 / 1.6 | −0.1 m/s² |

- Real, log 6 z 02.12: coax 0.30 zdjął z boostera ~0.36.
- **Poprawka:** `CA_ROTOR0/1_CT` 0.24, `CA_ROTOR0/1_KM` ±1.0. KM·CT = 0.24 bez zmian, więc wzmocnienie yaw zostaje.
  To kompromis, bo ciąg coax realu jest nieznany. Gdy dron nadal opada przy yaw: 0.15 / ±1.6 (KM > 1 jest poza
  zakresem w QGC, ustawić przez `param set`). **Yaw ruszać delikatnie** – poprawka zmniejsza opadanie, nie usuwa go na pewno.
- 0.24 wynika ze stosunku ciągów w modelu gz (37.6 N / 93 N), **nie z pomiaru na realu**.
- Znak yaw na realu poprawny (log 6, 8, 9 z 02.12: S1 daje +, S2 daje −).

### 2. Integrator nabija się na ziemi ⇒ szarpnięcie przy starcie
`IFO_THR_MIN` 0.12 > `MPC_MANTHR_MIN` 0.08 + 0.01, więc w Stabilized `landed` = 0 od uzbrojenia. W SITL 0.09 ≤ 0.09
i problem nie występuje. Na realu integrator dochodził do 0.4–0.75 (limit 0.8).
- SITL, podłoże 2.5°, 8 s na ziemi: przechył przy starcie **12.2°**, po poprawce **3.4°**
  (trym 0.4), a z docelowym zestawem z pkt 3 **1.1°**.
- **Poprawka:** `MPC_MANTHR_MIN` 0.13. Skutek uboczny: zaczyna działać auto-rozbrojenie po 10 s bez startu
  (`COM_DISARM_PRFLT`) i 2 s po lądowaniu (`COM_DISARM_LAND`).

### 3. Nastawy i trym z płyty są złe
Płyta: ATT_P 4, RATE_P 0.8 (× K 1.635 roll / 1.12 pitch), I 0.2, trym EDF 0.2.
Trzy modele: słaby (EDF boczne 6 N, J 0.6, CG 10/6 mm), realny (12 N, J 0.45), mocny (20 N, J 0.3).

| Zestaw ATT_P / RATE_P / I / trym | słaby | mocny |
|---|---|---|
| płyta 19.12 | **wywrotka**, serwa nasycone 73 % | – |
| airframe 2.5/0.7/0.4/0.4 | start 16°, kołysanie 4.8° | – |
| airframe bez doładowania par (`IFO_EDF_CM_MAX` 0.3) | **wywrotka** | – |
| 2.5/1.0/0.2/0.4 | start 12°, szarpnięcie 9° | 6°, gaśnie w 0.5 s |
| **2.5/0.7/0.2/0.6** | start 7.4°, szarpnięcie 7° | **1.4°, 4°, gaśnie w 0.3 s** |
| 2.5/1.0/0.2/0.6 | start 5.1°, szarpnięcie 7° | drgania ~6° nie gasną |
| 2.5/1.2/0.2/0.5 | start 6.3°, szarpnięcie 7° | drgania do 9°, serwa nasycone 39 % |

**Wybór: 2.5 / 0.7 / 0.2, trym 0.6** – jedyny dobry na obu krańcach. Na modelu realnym: start 1.7°, zawis ±0.4°,
szarpnięcie 3° gaśnie w 0.4 s. Autorytet podnosić trymem, nie RATE_P.

### 4. Rozbrojenie odrzucone podczas wywrotki (log 35)
Przełącznik trybów wyszedł ze Stabilized (nav 15 → 1 → 4 → 2) w 6.1 s, a w 7.0 s i 8.4 s rozbrojenie zostało odrzucone
(„not landed”) przy przechyle ~80–105°. W Stabilized przełącznik rozbraja zawsze, w innych trybach nie.
- **Poprawka:** wszystkie `COM_FLTMODE1..6` = 8 (Stabilized).
- `RC_MAP_KILL_SW` = 0, czyli nie ma wyłącznika awaryjnego. Przypisać wolny kanał.

### 5. Airframe 4072 ma nieaktualne mapowanie bocznych EDF-ów
| | S3 | S4 | S5 | S6 |
|---|---|---|---|---|
| płyta (od 19.12) | 105 | 103 | 104 | 106 |
| airframe w repo | 106 | 104 | 105 | 103 |

To obrót o 90°. Logi 19.12 pasują do mapowania **z płyty** (r² 0.29 wobec 0.02). Serwa S9–S12 zgodne.
**Nie resetować parametrów** przed lotem – reset zamieniłby pary EDF. Docelowo poprawić airframe (niezrobione).

### 6. Zapas ciągu i bateria
- Zawis ≈ 90 % boostera, zapas ~10 %. W logu 43 przy 100 % dron się nie oderwał. Dziś dochodzą śmigła główne.
- Bateria w logach stoi na 24.5 V i 100 % niezależnie od obciążenia, `COM_LOW_BAT_ACT` 0 ⇒ **ostrzeżenia o rozładowaniu nie będzie**.
- Trym 0.6 to ~1610 µs na czterech bocznych EDF-ach cały czas; 16.12 boczne EDF-y padły w trakcie testów. Sprawdzić grzanie i zasilanie.

### 7. Gaz w Stabilized jest niesymetryczny
Dolna połowa drążka = Fz 0.12 → 0.45, górna = 0.45 → 0.50, czyli poniżej środka gaz jest ~6.6× czulszy. Symulowany pilot
wpadał przez to w kołysanie wysokości ±1 m. **Trzymać gaz tuż nad środkiem i cofać go małymi ruchami.**

### 8. Kod – drobniejsze (niepoprawione, nie blokują lotu)
- `ifo_att_control`, tryb zapasowy (brak setpointu > 200 ms): gaz w złych jednostkach, pół drążka = pełny booster.
- Utrata RC: `NAV_RCL_ACT` 2 (Return) po 0.5 s, bez GPS zadziała inaczej niż zakłada pilot. Ustalić przed lotem bez uwięzi.
- `MC_PITCHRATE_D` 0.008 na płycie (roll 0.0008) – wygląda na literówkę.

## Parametry do ustawienia na płycie

```
param set IFO_COAX_EN 1
param set CA_ROTOR0_CT 0.15
param set CA_ROTOR1_CT 0.15
param set CA_ROTOR0_KM 1.6
param set CA_ROTOR1_KM -1.6
param set MC_YAW_P 1.0
param set MC_YAWRATE_P 0.4
param set MC_YAWRATE_I 0.1
param set MPC_MANTHR_MIN 0.13
param set IFO_EDF_TRIM 0.6
param set IFO_EDF_MIN 0.2
param set IFO_EDF_CM_TH 0.8
param set IFO_EDF_CM_MAX 0.8
param set MC_ROLL_P 2.5
param set MC_PITCH_P 2.5
param set MC_ROLLRATE_P 0.7
param set MC_PITCHRATE_P 0.7
param set MC_ROLLRATE_I 0.2
param set MC_PITCHRATE_I 0.2
param set MC_ROLLRATE_D 0.0003
param set MC_PITCHRATE_D 0.0003
param set MC_ROLLRATE_K 1.0
param set MC_PITCHRATE_K 1.0
param set IFO_THR_HOVER 0.45
param set MPC_THR_HOVER 0.45
param set PWM_MAIN_MIN7 1200
param set COM_FLTMODE1 8
param set COM_FLTMODE2 8
param set COM_FLTMODE3 8
param set COM_FLTMODE4 8
param set COM_FLTMODE5 8
param set COM_FLTMODE6 8
param save
reboot
```
`IFO_EDF_CM_*` istnieją dopiero w nowym firmware, więc najpierw flash, potem parametry.
Nie ruszać `PWM_MAIN_FUNC3..6` ani `SENS_BOARD_ROT` (2).

## Ograniczenia symulacji

Masa, bezwładność, ciąg bocznych EDF-ów i coax realu są **niezmierzone**; modele to widełki, nie identyfikacja. Osie EDF w SITL
są na zewnątrz (na realu do środka), brak wiatru od ziemi, drgań i uwięzi. Wyniki służą do porównań zestawów, nie jako gwarancja lotu.

## Stanowisko SITL

`Tools/ifodrone/sitl_stabilized/` (niezacommitowane). Wymaga `make px4_sitl_default`. Uruchomienie:
`python3 batch.py cases_c 6` (moduł z listą `CASES`, liczba równoległych instancji; ~1 min). Wyniki w `/tmp/ifo_sitl` (`IFO_SITL_OUT`).
`common.py`: `AIR` (4072), `BOARD` (płyta 19.12), `REAL`/`HARD`/`STRONG` (modele), `SETS` (zestawy nastaw).
`fz.py <przypadek>`: brak ciągu przy yaw. Kopia w repo ma zmienione ścieżki i była tylko skompilowana, nie uruchomiona.
Wartości „dz” z `ev.py` nie są wiarygodne (kołysanie symulowanego pilota); używać `fz.py`.
Przerwane na prośbę użytkownika: porównanie CT 0.6/0.24 z zestawem docelowym przy coax ×0.5 i ×2.
Pułapka: `PX4_PARAM_X` równe defaultowi firmware'u jest nadpisywane przez airframe, stąd dodawane epsilony.
