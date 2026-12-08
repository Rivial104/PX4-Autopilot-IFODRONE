# Plan v3: serwa wprost z orientacji, uproszczony mikser IFODRONE

Status (02.12.2026): **Etapy 1, 2, 3 i 5 zrobione (bez commitu), Etapy 0 i 4 czekają na sprzęt.** Decyzje D1–D3
przyjęte zgodnie z rekomendacją. Wyniki i odstępstwa od planu: §0.
Poprzedni plan (booster) jest w historii: `git show 4e0ee42312:plan.md`.

## 0. Realizacja (02.12.2026)

**Odstępstwa od planu (wynikły z SITL):**

1. **`ifo_pos_control`: obrót NED → body samym kursem (układ poziomy), nie pełną orientacją** (zmiana Etapu 2.2).
   Z pełną orientacją boczne EDF-y natychmiast kasują poziomą składową boostera T·sin(przechył). Siła boczna
   w fazie z przechyłem wraca przez ramię EDF-a jako moment roll/pitch (gz: ~4.7 rad/s² na rad przechyłu,
   sztywność bez tłumienia, opóźniona rozpędem EDF-ów) ⇒ oscylacja 0.35 Hz ⇒ przewrotka (pokazane w SITL:
   z `IFO_THR_XY_MAX` 0.005 te same wzmocnienia dają przechył ≤ 0.4°). Na realu ten sam tor zapinał EDF na 1.0
   (logi 86, 31). Przechył koryguje pętla orientacji, a resztkowy dryf łapie pętla prędkości.
2. **Wzmocnienia: SITL ATT_P 2.5 / RATE_P 0.7 / I 0.4** zamiast startowych 4 / 0.5. Pętla ma b ≈ 7.4 rad/s² na
   jednostkę (trym 0.2, ±60°) i opóźnienie serw ~0.15 s, więc tłumienie wymaga ATT_P ≲ b·RATE_P/2.5.
   4 / 0.5 oscyluje i się przewraca. 2 / 0.6 przewraca się przy starcie z przesuniętym CG (integrator jest
   zerowany na ziemi). Real dostaje te same 2.5 / 0.7 / 0.4.
   Niższe ATT_P nie jest bezpieczniejsze: 2.0 z przesuniętym CG kołysze roll z 0.5 Hz do 8° (integrator dominuje).
3. **`IFO_BST_ROTOR` też usunięty:** booster jest wykrywany z geometrii (pierwszy rotor ≥ 2 bez tiltu). Zostaje
   5 parametrów `IFO_*`, nie 6.
4. **`ControlAllocator.cpp` od razu w Etapie 1:** skala ciągu = 1 jest jawna (`setMetricAllocation(true)` dla
   IFODRONE, mechanizm upstreamu). Przebudowa macierzy co cykl i jej komentarz zniknęły.
   `ActuatorEffectivenessRotors` i pseudo-inwersja są przywrócone do treści upstreamu;
   `hingeAxisForBase` przeniesione do `ActuatorEffectivenessIfodrone`.

**Wyniki:**

- gtesty: IFODRONE 17/17, Rotors 3/3, pseudo-inwersja 2/2, `IfodroneControlMath` 16/16.
- SITL (gz, wartości z airframe'u; start, zawis, reposition 5 m, obrót 90°, 4 m, lądowanie):
  - przechył maks. 1.5° / 4.0°, p95 0.4° / 2.1° (4° tylko przy przyspieszaniu w reposition), start ≤ 0.1°;
  - serwa w parach idealnie symetryczne, żaden boczny EDF na 1.0, nieprzydzielony moment 0;
  - z przesuniętym CG (x 1.5 cm, y 1 cm): przechył ≤ 3.1°, start ≤ 5°, serwa do 53° trzymane przez integrator;
  - zapas wzmocnienia ~1.5× (RATE_P 1.0 jeszcze leci, ale kołysze do 8°).
- Do zrobienia na sprzęcie: Etap 0 (**najpierw sprawdzić, od jakiego PWM ruszają boczne EDF-y**. Booster rusza
  od ~1310 µs; jeśli boczne tak samo, trym 0.1–0.2 przy `PWM_MAIN_MIN3..6` 1020 = EDF stoi = zero autorytetu
  serw), Etap 4 (`param set` z `IFODRONE-params.md`, stół, uwięź).

Założenia (bez zmian):

1. coax – tylko yaw;
2. boczne EDF-y – XY (pozycja) i jednocześnie źródło autorytetu roll/pitch dla serw;
3. booster – Fz.

**Zmiana:** roll/pitch idą na serwa **wprost**. Przelicznik jest stały, pary serw pracują symetrycznie i nie ma
pseudo-inwersji sprzężonej z ciągiem EDF.

---

## 1. Dlaczego serwa wychylają się za mało (logi realu 02.12)

Próbki z |roll| + |pitch| > 10°. Serwo ±1 = ±60°, moment 1.0 = „pełny autorytet przy trymie”.

| log | MC_ROLL_P / MC_ROLLRATE_P | przechył p95 | żądany moment roll p95 | serwo prawe / lewe (p95) | EDF prawy / lewy (średnio) |
|---|---|---|---|---|---|
| 31 (19:14) | 4 / 0.5 | 34° | **1.69** | 0.127 / 0.013 (7.6° / 0.8°) | 0.99 / 0.10 |
| 34 (19:20) | 4 / 0.5 | 51° | **2.02** | 0.144 / 0.104 (8.6° / 6.2°) | 0.43 / 0.36 |
| 11 (18:27) | 4 / 0.2 | 13° | 0.34 | 0.106 / 0.092 (6.4° / 5.5°) | 0.34 / 0.24 |

Regulator żądał 1.7–2× pełnego momentu, a serwa stały na 1–9°. Problem nie leży w regulatorze, tylko za nim:

1. **Kolumny serw są skalowane ciągiem EDF.** Wychylenie = moment / ciąg EDF (model liniowy). EDF na 0.99 przy
   trymie 0.1 to dla modelu „10× autorytetu”, więc serwo dostaje 10× mniejsze wychylenie. Rozwiązanie min-norm
   oddaje prawie cały moment serwu mocniejszego EDF-a, a serwo słabszego stoi (log 31: 10 : 1). Alokator raportuje
   moment jako zrealizowany, więc integrator nie ma czego dokręcać.
2. **Model liniowy prawdopodobnie zawyża ciąg przy małej komendzie.** Jeśli boczne EDF-y mają krzywą podobną do
   boostera (F ∝ u^1.66), to przy 0.2 dają ~7% ciągu maksymalnego, a model zakłada 20%. Autorytet przy trymie byłby
   wtedy przeszacowany ~3× (do sprawdzenia na wadze, Etap 0).
3. **Przechył zapina EDF.** `ifo_pos_control` obraca wektor ciągu NED do body pełną orientacją. Przy 34° składowa
   boczna boostera wynosi ~0.56·T, a `IFO_THR_XY_MAX` 0.2 to 2.5× pojemności pary (0.1·(1 − 0.2) = 0.08). Skutek:
   prawy EDF na 1.0 przez cały przechył (logi 86 i 31). To uruchamia punkt 1, a siła tego EDF-a na ramieniu PZ
   (0.045 m) dokłada jeszcze moment roll.
4. *(pobocznie)* Przy niskich wzmocnieniach (log 11, RP 0.2) cały łańcuch P·RP jest mały: 10° błędu daje ~2–4°
   serwa. Limit integratora 0.5 ogranicza ustalone wychylenie do ~15° przy trymie.

## 2. Odpowiedzi na pytania

### Czy serwa „wprost z orientacji” da się pogodzić z regulacją pozycji XY?

Tak. Dla pary przód–tył, gdy oba serwa wychylają się o δ (symetrycznie w sensie momentu):

```
τ_pitch ≈ r · sin δ · (F_przód + F_tył)      ← suma ciągów pary (tryb wspólny)
F_x     =   (F_tył − F_przód) · cos δ        ← różnica ciągów (EDF-y realu pchają do środka)
ΔF_z    = ± (F_przód − F_tył) · sin δ        ← pasożytnicze, małe, kompensuje booster
```

Moment zależy od **sumy** ciągów pary, a siła XY od **różnicy**. Pozycja steruje różnicą, orientacja kątem serw,
więc w pierwszym przybliżeniu kanały są rozprzęgnięte. Body jest zawsze poziome (q_d = sam kurs), więc pozycja
nie musi pochylać drona, inaczej niż w zwykłym multikopterze.

Warunki:

- oba EDF-y pary muszą pracować nad podłogą (`IFO_EDF_MIN`), bo serwo EDF-a na zerze nic nie daje;
- żądanie XY nie może przekraczać pojemności pary (`IFO_THR_XY_MAX` ≤ CT·(1 − EDF_MIN)), inaczej wraca punkt 1.3;
- przy dużym δ siła XY maleje (cos 30° = 0.87, cos 60° = 0.5). Orientacja ma przez to naturalny priorytet, a resztę
  dokręca pętla prędkości.

### Czy serwa mogą działać symetrycznie?

Tak, i to jest zalecane: pitch → przód + tył o ten sam kąt, roll → prawo + lewo. Moment = r·sinδ·(F₁ + F₂), więc
mapowanie działa też przy nierównych ciągach (żądanie XY), a nawet wtedy, gdy jeden EDF jest przy podłodze.
Nie zależy od modelu ciągu EDF; dziś zależy, a model jest zły (pkt 1.2). Kierunek wychylenia jest liczony z
geometrii (`hingeAxisForBase`), bez ręcznej tabeli znaków.

### Czy to nadal jest „wprost z orientacji”?

Tak. Kaskada P (attitude) → P (rate) to dokładnie PD na orientacji:

```
δ = RP · (P · e − ω) + I     ⇔     δ = Kp · e − Kd · ω     (wariant z 21.05: KP_ATT 1.8, KD_ATT 0.1)
```

`mc_rate_control` zostaje, bo daje D z żyroskopu, integrator z anti-windup (flagi saturacji z alokatora) i
strojenie w QGC. Zmienia się tylko to, co jest za nim: **moment 1.0 ⇔ pełny kąt `CA_SV_TL*_MAXA` na obu serwach
pary**, zawsze, niezależnie od ciągu EDF.

Przy dzisiejszych P 4 / RP 0.5: 10° błędu ⇒ 60°·0.5·4·0.1745 ≈ **21° serwa**. Dziś w tej sytuacji jest 1–9°.

## 3. Architektura docelowa

```
ifo_pos_control ── thrust_body (Fx, Fy, Fz), kurs ──▶ ifo_att_control ── rate sp ──▶ mc_rate_control
                                                                                         │ torque (R, P, Y) + thrust
                                                                                         ▼
                  control_allocator / ActuatorEffectivenessIfodrone — stała macierz blokowo-diagonalna
   roll, pitch ──▶ serwa: pary symetrycznie, τ = ±1 ⇔ ±MAXA (bez skalowania ciągiem EDF)
   Fx, Fy      ──▶ boczne EDF-y: różnica w parze wokół IFO_EDF_TRIM, podłoga IFO_EDF_MIN
   Fz          ──▶ booster (+ kompensacja Fz coax, model ciągu TMF) – bez zmian
   yaw         ──▶ coax: jeden silnik naraz – bez zmian
```

- **Macierz B jest stała i blokowo-diagonalna.** Wiersze roll/pitch mają tylko serwa (±0.5), Fx/Fy tylko boczne
  EDF-y, Fz booster, yaw coax. Pseudo-inwersja rozpada się na 4 niezależne kanały, czyli działa jak mikser
  bezpośredni.
- **Framework ControlAllocator zostaje** dla przycinania, slew, flag saturacji (anti-windup w `mc_rate_control`),
  statusu dla estymatora zawisu i `actuator_test`.
- **Osie EDF w macierzy są stałe (poziome).** Wpływ tiltu na XY (cos δ) i sprzężenie przez PZ są świadomie
  niemodelowane: traktujemy je jako zakłócenie, które łapią pętla prędkości i integrator roll/pitch.

## 4. Co znika, co zostaje

Usuwane z `ActuatorEffectivenessIfodrone` i `module.yaml`:

| Element | Dlaczego niepotrzebny |
|---|---|
| punkt linearyzacji `_lin_point`, `IFO_CA_LIN_TAU`, `updateAxisFromTiltSetpoints` | macierz jest stała, więc nie ma pętli algebraicznej |
| normalizacja `torque_ref`, `EDF_TRIM_REF_MIN` | wpisy serw są stałe (0.5 > próg słabych wierszy 0.05) |
| skalowanie kolumn ciągiem EDF, `servoThrust`, `IFO_TILT_THR_W` | to jest sedno zmiany |
| `redistributeServoTorque` (solver active-set, ~120 linii) | serwa są liczone wprost |
| `IFO_EDF_SLEW`, `limitEdfSlew` | zastępuje je stockowe `CA_R2..5_SLEW`; po slew nie ma już przeliczania serw |
| `IFO_CA_PAIR` | odsaturowanie par jest zawsze włączone |
| `IFO_EDF_GAIN`, `IFO_TILT_GAIN` | awaryjne gałki po alokacji, i tak ustawione na 1.0 |
| `IFO_TILT_HOVER`, `tiltTrim` | 0 w obu airframe'ach; wartość ≠ 0 łamie liniowość mapowania |
| `IFO_DEVEL`, `desaturateCoaxIdleBooster`, ścieżka bez boostera | decyzja D2 |

Zostają: `IFO_EDF_TRIM`, `IFO_EDF_MIN`, `IFO_BST_ROTOR`, `IFO_BST_TMF`, `IFO_CX_TMF`, `IFO_COAX_EN`,
`desaturateEdfPairs`, `allocateBoosterAndYawCoax`, `getUnallocatedControl`, `hingeAxisForBase`.

W alokatorze z 14 parametrów `IFO_*` zostaje 6; plik `.cpp` szacunkowo 770 → ~300 linii.

## 5. Etapy

Każdy etap kończy się stanem „gotowe do commitowania”, bez commitu.

### Etap 0: pomiary na realu (bez kodu, równolegle z Etapem 1)

1. Ciąg bocznego EDF-a na wadze przy 0.1 / 0.2 / 0.3 / 0.5 / 0.7 / 1.0: krzywa i realny ciąg przy trymie.
2. Środek ciężkości względem osi serw (wyważenie na ostrzu w osi X i Y): moment zakłócający `m·g·Δcg`.
3. Czy oś ciągu bocznych EDF-ów jest nad, czy pod CoM (znak PZ, otwarty problem z `IFODRONE-params.md`).
4. Budżet autorytetu: `τ_max = 2·r·F(trim)·sin(użyteczny kąt)` ≥ 2× zakłócenie. Na tej podstawie wybór
   `IFO_EDF_TRIM`. Reguła: `IFO_EDF_TRIM − IFO_EDF_MIN` ≥ połowa typowej różnicy XY. Wtedy suma ciągów pary,
   czyli wzmocnienie pętli roll/pitch, nie zmienia się przy manewrach XY.

### Etap 1: alokator (C++)

1. `getEffectivenessMatrix`: stała macierz z §3. Znak serwa z `hingeAxisForBase` × pozycja, moduł 0.5
   (2 serwa na oś, więc τ = 1 daje komendę 1 na obu).
2. `updateSetpoint`: `desaturateEdfPairs` (zawsze), potem `allocateBoosterAndYawCoax` (bez zmian). Nic więcej.
3. Usunięcia z §4; czyszczenie `module.yaml`, nagłówka i komentarzy.
4. `ControlAllocator.cpp`: przebudowa macierzy co cykl na razie zostaje, bo utrzymuje skalę ciągu = 1, od której
   zależą jednostki Fz. Przejście na zwykłą aktualizację z jawnie wymuszoną skalą 1 to osobny mały krok po SITL.
5. gtesty:
   - usunąć ~9 testów usuniętych mechanizmów (re-solve serw, `THR_W`, slew, tryb dev);
   - dodać: wychylenie niezależne od ciągu EDF; pary symetryczne; τ = 1 daje pełny kąt; Fx/Fy nie ruszają serw,
     a roll/pitch nie ruszają EDF-ów;
   - `InwardEdfAxesFlipForceKeepServoColumns` zostaje (znak przy osiach do środka).
6. Build `px4_sitl_default` i `matek_h743-slim_default`.

### Etap 2: ifo_pos_control i parametry

1. `IFO_THR_XY_MAX` ≤ 0.8 · CT_side · (1 − EDF_MIN): real 0.2 → **0.064**, SITL według wybranego trymu.
2. Pełna orientacja w obrocie NED → body zostaje. Z limitem z pkt 1 przestaje zapinać EDF-y.
3. `MC_*` w nowych jednostkach: δ[°] ≈ MAXA · RP · (P·e − ω). Start:
   - P 4, RP 0.5, I 0.2, D według SITL;
   - `MC_RR_INT_LIM` / `MC_PR_INT_LIM` 0.8, żeby integrator mógł wychylić serwa do trymu na offset CG;
   - `MC_ROLLRATE_K` / `MC_PITCHRATE_K` 1.
4. Airframe'y 4072 i 49000: usunąć wycofane parametry, dodać `CA_R2..5_SLEW` 0.5 (dawne `IFO_EDF_SLEW`).

### Etap 3: SITL

1. **Najpierw model serw** (submoduł): linki `motor_2..5` ixx 0.0167 → 0.001, tarcie jointów 1.0 → 0.25.
   Z tym zestawem test z 10.11 przechodził. Bez tej poprawki strojenie `MC_*` nie ma sensu.
2. SITL na trymie realu (`IFO_EDF_TRIM` 0.2, nie 0.7) i z zakresem serw realu (±60°).
3. Scenariusze:
   - zawis;
   - skok roll/pitch z drążka (Stabilize);
   - offset CG (masa punktowa w SDF): ustalone wychylenie serw ≈ przewidziane z budżetu;
   - reposition i misja (XY przy wychylonych serwach);
   - pełny drążek yaw;
   - takeoff i lądowanie.
4. Kryteria:
   - |roll/pitch| < 3° w zawisie;
   - serwa w parze symetryczne (różnica < 5%);
   - żaden boczny EDF nie stoi na 1.0 dłużej niż 0.5 s;
   - `unallocated_torque` ≈ 0 poza manewrami.

### Etap 4: real (4072)

1. `param set` + `param save` (nie `set-default`), weryfikacja z logu.
2. Stół, dron trzymany w ręce: przechylenie ⇒ serwa korygują symetrycznie, ~2° serwa na 1° błędu przy P 4 / RP 0.5.
3. Lot na uwięzi w Stabilize z boosterem, potem Alt.

### Etap 5: dokumentacja

- `IFODRONE-params.md` §1, §3, §4, §10, §11; pułapki dotyczące usuniętych mechanizmów przenieść do historii.
- `IFODRONE.md` (CHANGELOG), nagłówki airframe'ów, pamięć projektu.

## 6. Pliki

| Plik | Zmiana |
|---|---|
| `src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessIfodrone.{hpp,cpp}` | mikser bezpośredni, usunięcia z §4 |
| `src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessIfodroneTest.cpp` | testy (Etap 1.5) |
| `src/modules/control_allocator/module.yaml` | 14 → 6 parametrów `IFO_*` |
| `src/modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessRotors.{hpp,cpp}` | usunąć nieużywane `updateAxisFromTiltSetpoints`/`baseAxis` (mniejszy diff do upstreamu); `hingeAxisForBase` zostaje |
| `src/modules/control_allocator/ControlAllocator.cpp` | później: jawna skala ciągu = 1 zamiast efektu ubocznego |
| `ROMFS/px4fmu_common/init.d/airframes/4072_ifodrone`, `ROMFS/px4fmu_common/init.d-posix/airframes/49000_gz_ifodrone` | parametry (Etap 2) |
| `Tools/simulation/gz` (`models/ifodrone/model.sdf`) | inercja i tarcie serw (Etap 3.1) |
| `IFODRONE-params.md`, `IFODRONE.md`, `Tools/ifodrone/booster_tune.py` (jeśli czyta usunięte parametry) | dokumentacja |

## 7. Decyzje do potwierdzenia

| # | Decyzja | Rekomendacja |
|---|---|---|
| D1 | Gdzie liczyć PD | **Kaskada `ifo_att_control` → `mc_rate_control` + stały mikser** (matematycznie ten sam PD co 21.05). Wariant dosłowny (`ifo_att_control` publikuje `actuator_servos`) wymaga wyjęcia serw z alokatora, bo byłyby dwa źródła `actuator_servos`. Traci się wtedy slew, limity, flagi saturacji i `actuator_test`. |
| D2 | Usunąć `IFO_DEVEL` i ścieżkę bez boostera (`IFO_BST_ROTOR −1`) | **Tak.** Oba airframe'y mają booster, a tryb dev przeczy założeniu 3. Upraszcza kod i testy. |
| D3 | Skalowanie wychylenia ciągiem EDF (gain scheduling) | **Na start bez.** Zmienność wzmocnienia ograniczają limit XY i reguła trym/podłoga (Etap 0.4). Dodać jedną linię `δ *= ΣF_trym/ΣF` tylko wtedy, gdy SITL pokaże oscylacje przy dużym żądaniu XY. |

## 8. Ryzyka

- **Wzmocnienie pętli roll/pitch ∝ suma ciągów pary.** Jest stałe, dopóki słabszy EDF nie dojdzie do podłogi.
  Mitygacja: odstęp trym–podłoga (Etap 0.4) i limit XY (Etap 2.1).
- **Duże wychylenie nie pomoże, jeśli F(trym) jest bardzo mały.** Logi 31–36 miały trym 0.1. Najpierw budżet
  z Etapu 0, potem dobór `IFO_EDF_TRIM` (kosztem prądu i drgań: clipping z 08.09).
- **Pasmo serw.** PWM 50 Hz i prędkość serwa ograniczają pętlę rate; D stroić w SITL po poprawce modelu serw.
- **Znak sprzężenia PZ** na realu jest nieznany. Przy EDF-ach pod CoM siła boczna pogłębia przechył; limit XY
  ogranicza ten efekt do ~1/8 autorytetu serw przy 45°.
