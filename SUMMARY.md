# IFODRONE – system sterowania: pełny opis cech (stan 19.12.2026)

Stan kodu: gałąź `feature/servo-att-mapping`, ostatni commit `f18566e2bc` + niezacommitowane zmiany z 19.12
(Stabilized/Altitude bez sprzężenia XY, doładowanie par EDF). Każdy punkt opisuje to, co robi kod. Uwagi do
przeglądu są oznaczone **⚠** i zebrane jeszcze raz w §12.

---

## 1. Łańcuch sterowania

```
RC / navigator / offboard
   │ manual_control_setpoint, trajectory_setpoint, goto_setpoint
   ▼
ifo_pos_control   (src/modules/ifo_pos_control)        co próbkę vehicle_local_position
   │ vehicle_attitude_setpoint: q_d = TYLKO kurs (roll = pitch = 0), thrust_body (Fx, Fy, Fz w ramie kadłuba)
   ▼
ifo_att_control   (src/modules/ifo_att_control)        co próbkę vehicle_attitude
   │ vehicle_rates_setpoint: p, q, r + thrust_body (przepisany)
   ▼
mc_rate_control   (stockowy PX4)                       co próbkę żyroskopu
   │ vehicle_torque_setpoint (τ roll/pitch/yaw), vehicle_thrust_setpoint (Fx, Fy, Fz)
   ▼
control_allocator (CA_AIRFRAME 90 → ActuatorEffectivenessIfodrone, CA_METHOD 0)
   │ actuator_motors [0..6], actuator_servos [0..3]
   ▼
PWM S1–S12
```

Start: `ROMFS/px4fmu_common/init.d/rc.ifodrone_apps` uruchamia `control_allocator`, `ifo_pos_control`,
`ifo_att_control`, `mc_rate_control`, `mc_hover_thrust_estimator`, `flight_mode_manager` i
`land_detector multicopter`. `rc.mc_apps` i `rc.mc_defaults` nie są ładowane (`VEHICLE_TYPE ifodrone`).
`mc_att_control` i `mc_pos_control` nie działają.

**Zasada architektury (v3):** kadłub ma być zawsze poziomo. Orientacja (roll/pitch) to wyłącznie praca serw
tiltu. Ruch w poziomie to siła bocznych EDF-ów (różnica w parze). Wysokość to booster. Kurs to coax.

---

## 2. Aktuatory

| Indeks CA | Element | Wyjście | Funkcja | Oś w CA | Uwagi |
|---|---|---|---|---|---|
| motor 0 | coax górny | S1 | 101 | tylko yaw (+, KM 0.4) | `IFO_COAX_EN 0` ⇒ zatrzymany |
| motor 1 | coax dolny | S2 | 102 | tylko yaw (−, KM −0.4) | jw. |
| motor 2 | EDF przód (+X) | S6 | 103 | tylko Fx | oś −X (siła do środka), CT 0.1 |
| motor 3 | EDF prawo (+Y) | S4 | 104 | tylko Fy | oś −Y, CT 0.1 |
| motor 4 | EDF tył (−X) | S5 | 105 | tylko Fx | oś +X, CT 0.1 |
| motor 5 | EDF lewo (−Y) | S3 | 106 | tylko Fy | oś +Y, CT 0.1 |
| motor 6 | booster (4×EDF, Y-kabel) | S7 | 107 | tylko Fz | CT 0.5, `PWM_MAIN_MIN7` 1200 (airframe) |
| servo 0 | tilt przód | S12 | 201 | pitch | ±60°, 50 Hz (TIM3) |
| servo 1 | tilt prawo | S9 | 202 | roll | ±60°, 50 Hz |
| servo 2 | tilt tył | S10 | 203 | pitch | ±60° |
| servo 3 | tilt lewo | S11 | 204 | roll | ±60° |

- Serwa: `PWM_MAIN_DIS/FAIL/CENT9..12` = 1500 µs (rozbrojone, failsafe i środek = 0°). `PWM_MAIN_TIM2/3` = 50 Hz.
- EDF-y: `PWM_MAIN_MIN3..6` = 1020 µs, MAX 2000. Narastanie ograniczone przez `CA_R2..5_SLEW` 0.5 s na pełny zakres.
  Serwa bez ograniczenia (`CA_SV0..3_SLEW` 0).

---

## 3. Tryby lotu

| Tryb | XY | Z | Kurs | Kto liczy |
|---|---|---|---|---|
| **Stabilized** | siła boczna z drążka w ramie kadłuba, otwarta pętla; drążki w środku ⇒ Fx = Fy = 0 | ciąg wprost z drążka gazu | drążek yaw = prędkość kursu, w środku trzymanie kursu | `ifo_pos_control` |
| **Altitude** | jak Stabilized (od 19.12) | drążek = prędkość pionowa, w środku zatrzask wysokości | jak wyżej | `ifo_pos_control` |
| **Position** | drążek = prędkość w NED (pitch → północ, roll → wschód), w środku zatrzask pozycji | jak Altitude | jak wyżej | `ifo_pos_control` |
| **Hold / Auto / RTL / Land** | `trajectory_setpoint` z `flight_mode_manager`/navigatora | jw. | z setpointu | `ifo_pos_control` (`runAuto`) |
| **Offboard** | `trajectory_setpoint` lub `goto_setpoint` | jw. | jw. | jw. |
| Acro / bez estymatora | – | – | – | `ifo_att_control` fallback (§5) |

Przełącznik (kanał 7): airframe `COM_FLTMODE1` 8 (Stabilized), `3` i `4` 1 (Altitude), `6` 11 (Land).
**⚠ Płyta 19.12: `COM_FLTMODE6` = 4 (Hold), nie Land.**

---

## 4. ifo_pos_control

### 4.1 Aktywacja
- Działa, gdy `flag_multicopter_position_control_enabled` (Altitude/Position/Auto/Offboard) albo w Stabilized
  (`manual && attitude && !pos_ctrl`). Poza tym: reset integratorów, zatrzasków i stanu startu.
- Setpoint auto starszy niż moment włączenia trybu jest zastępowany przez setpoint awaryjny (§4.8).
- Pętla co próbkę `vehicle_local_position`, dt ograniczone do 2–40 ms, zapasowe wywołanie co 100 ms.

### 4.2 Tryby ręczne (`generateManualSetpoint`)
- Martwa strefa drążków 0.1, przeskalowana do pełnego zakresu.
- **XY w Stabilized i Altitude** (oraz w Position, gdy brak estymaty prędkości): przyspieszenie w kadłubie
  = drążek × `IFO_THR_XY_MAX`·g/`IFO_THR_HOVER`. Jest obracane do NED kursem i z powrotem tym samym kursem, więc
  wynik nie zależy od kompasu. Pełny drążek = pełne `IFO_THR_XY_MAX`. Brak jakiegokolwiek sprzężenia od prędkości
  (tłumienie z akcelerometru i `IFO_STB_VD_*` usunięte 19.12).
- **XY w Position:** prędkość = drążek × `IFO_VEL_MAX_XY`. Drążki w środku i |v| < 0.3 m/s ⇒ zatrzask pozycji.
- **Z w Stabilized:** gaz 0–0.5 liniowo `IFO_THR_MIN`→`IFO_THR_HOVER`, 0.5–1 liniowo `IFO_THR_HOVER`→`IFO_THR_MAX`.
- **Z w Altitude/Position:** gaz poza martwą strefą = prędkość (`IFO_VEL_MAX_UP` 3.0 / `IFO_VEL_MAX_DN` 1.5 m/s,
  defaulty). W środku zatrzask wysokości po zejściu poniżej 0.3 m/s (wcześniej hamowanie do vz = 0).
- Zmiana trybu kasuje zatrzaski.

### 4.3 Kurs
- Drążek yaw (martwa strefa 0.1) × 0.5 rad/s = prędkość kursu (feed-forward).
- Drążek w środku, uzbrojony i nie „landed” ⇒ trzymanie zapamiętanego kursu. Wyprzedzenie setpointu
  ograniczone do 0.5 rad (żeby nie nasycać coax). To samo ograniczenie działa przy publikacji setpointu, także w auto.
- **⚠ Na płycie `IFO_COAX_EN` 0 ⇒ nie ma żadnego sterowania kursem**, kurs dryfuje swobodnie.

### 4.4 Start i ziemia (`Takeoff`)
- Stany: disarmed → spoolup (`COM_SPOOLUP_TIME`) → ready_for_takeoff → rampup (`IFO_TKO_RAMP_T` 2 s) → flight.
  Z flight z powrotem do ready po `landed`.
- **Stabilized pomija logikę startu** (zawsze „flight”). Ciąg minimalny `IFO_THR_MIN` jest wtedy wymuszany, gdy
  `!landed`.
- Altitude/Position: start, gdy drążek gazu wychylony w górę (prędkość < 0). Przed rampą i przy `ground_contact`
  w locie: „setpoint ziemi” (przyspieszenie +100 m/s² w dół = ciąg minimalny, reset integratora). W rampie:
  limit wznoszenia rośnie od −g/`IFO_VEL_Z_P`, reset integratora Z, bez feed-forward przyspieszenia.
- Auto/Offboard: to samo, `want_takeoff` z `vehicle_constraints` lub (offboard) z kierunku setpointu.
- **⚠ W Stabilized dron nigdy nie jest „landed”** (szczegóły §10.2). Skutek: ciąg minimalny cały czas
  (booster ~0.24 na ziemi po uzbrojeniu) i integrator rate nabija się na ziemi (logi 15.12, 19.12).

### 4.5 Regulator (`PositionControl`, kopia PX4 dla IFODRONE)
- Pozycja: P (`IFO_POS_XY_P` / `IFO_POS_Z_P`). Prędkość z pozycji ma pierwszeństwo przed feed-forward
  przy limicie `IFO_VEL_MAX_XY`.
- Prędkość: PID na osiach niezależnie, D na zmierzonym przyspieszeniu. Integrator Z ograniczony do ±g.
- Ciąg: `thr = acc · hover/g`, Z: `thr_z = acc_z·hover/g − hover`, nie mniej niż `IFO_THR_MIN` (gdy
  podłoga aktywna).
- Limity: XY ≤ `IFO_THR_XY_MAX`. Z ograniczone jak wektor: |Z| ≤ √(`IFO_THR_MAX`² − XY²).
  **⚠ Booster i boczne EDF-y to osobne aktuatory, więc to sprzężenie nie ma sensu fizycznego** (skutek mały:
  przy XY = 0.064 limit Z spada z 0.5 do 0.496).
- Anti-windup Z na limitach ciągu. Anti-windup XY śledzący (z P) przy nasyceniu XY.
- Hover = stały `IFO_THR_HOVER`. **⚠ `mc_hover_thrust_estimator` działa, ale `ifo_pos_control` nie używa jego
  wyniku** (czyta go tylko `land_detector`).

### 4.6 Wyjście (`publishSetpoints`)
- Ciąg NED obracany do kadłuba **samym kursem** (bez roll/pitch): przechył kadłuba nie zmienia zadanej siły
  bocznej. Potem `constrainIfodroneBodyThrust`: Fz ≤ 0 (tylko w górę), |XY| ≤ `IFO_THR_XY_MAX`.
- `vehicle_attitude_setpoint`: q_d = kurs, roll = pitch = 0 zawsze, `thrust_body` = wynik powyżej.

### 4.7 Auto / Offboard
- `trajectory_setpoint` (z `flight_mode_manager`: `MPC_XY_CRUISE` 2, `MPC_ACC_HOR` 1, `MPC_JERK_AUTO` 2.5) albo
  `goto_setpoint`. Bez wejścia XY ⇒ reset integratora XY.
- Kompensacja resetów EKF (pozycja, prędkość, kurs) w setpoincie i w zatrzaskach.

### 4.8 Degradacja
- Ręczne: gdy estymata padnie w locie ⇒ te same drążki w otwartej pętli (XY = siła, Z = ciąg).
- Auto: setpoint awaryjny – zatrzymaj XY (lub przyspieszenie 0 bez prędkości), Z: vz = 0, bez prędkości XY
  opadanie `IFO_LAND_SPEED`, bez prędkości Z przyspieszenie +0.3 m/s².

---

## 5. ifo_att_control
- Stockowy `AttitudeControl` (kwaternion): P = `MC_ROLL_P`, `MC_PITCH_P`, `MC_YAW_P`; waga kursu 1 (nie
  `MC_YAW_WEIGHT`). Limity prędkości `MC_*RATE_MAX`.
- Normalnie: q_d z `ifo_pos_control` (zawsze poziomo) + feed-forward kursu. `thrust_body` przepisany do
  `vehicle_rates_setpoint`. Setpoint starszy niż 200 ms (nie w manualu) ⇒ XY = 0, bez feed-forward.
- **Fallback ręczny** (manual i brak świeżego setpointu > 200 ms, np. padła pętla pozycji): kurs z drążka
  (0.5 rad/s), Fz = −(0.05 + gaz·0.95). **⚠ Jednostki Fz to `CA_ROTOR6_CT` (0.5 = booster 100 %), więc gaz
  ≥ ~0.5 daje pełny booster.** Fz ograniczony do ≤ 0.
- Fz po rozbrojeniu = 0. Komentarz w kodzie mówi o „coaxial pair” (nieaktualny).

---

## 6. mc_rate_control (stockowy, bez zmian)
- PID na prędkościach kątowych z żyroskopu: `MC_*RATE_P/I/D`, `_FF`, mnożnik `MC_*RATE_K` (mnoży P, I i D),
  limit integratora `MC_RR/PR/YR_INT_LIM`, D na pomiarze z filtrem `MC_DTERM_CUTOFF`.
- Wyjście = `vehicle_torque_setpoint` w jednostkach alokatora: **τ roll/pitch = 1 ⇔ pełny kąt serw pary
  (60°)**. Yaw: jednostki momentu reakcyjnego coax (KM·CT).
- Anti-windup z `control_allocator_status` (moment niezaalokowany ⇒ integrator nie rośnie w tę stronę).
- `MC_AIRMODE` 0.

---

## 7. control_allocator – `ActuatorEffectivenessIfodrone`

### 7.1 Macierz
Stała, blokowo-diagonalna, więc pseudo-inwersja to prosty mikser:

| Kanał | Aktuatory | Wartość w macierzy |
|---|---|---|
| roll | serwa 1, 3 (prawo, lewo) | ±0.5 (2/liczba serw) |
| pitch | serwa 0, 2 (przód, tył) | ±0.5 |
| yaw | coax 0, 1 | ±KM·CT = ±0.24 |
| Fx | EDF 2, 4 | ±CT = ±0.1 |
| Fy | EDF 3, 5 | ±0.1 |
| Fz | booster | −CT = −0.5 |

- Wyzerowane: moment dźwigni EDF-ów i boostera (PZ), moment coax od siły, Fz coax (obsługiwane osobno, §7.4),
  yaw serw. **⚠ Moment od siły bocznej na ramieniu PZ (0.045 m, znak niezmierzony) nie jest alokowany** –
  jest zakłóceniem dla integratora.
- `setMetricAllocation(true)`: brak normalizacji, jednostki macierzy = jednostki setpointów.
- `CA_METHOD` musi być 0 (sekwencyjna desaturacja ściągała ciąg na rzecz yaw).

### 7.2 Serwa tiltu
- Kierunek momentu: oś zawiasu z `hingeAxisForBase` (konwencja z SDF gz), moment = r × (zawias × oś EDF), bez
  składowej yaw, znormalizowany do 2/n.
- Zawias odwraca się razem z osią EDF, więc odwrócenie kierunku ciągu EDF (real: do środka, 27.11) **nie zmienia
  znaków serw** (test `InwardEdfAxesFlipForceKeepServoColumns`). **⚠ Na realu znak momentu serw przy pracujących
  EDF-ach nie został sprawdzony pomiarem.** Model zakłada: serwo przód +0.5 ⇒ nos w dół, serwo prawo +0.5 ⇒
  prawe ramię w dół.
- Wychylenie liniowe w kącie (τ = 1 ⇔ 60°). Fizycznie moment ∝ sin(kąt) · suma ciągu pary, więc
  **⚠ wzmocnienie pętli roll/pitch jest proporcjonalne do `IFO_EDF_TRIM`** (0.2 → 0.4 podwaja).

### 7.3 Pary bocznych EDF-ów (`desaturateEdfPairs`)
**Zasada (decyzja 19.12):** platforma zawsze poziomo, drążki w Stabilized/Altitude = siła X/Y. Orientację koryguje
się wyłącznie tak: oba EDF-y pary mają **ten sam ciąg**, a serwa pary odchylają się **o ten sam kąt, przeciwbieżnie**
(komendy −τ / +τ, zawiasy lustrzane). Wtedy oba wektory ciągu obracają się jak huśtawka (przód w górę, tył
w dół), więc moment jest podwójny (2·r·T·sinθ), a składowe poziome i pionowe się znoszą. Jedno serwo pary odwrócone
w sprzęcie = momenty się znoszą, pionowe siły dodają.
Test: nos w dół ręką ⇒ S12 < 1500 µs, S10 > 1500 µs, **wylot przedniego EDF-a w dół, tylnego w górę** (siła do
środka = wylot na zewnątrz); prawe ramię w dół ⇒ wylot prawego (S9) w dół, lewego (S11) w górę.

- Pary przeciwległe wykrywane z geometrii (osie antyrównoległe): 2/4 (pitch), 3/5 (roll).
- **Baza:** obie EDF-y pary na `IFO_EDF_TRIM` (airframe 0.4) przez cały lot ⇒ składowe boczne się znoszą,
  wychylenie serw daje czysty moment.
- **Siła boczna:** różnica d w parze wokół bazy (Fx = CT·d). Każda EDF ≥ `IFO_EDF_MIN` (0.2), d ≤ 1 − min.
  Gdy różnica nie mieści się pod bazą, wspólny ciąg podnosi się tylko na tyle, ile trzeba.
- **Doładowanie dla orientacji (19.12):** |τ| na osi pary > `IFO_EDF_CM_TH` (0.8 = 80 % wychylenia serw) ⇒
  wspólny ciąg pary = trym·|τ|/0.8, maksymalnie `IFO_EDF_CM_MAX` (0.8), obie EDF-y jednakowo. Serwa dalej dostają
  pełne τ (reagują od razu, ciąg ma slew), więc między 80 % a 100 % para daje do 1.25× żądanego momentu. Orientacja ma pierwszeństwo: różnica
  obcinana do 2·min(1 − m, m − min). Moment z doładowania jest odejmowany od niezaalokowanego.
  **⚠ Liniowy model ciągu (ciąg ∝ komenda); przy ciągu ∝ ω² doładowanie da więcej momentu niż żądane.
  Narastanie ograniczone przez slew 0.5 s.**
- `IFO_THR_XY_MAX` ≤ 0.8 · CT · (1 − `IFO_EDF_MIN`) = 0.064 ⇒ para nie wpada w nasycenie od samej siły bocznej.

### 7.4 Booster i coax (`allocateBoosterAndYawCoax`)
- Booster = pierwszy rotor bez tiltu po parze coax (CA_ROTOR6). Bierze Fz z pseudo-inwersji.
- Yaw: pracuje **jeden** silnik coax naraz – ten, którego moment reakcyjny ma znak żądania; drugi stoi.
  Jego Fz jest odejmowane od boostera (priorytet ciągu: yaw nigdy nie zbija boostera poniżej minimum).
- Modele ciągu `IFO_CX_TMF` / `IFO_BST_TMF` (jak `THR_MDL_FAC`). Real 0/0 (liniowo), SITL 0.82/0.78.
- `IFO_COAX_EN` 0 ⇒ kolumny coax wyzerowane, oba silniki zatrzymane, brak yaw.
- Brak boostera w geometrii ⇒ ostrzeżenie, Fz i yaw na coax.

### 7.5 Status
- `unallocated` = żądanie − B·u, potem poprawki: niemodelowane Fz/yaw coax i boostera oraz moment
  z doładowania par. Steruje anti-windupem rate.

---

## 8. Jednostki

| Wielkość | Jednostka | Przykład (real 4072) |
|---|---|---|
| Fz (`vehicle_thrust_setpoint.z`, `IFO_THR_*`) | CT boostera: 0.5 = booster 100 % | zawis 0.45 (02.12: booster 0.90) |
| Fx/Fy | CT bocznych: 0.1 na jednostkę różnicy w parze | `IFO_THR_XY_MAX` 0.064 = różnica 0.64 |
| τ roll/pitch | 1 = pełny kąt pary serw (60°) przy trymie | > 0.8 ⇒ doładowanie pary |
| τ yaw | KM·CT coax = 0.24 na silnik | – |

---

## 9. Parametry: airframe 4072 a płyta (log 43, 19.12)

`set-default` nie nadpisuje wartości zapisanych na płycie. Różnice:

| Parametr | Airframe 4072 | Płyta 19.12 | Uwagi |
|---|---|---|---|
| `IFO_EDF_TRIM` / `IFO_EDF_MIN` | 0.4 / 0.2 | 0.2 / 0.1 | przy 0.2 serwa bez autorytetu |
| `IFO_EDF_CM_MAX` | 0.8 | – (nowy) | dostanie default 0.8 |
| `IFO_COAX_EN` | 1 | 0 | brak yaw |
| `MC_ROLL_P` / `MC_PITCH_P` | 2.5 | 4.0 | |
| `MC_ROLLRATE_P` / `_I` / `_D` | 0.70 / 0.40 / 0.0003 | 0.8 / 0.2 / 0.0008 | |
| `MC_PITCHRATE_P` / `_I` / `_D` | 0.70 / 0.40 / 0.0003 | 0.8 / 0.2 / **0.008** | **⚠ D pitch 10× większe niż roll – literówka?** |
| `MC_ROLLRATE_K` / `MC_PITCHRATE_K` | 1.0 / 1.0 | 1.635 / 1.12 | efektywne P/I/D roll ×1.64 |
| `IFO_THR_HOVER` / `MPC_THR_HOVER` | 0.45 | 0.5 | |
| `PWM_MAIN_MIN7` | 1200 | 1100 | |
| `COM_FLTMODE6` | 11 (Land) | 4 (Hold) | |
| `IFO_STB_VD_P/TAU` | usunięte | 1.5 / 2.0 | martwe po nowym firmware |
| `IFO_THR_MIN` | (default 0.12) | 0.12 | |
| `MPC_MANTHR_MIN` | (default 0.08) | 0.08 | §10.2 |

SITL (49000) różni się celowo: CT (0.616 / 0.072 / 1.5), TMF 0.82/0.78, hover 0.48, `IFO_THR_XY_MAX` 0.046,
`IFO_THR_MAX` 1.0, `IFO_THR_MIN` 0.09, trym 0.2.

Defaulty modułu `ifo_pos_control` (niezmieniane w airframe): `IFO_POS_Z_P` 1.0, `IFO_VEL_Z_P/I/D` 1.0/0.2/0,
`IFO_VEL_XY_I/D` 0.4/0.2, `IFO_VEL_MAX_UP/DN` 3.0/1.5, `IFO_LAND_SPEED` 0.7, `IFO_TKO_RAMP_T` 2.0.

---

## 10. Moduły pomocnicze

### 10.1 mc_hover_thrust_estimator
Liczy zawis z przyspieszenia i Fz. Wynik czyta tylko `land_detector`.

### 10.2 land_detector (multicopter, stockowy)
- Bez sterowania prędkością pionową (Stabilized) „maybe landed” wymaga Fz ≤ `MPC_MANTHR_MIN` + 0.01 = 0.09.
  Stabilized nigdy nie schodzi poniżej `IFO_THR_MIN` 0.12. **⚠ Skutek: `landed` = 0 przez cały czas uzbrojenia ⇒
  integrator rate nabija się na ziemi (log 32: moment −0.6 przed oderwaniem), kurs trzymany na ziemi, podłoga
  ciągu aktywna.** Naprawa: zrównać progi (np. `MPC_MANTHR_MIN` ≥ `IFO_THR_MIN`) albo zerować integrator rate,
  gdy gaz na minimum.
- W Altitude/Position: niski ciąg = 30 % (60 % z estymatorem) między `MPC_THR_MIN` a zawisem.

### 10.3 flight_mode_manager
Generuje `trajectory_setpoint` w auto. W trybach ręcznych jego setpoint jest ignorowany (manual liczy
`ifo_pos_control`).

---

## 11. Bezpieczeństwo i ograniczenia sprzętowe
- Serwa po rozbrojeniu i w failsafe na 1500 µs (0°).
- Boczne EDF-y po uzbrojeniu od razu na trymie, booster na `IFO_THR_MIN` (Stabilized).
- Moment ponad zakres serw i ponad `IFO_EDF_CM_MAX` jest raportowany do anti-windupu.
- Zapas ciągu boostera: zawis ≈ 90 % (02.12). 19.12 przy 100 % (log 43) dron się nie oderwał (lub był
  przytrzymany) – **⚠ do sprawdzenia masa/bateria/booster**.

---

## 12. Lista do przeglądu (⚠)

1. **Znak momentu serw i przeciwbieżność par na realu niezweryfikowane** (§7.2, §7.3). Test w §7.3 (wyloty
   EDF-ów przy ręcznym pochyleniu) albo uwięź przy CG, EDF-y ~0.5, `actuator_test` serwo przód +0.5 ⇒ nos w dół.
2. **`landed` nigdy w Stabilized** ⇒ integrator rate na ziemi, podłoga ciągu, trzymanie kursu na ziemi (§10.2).
3. **Wzmocnienie roll/pitch ∝ trym:** trym 0.4 zamiast 0.2 podwaja wzmocnienie; nastawy airframe'u
   (2.5/0.7/0.4) dobierane w SITL przy 0.2. Na płycie dodatkowo `MC_ROLLRATE_K` 1.635.
4. **`MC_PITCHRATE_D` 0.008 na płycie** (roll 0.0008).
5. **Fallback `ifo_att_control`:** gaz w złych jednostkach (połowa drążka = pełny booster) (§5).
6. **`IFO_COAX_EN` 0 na płycie** ⇒ brak sterowania kursem w każdym trybie.
7. **Moment od siły bocznej na ramieniu PZ nie alokowany**, znak PZ niezmierzony (§7.1).
8. **Liniowy model ciągu EDF** w doładowaniu i w sile bocznej; doładowanie spowalnia slew 0.5 s (§7.3).
9. **Hover = stały parametr**, estymator zawisu nieużywany przez regulator (§4.5).
10. **Limit Z zależny od XY** mimo osobnych aktuatorów (§4.5) – efekt mały.
11. **Altitude/Position trzymają wysokość z barometru**; booster przesuwa jego odczyt (02.12: −8 Pa).
12. **Parametry płyty ≠ airframe** (§9), m.in. `COM_FLTMODE6`, `PWM_MAIN_MIN7`, hover; martwe `IFO_STB_VD_*`.
13. **Zapas ciągu boostera** (§11).
14. Kosmetyka: nieaktualny komentarz o „coaxial pair” w `ifo_att_control`; literówka `MAUAL_SP_TIMEOUT`;
    opis modułu `ifo_pos_control` mówi „level body, no pitch/roll”, co jest prawdą dla setpointu, ale
    orientacja jest sterowana (serwami).
