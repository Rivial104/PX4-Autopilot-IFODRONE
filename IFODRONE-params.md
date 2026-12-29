# IFODRONE – parametry platformy

Źródło prawdy dla konfiguracji parametrów IFODRONE. Opisuje **co** ustawiają skrypty
startowe, **dlaczego** każda wartość musi taka być i czym real różni się od SITL.

| Plik | Rola |
|---|---|
| `ROMFS/px4fmu_common/init.d/airframes/4072_ifodrone` | real, Matek H743 Slim (V3/V4) |
| `ROMFS/px4fmu_common/init.d-posix/airframes/49000_gz_ifodrone` | SITL gz |
| `ROMFS/px4fmu_common/init.d/rc.ifodrone_defaults` | wspólne, ładowane przez oba airframe'y (zamiast `rc.mc_defaults`) |
| `ROMFS/px4fmu_common/init.d/rc.ifodrone_apps` | start modułów (zamiast `rc.mc_apps`) |
| `boards/matek/h743-slim/init/rc.board_defaults` | `SYS_AUTOSTART 4072`, dzielnik baterii 11 / 40 |
| `boards/matek/h743-slim/init/rc.board_sensors` | start IMU, baro i kompasu QMC5883L |

**Zasada:** w airframe zostaje parametr, który (a) różni się od defaultu firmware'u albo
(b) jest równy defaultowi, ale jego zła wartość już kiedyś spowodowała incydent i jest
przypięty celowo (oznaczone **[pin]**). Wszystko inne usuwamy. **Najpierw przeczytaj
[Pułapki](#pułapki)**: edycja pliku airframe sama z siebie **nie** naprawia płyty.

**Styl plików airframe (od 10.11):** w skryptach zostają tylko parametry, nagłówki sekcji i
najwyżej jednolinijkowe komentarze. Każde uzasadnienie, historia incydentu i wyliczenie trafia
**tutaj**, nie do airframe'u. Kolejność sekcji jest wspólna dla 4072 i 49000 (alokacja →
geometria rotorów → serwa → trymy IFO → wyjścia PWM/gz → RC → porty → sensory → bateria →
attitude/rate → pozycja → failsafe/SITL), więc bloki sterowania da się porównać 1:1 diffem.

---

## 1. Alokacja sterowania (control_allocator)

| Parametr | Real | SITL | Dlaczego |
|---|---|---|---|
| `CA_AIRFRAME` | 90 | 90 | `ActuatorEffectivenessIfodrone`: **stała** macierz blokowo-diagonalna = bezpośredni mikser (v3, [Architektura v3](#architektura-v3-02122026)). Pseudo-inwersja z `setMetricAllocation(true)` (jawnie bez normalizacji; Fz w surowych jednostkach `CA_ROTORn_CT`). |
| `CA_ROTOR_COUNT` | 7 | 7 | 2 coax + 4 boczne EDF-y + rotor 6 = booster pionowy (4× EDF, jeden sygnał; [§15](#15-booster-pionowy-4-edf)). Indeksy 0–5 bez zmian (okablowanie). Booster = pierwszy rotor ≥ 2 bez serwa (tu `CA_ROTOR6`). |
| `CA_METHOD` | 0 | 0 | **Krytyczne.** Default 2 (AUTO) → `getDesiredAllocationMethod` = SEQUENTIAL_DESATURATION → `mixYaw()` „reduce thrust only” ściąga ciąg pary coax na rzecz yaw. Objaw: gaz nie działa na realu, działa w SITL. |
| `MC_AIRMODE` | 0 **[pin]** | 0 | Przy `CA_METHOD 0` nieczytany (czyta go tylko sequential desaturation; `mixer_module` go tylko deklaruje). Przypięty jako bezpiecznik: gdy `CA_METHOD` na płycie wróci do 2 (stało się 01.09), airmode dodatkowo podbijałby ciąg pod roll/pitch, a ten realizują serwa. SITL miał 1 z komentarzem „Airmode off” – ujednolicone na 0. |

### Architektura v3 (02.12.2026)

Macierz efektywności jest **stała i blokowo-diagonalna** – alokator działa jak bezpośredni mikser:
brak punktu linearyzacji, filtru, przeliczania macierzy co cykl, normalizacji `torque_ref` i problemu słabych
wierszy dla roll/pitch (wpisy 0.5).

| Kanał | Aktuatory | Jak |
|---|---|---|
| roll / pitch | 4 serwa tiltu | Serwa przeciwległe symetrycznie. Moment 1.0 = pełny kąt `CA_SV_TLn_MAXA` obu serw osi, **niezależnie od ciągu EDF** (bez skalowania kolumn ciągiem, bez wag min-norm). Wpisy kolumn ±2/n (n = 4 ⇒ ±0.5), znak z geometrii (`hingeAxisForBase`, prywatny static `ActuatorEffectivenessIfodrone`). |
| Fx / Fy | boczne EDF-y | Różnicowo w parach przeciwległych wokół `IFO_EDF_TRIM`, podłoga `IFO_EDF_MIN` (`desaturateEdfPairs`, zawsze włączone). Moment roll/pitch ponad zakres serw ⇒ wspólny ciąg pary rośnie do `IFO_EDF_CM_MAX` (priorytet przed Fx/Fy). Wiersze roll/pitch/yaw tych kolumn wyzerowane: **moment PZ od siły bocznej nie jest alokowany** (zakłócenie dla integratora). |
| Fz | booster | Rotor wykryty automatycznie (pierwszy ≥ 2 bez serwa; brak ⇒ ostrzeżenie, kolumny coax zostają fizyczne: Fz + yaw). |
| yaw | para coax | Jeden silnik naraz, jego Fz odjęty od boostera (`allocateBoosterAndYawCoax`, modele `IFO_CX_TMF`/`IFO_BST_TMF`) – bez zmian względem 02.12. |

Dlaczego się rozprzęga: dla pary przeciwległej EDF-ów wychylonej o δ moment roll/pitch ~ r·sin δ·(F1 + F2)
(**SUMA** ciągu pary), a siła boczna ~ (F2 − F1)·cos δ (**RÓŻNICA**). Różnicowa siła boczna nie zmienia więc
autorytetu tiltu pary, a serwa nie ruszają siły bocznej. `ActuatorEffectivenessRotors` i
`ControlAllocationPseudoInverse` wróciły do treści upstream PX4.

## 2. Geometria rotorów (FRD; geometria identyczna real/SITL, CT/KM różnią się skalą Fz – §11)

| Parametr | Wartość | Dlaczego |
|---|---|---|
| `CA_ROTOR0_PZ` / `CA_ROTOR1_PZ` | −0.1 / +0.1 | Górny coax nad CoM (−Z w FRD), dolny pod. Współliniowe z osią Z ⇒ **zerowy** wpływ na macierz (r × F = 0). Poprawione 10.11 tylko dla porządku (real miał odwrotnie, SITL miał oba +0.1). |
| `CA_ROTOR0/1_AZ` | −1 **[pin]** | Ciąg w górę. Pełne wektory P/A zostają jawne mimo zer: to blok geometrii porównywany 1:1 z SITL. |
| `CA_ROTOR0_KM` / `CA_ROTOR1_KM` | real +1.6 / −1.6 (było ±0.4, 29.12: KM·CT = 0.24 bez zmian; > 1 poza zakresem QGC ⇒ `param set`); SITL +0.71 / −0.71 | SITL 02.12 (booster = Fz, coax = tylko yaw, model ciągu `IFO_CX_TMF`): KM·CT = 0.71·0.616 = 0.437 daje to samo wzmocnienie pętli yaw co stara architektura (różnica coax wokół średniej 0.22, ~86 N różnicy ciągu na jednostkę żądania yaw), na którym strojono `MC_YAW*`. Wcześniej 0.556 = real ÷ s (s = 0.72, §11). Rotor 0 CCW, rotor 1 CW. **Nie odwracać** – odwrócony znak rozkręca yaw > 40 rad/s (gz). Na płycie znaleziono kiedyś −0.4 dla rotora 0. |
| `CA_ROTOR0/1_CT` | real 0.15 (było 0.6, 29.12); SITL 0.616 | **Real 0.15 to wartość z SITL z parametrami realu, nie pomiar:** zmiana siły pionowej podczas yaw −0.9 / −0.3 / +1.0 m/s² dla coax 0.5× / 1× / 2× modelu gz (0.24: −1.6 / −1.2 / +0.1; 0.6: −4.6 przy 1×). Zapas boostera w zawisie to ~1.1 m/s², więc lepiej się wznieść niż opaść. **Booster = Fz (od 02.12):** coax = tylko yaw, CT = Fz przy pełnej komendzie (model ciągu `IFO_CX_TMF`): 37.6 N (gz `3.8e-05·(1000² − 100²)`) / 61 N na jednostkę Fz = 0.616. W kompensacji boostera liczy się stosunek CT coax : CT boostera. Dawniej (bez boostera): SITL miał 0.432 = real · s (s = 0.72, §11). Stosunek ct coax:EDF ≈ nachylenie siły w punkcie pracy (37.6 vs 3.7 N/u). Coax musi dominować w kolumnie Fz, inaczej alokator realizuje Fz kolektywnym ciągiem EDF-ów i dron nie wznosi się. **Wartość absolutna też ma znaczenie:** dla IFODRONE skala normalizacji ciągu w alokatorze zostaje 1 (udokumentowane w `ControlAllocator.cpp`), więc komenda coax ≈ \|Fz\| / (2·CT0) – zmiana CT przesuwa punkt zawisu i wymaga ponownej kalibracji `IFO_THR_HOVER`/`MPC_THR_HOVER` (§11). |
| `CA_ROTOR2..5_P*` | ±0.535 radialnie, PZ 0.045 | Ramiona: 2=przód, 3=prawo, 4=tył, 5=lewo. Patrz [problem PZ](#problemy-otwarte). |
| `CA_ROTOR2..5_A*` | radialne, **AZ 0** | Osie bazowe POZIOME (serwo 0° = EDF poziomo = PWM 1500). Od v3 geometria służy tylko do znaków kolumn serw (`hingeAxisForBase`). AZ musi być jawne – default to −1. |
| `CA_ROTOR2..5_KM` | 0 | Moment reakcyjny EDF niemodelowany (w SDF `momentConstant` EDF też musi być 0 – regresowało). |
| `CA_ROTOR2..5_CT` | real 0.1; SITL 0.072 | SITL = real · s. Uczciwe CT (jednostka komendy Fx/Fy bocznych EDF-ów, patrz `IFO_THR_XY_MAX`, §11). Historia: w starym alokatorze podniesienie CT psuło wiersze sił (sprzężenie Fz ↔ kolektywny tilt, crash 15.07). |
| `CA_ROTOR2..5_TILT` | 1..4 | Rotor 2+N ↔ serwo `CA_SV_TL<N>`. |
| `CA_ROTOR6_PX/PY/PZ` | 0 / 0 / 0.045 | Booster (4× EDF w X, r = 0.605 m) modelowany jako **jeden** rotor w centroidzie: brak momentów roll/pitch. PZ jak EDF-y tilt. |
| `CA_ROTOR6_AX/AY/AZ` | 0 / 0 / −1 **[pin]** | Ciąg w górę (FRD −Z); AZ jawne – patrz pułapka kierunku osi w SDF. |
| `CA_ROTOR6_KM` | 0 | Momenty reakcyjne znoszą się po przekątnych (2× CW + 2× CCW); `momentConstant 0` w SDF. |
| `CA_ROTOR6_CT` | real 0.5 w airframe (placeholder); SITL 1.5 | Booster = Fz: CT ustala jednostkę Fz (`IFO_THR_*`, hover). SITL 02.12: Fz przy pełnej komendzie (model ciągu `IFO_BST_TMF`) = 4·2.325e-05·(1000² − 125²) = 91.6 N / 61 N = 1.5 (jednostka ~61 N jak dotąd, więc `CT_side` 0.072 zostaje > progu słabych wierszy). Wcześniej 1.008 = sieczna 1.4 · s. Real: placeholder, do kalibracji w Etapie 4 (§15). |
| `CA_ROTOR6_TILT` | 0 | Bez serwa (booster = pierwszy rotor ≥ 2 bez serwa, wykrywany automatycznie, §4). |

## 3. Serwa tiltu

| Parametr | Real | SITL | Dlaczego |
|---|---|---|---|
| `CA_SV_TL_COUNT` | 4 | 4 | |
| `CA_SV_TL*_MINA/MAXA` | ±60 | ±60 (od 02.12; było ±35) | Muszą opisywać **rzeczywisty** kąt przy PWM MIN/MAX. W v3 **moment 1.0 = pełny kąt MAXA** na obu serwach osi, więc MAXA wprost skaluje autorytet roll/pitch (zakres ±35 jako „redukcja autorytetu” z 16.07 nie obowiązuje). Real = pełny zakres serwa; SITL jak real (zmieniać razem z `SIM_GZ_SV_MINA/MAXA1..4`). Zmierzyć na stole kąt realny przy 1000/2000 µs. |
| `CA_SV_TL*_TD` | 0/90/180/270 | jw. | **Nie** czytane przez efektywność IFODRONE (zawias liczony z osi bazowej: `hingeAxisForBase`). Zostaje jako opis ramienia dla QGC i konwencji „side N”. |
| `CA_SV_TL*_CT` | 0 | 0 | Też nieczytane przez IFODRONE; default 1 = „yaw” – 0 chroni przed interpretacją przez kod stockowy. |
| `CA_SV0..3_SLEW` | 0 **[pin]** | 0 | Serwa to JEDYNY aktuator roll/pitch; każdy limit narastania = czyste opóźnienie fazowe w pętli attitude. Przeniesione na real 01.09. |

## 4. Trymy i wzmocnienia alokacji IFO (`control_allocator/module.yaml`)

Od v3 zostało **5** parametrów `IFO_*` (było 14).

| Parametr | Real | SITL | Dlaczego |
|---|---|---|---|
| `IFO_EDF_TRIM` | **0.6** **[pin]** (29.12; było 0.4, a do 19.12 0.2) | 0.2 (było 0.7) | Stała baza bocznych EDF-ów przez cały lot = **autorytet tiltu** (moment roll/pitch ~ r·sin δ·(F1+F2)), czyli fizyczne wzmocnienie pętli roll/pitch. Siła boczna = różnica w parze wokół niego. Real 0.2 (~1215 µs) = serwa bez autorytetu (logi 15.12, 19.12). **Trym 0.4 podwaja wzmocnienie pętli względem 0.2** – przy drganiach obniżyć `MC_*RATE_P`. |
| `IFO_EDF_CM_TH` | 0.8 **[pin]** | default 0.8 | Próg doładowania jako ułamek pełnego wychylenia serw (19.12): ciąg (ograniczony slew) rusza, zanim serwa dojdą do końca. |
| `IFO_EDF_CM_MAX` | 0.8 **[pin]** | default 0.8 | Doładowanie dla orientacji (19.12): gdy żądany moment roll/pitch przekracza `IFO_EDF_CM_TH` (0.8) pełnego wychylenia serw, wspólny ciąg pary tej osi rośnie z `IFO_EDF_TRIM` do `IFO_EDF_TRIM`·\|τ\|/`IFO_EDF_CM_TH` (serwa dalej dostają pełne τ; między 80 % a 100 % para daje do 1.25× żądanego momentu, nadwyżka nie jest raportowana jako nasycenie), obie EDF-y jednakowo (składowe boczne dalej się znoszą), do tego sufitu. Orientacja ma pierwszeństwo przed siłą boczną tej pary. Moment z doładowania nie jest raportowany jako niezaalokowany. ≤ `IFO_EDF_TRIM` = wyłączone. Narastanie ograniczone przez `CA_R2..5_SLEW` (0.5 s na pełny zakres). Model ciągu liniowy (jak `CA_ROTORn_CT`) – przy ciągu ∝ ω² doładowanie daje więcej momentu niż żądane. |
| `IFO_EDF_MIN` | 0.2 **[pin]** | 0.2 **[pin]** | Podłoga komendy bocznego EDF-a (`desaturateEdfPairs`). Gdy `IFO_EDF_TRIM − IFO_EDF_MIN` ≥ połowy typowej różnicy, suma ciągu pary jest stała (autorytet tiltu się nie zmienia przy sile bocznej). Zasada: `IFO_THR_XY_MAX` ≤ 0.8 · CT_boczny · (1 − `IFO_EDF_MIN`) (§11). |
| `IFO_CX_TMF` / `IFO_BST_TMF` | 0 / 0 (default) | 0.82 / 0.78 | Model krzywej ciągu coax / boostera jak `THR_MDL_FAC`: t = (1 − f)·u + f·u². CT = Fz przy pełnej komendzie. Dla ω = w0 + (w1 − w0)·u i ciągu ∝ ω²: f = (w1 − w0)/(w1 + w0) (gz: 900/1100, 875/1125). **Bez modelu yaw kosztował do 1 m wysokości** (SITL 02.12): liniowe CT zawyża Fz coax przy małej komendzie (2–4×) i zaniża nachylenie boostera w zawisie (~1.5×). Z modelem: ±4 cm przy skokach yaw 180°. Real: zmierzyć krzywe (§15). |
| `IFO_COAX_EN` | 1 | 1 | 0 = para coax całkowicie wyłączona (testy bez coax): kolumny coax wyzerowane, oba silniki zatrzymane (wyjście = `PWM_MAIN_DIS1/2`), **brak sterowania yaw** – `mc_rate_control` zamraża integrator yaw. Fz zostaje na boosterze. Test silników QGC/`actuator_test` nadal kręci coax. Zmieniać tylko na ziemi; booster przy rozkręcaniu obraca drona (log 02.12: ~10°/s). |

**Usunięte w v3 (02.12.2026).** Zapisana na płycie wartość jest ignorowana (parametr nie istnieje).

* `IFO_TILT_HOVER` – brak punktu linearyzacji; serwo 0° = osie EDF poziomo = PWM 1500, stała.
* `IFO_CA_LIN_TAU` – brak pętli algebraicznej (macierz stała), filtr zbędny.
* `IFO_EDF_GAIN`, `IFO_TILT_GAIN` – wzmocnienia po alokacji; autorytet reguluje `CA_SV_TL*_MAXA` i `IFO_EDF_TRIM`.
* `IFO_TILT_THR_W` – serwa nie są skalowane ciągiem EDF (moment 1.0 = pełny kąt MAXA).
* `IFO_EDF_SLEW` – zastąpiony stockowym `CA_R2_SLEW..CA_R5_SLEW` = 0.5 s (real 4072).
* `IFO_CA_PAIR` – odsaturowanie par EDF zawsze włączone.
* `IFO_BST_ROTOR` – booster wykrywany automatycznie (pierwszy rotor ≥ 2 bez serwa).
* `IFO_DEVEL` – tryb deweloperski usunięty razem z `desaturateCoaxIdleBooster`; zawsze tryb boostera.
* `IFO_BST_RATIO` – (usunięty już 02.12, stara architektura g · średnia coax).
* `IFO_TKO_SPEED` (`ifo_pos_control`) – nigdy nie był czytany.

## 5. Wyjścia PWM (tylko real)

Trzy równoległe numeracje: `CA_ROTOR2` = funkcja 103 = „Motor 3” w QGC. „side N” = ramię serwa `CA_SV_TL<N>`.

| Wyjście | Funkcja | Element |
|---|---|---|
| S1 / S2 | 101 / 102 | coax góra / dół |
| S3 / S4 / S5 / S6 | 105 / 103 / 104 / 106 | EDF tył / przód / prawy / lewy (jak na płycie od 19.12; wcześniej 106 / 104 / 105 / 103) |
| S7 | 107 | booster: 4× EDF w górę, Y-kabel (sygnał + GND do 4 ESC, +5 V BEC tylko z jednego) |
| S8 | 0 **[pin]** | wolne |
| S9 / S10 / S11 / S12 | 202 / 203 / 204 / 201 | tilt prawy / tył / lewy / przód |

| Parametr | Wartość | Dlaczego |
|---|---|---|
| `PWM_MAIN_FUNC1..12` | jw. | **Fizyczne okablowanie** po przelutowaniu 02.09. Regresowało 2× przez „porządkowanie” na S3–S6, gdy EDF-y były jeszcze na S5–S8. Od 19.12 kolejność na S3–S6 to 105/103/104/106 (stan płyty, zgodny z logami) – nie cofać. 01.09: FUNC6 był duplikatem 103, a 105 nie było nigdzie (podwójny ciąg z przodu, zero z tyłu). S7 = 107 (booster). FUNC8 = 0 jawnie, bo kiedyś niosło EDF-a. **S7 dzieli TIM4 z S8–S10** (S9/S10 = serwa tilt) ⇒ grupa tylko PWM 400 Hz, **bez DShot** na boosterze. |
| `PWM_MAIN_MIN1..7` | 1020 | Uzbrojony idle: ESC uzbrojony, śmigła stoją (próg startu ESC ~1050). EDF-y i tak dostają `IFO_EDF_TRIM` po uzbrojeniu. MIN7 1020 = booster, idle po uzbrojeniu. |
| `PWM_MAIN_CENT9..12`, `PWM_MAIN_DIS9..12` | 1500 | Serwo: środek = 0° = rozbrojone, rampa uzbrajania bez skoku. Odwrócone cięgło poprawiać reverse'em, nie przesuwaniem środka. |
| *(usunięte)* `PWM_MAIN_MAX1..6/9..12`, `DIS1..6`, `MIN9..12` | 2000 / 1000 / 1000 | Równe defaultom PX4 – zakres 1000..2000 µs. |

## 6. RC (CRSF), uzbrajanie, tryby

| Parametr | Real | SITL | Dlaczego |
|---|---|---|---|
| `crsf_rc start -d /dev/ttyS4` (w `rc.ifodrone_apps`) | ✔ | – | Odbiornik siedzi na **dedykowanych padach RC** (`RC_SERIAL_PORT "/dev/ttyS4"`). Płyta buduje `crsf_rc`, nie `rc_input`. |
| `RC_CRSF_PRT_CFG` | **nieustawiony** (0) | – | Enum zna tylko Disabled/GPS1/TEL1..4, ttyS4 nie ma etykiety. Ustawienie na TEL3 (103) dało jednocześnie „no manual control input” i zabity backpack MAVLink. Linia zniknęła też raz przy edycji (02.09). **Nigdy TELx.** |
| `COM_RC_IN_MODE` | 2 | 0 | Real: RC lub MAVLink z fallbackiem. SITL: obejście (patrz §13). |
| `RC_CHAN_CNT`, `RC_MAP_ROLL/PITCH/THROTTLE/YAW` | 16, 1/2/3/4 | – | Defaulty = 0 = nieprzypisane ⇒ po resecie radio całkowicie martwe. |
| `RC_MAP_FLTMODE`, `COM_FLTMODE1..6` | 7; wszystkie 8 | – | Tylko Stabilized (29.12). Log 35: przełącznik wyszedł ze Stabilized w trakcie wywrotki i rozbrojenie zostało odrzucone. |
| `RC_MAP_ARM_SW` | 5 | – | Uzbrajanie przełącznikiem. |
| `COM_ARM_SWISBTN` | 0 **[pin]** | – | Przełącznik, nie przycisk chwilowy. Nie jest na keep-liście resetu. |
| `MAN_ARM_GESTURE` | 0 | – | Po resecie wraca do 1 = uzbrajanie gestem drążków. |
| *(usunięte 10.11)* `RC1..8_MIN/TRIM/MAX` | – | – | Kalibracja radia należy do płyty (QGC → `param set`), nie do airframe'u. `RC*` jest na keep-liście resetu z `rcS`, więc przeżywa zmianę `SYS_PARAM_VER`. **Ginie** przy ręcznym `param reset_all` bez argumentów i przy wymianie płyty – wtedy radio ma defaulty 1000/1500/2000 i trzeba **przekalibrować w QGC przed lotem** (szczególnie `RC3_TRIM`: gaz ma trim na dole, 994, a default 1500 dałby środek drążka = zero gazu). Wartości z działającej płyty (log 01.09) dla porównania: RC1/2 989/1500/2012, RC3 994/994/2012, RC4 989/1500/2010, RC5..8 999/1499/2000. |

## 7. Porty szeregowe / MAVLink (tylko real)

Wszystkie wpisy zostają (także równe defaultom) – to pełny kontrakt portów, a `SER_*`/`MAV_*` giną przy `reset_all`.

| Parametr | Wartość | Dlaczego |
|---|---|---|
| `MAV_1_CONFIG`, `MAV_1_MODE`, `MAV_1_RADIO_CTL`, `MAV_1_FLOW_CTRL`, `SER_TEL1_BAUD` | 101, 0, 1, 2, 57600 | Radio SiK na TEL1, profil GCS (Normal). |
| `SER_TEL3_BAUD`, `MAV_0_CONFIG`, `MAV_0_MODE`, `MAV_0_FLOW_CTRL`, `MAV_0_RADIO_CTL`, `MAV_0_FORWARD`, `MAV_0_RATE` | 460800, 103, 0, 2, 1, 1, 9600 | **TEL3 = backpack telemetrii MAVLink**, nie odbiornik RC. Reset przywracał 57600 ⇒ ELRS milkł. Wartości z logu działającej płyty. |

## 8. Sensory / estymator (tylko real)

Wartości poniżej są przypięte **[pin]**, także te równe defaultom firmware'u: dron latał wcześniej
z GPS/kompasem na DroneCAN, a jeszcze wcześniej bez magnetometru, i płyty z tymi zapisanymi wartościami gubiły kurs/GPS. Od 08.12 są tu też ustawienia montażu płyty i IMU, które dotąd istniały tylko na płycie.

| Parametr | Wartość | Dlaczego |
|---|---|---|
| `UAVCAN_ENABLE` | 0 | GPS i kompas nie są na CAN (płyta V4, od ~24.07). |
| `GPS_1_CONFIG`, `SER_GPS1_BAUD`, `GPS_1_PROTOCOL` | 201, 0 (auto), 1 (u-blox) | GPS na UART TX2/RX2 = GPS1 = ttyS1. |
| `SYS_HAS_MAG`, `EKF2_MAG_TYPE`, `EKF2_MAG_CHECK`, `SENS_MAG_MODE` | **0**, 0, 1, 1 | **Kompas wyłączony (08.12).** QMC5883L @0x0d na I2C1 startuje w `rc.board_sensors`, ale ostatnie dane dał 03.09.2026: żaden późniejszy log nie ma `sensor_mag`, a płyta od tego dnia lata z `SYS_HAS_MAG 0`. Airframe miał 1, więc po resecie parametrów uzbrojenie byłoby zablokowane („compass missing”). Gdy kompas zacznie działać: 1 + kalibracja kompasu. |
| `SENS_BOARD_ROT` | 2 (Yaw 90°) | Montaż płyty od 24.11.2026 (wcześniej 0). Był tylko na płycie – każdy reset parametrów go kasował. **Zła wartość = zła orientacja.** |
| `EKF2_MULTI_IMU`, `SENS_IMU_MODE` | 3, 0 | Osobna instancja EKF na każdy IMU (2 na płycie); wymaga `SENS_IMU_MODE 0`. Na płycie od 09.2026, dopiero od 08.12 w airframe. |
| `IMU_GYRO_FFT_EN` | 1 | Jak na płycie od 09.2026 (`IMU_GYRO_DNF_EN` zostaje 0, więc FFT tylko liczy widmo). |
| `CBRK_SUPPLY_CHK` | 894281 | Kontrola zasilania wyłączona, jak na płycie od 09.2026 (po włączeniu sprawdzić, czy da się uzbroić). |
| `CAL_MAG0_ROT` | **nie w airframe** | Wartość z kalibracji w QGC. Kompas to instancja 0 (`CAL_MAG0_ID 527625`); stare `CAL_MAG2_ROT 6` było no-opem. Błąd kursu kosztuje ciąg (yaw robi para coax). |
| *(usunięte)* `UAVCAN_SUB_GPS 0` | – | Martwy przy `UAVCAN_ENABLE 0` (moduł uavcan nie startuje). |
| *(usunięte)* `IMU_GYRO_DNF_EN 2` | – | Patrz [ocena zmian z 08.09](#ocena-zmian-z-0809-clipping). |

## 9. Bateria (tylko real)

| Parametr | Wartość | Dlaczego |
|---|---|---|
| `BAT1_N_CELLS`, `BAT1_V_EMPTY`, `BAT1_V_CHARGED` | 6, 3.3, 4.2 | 6S Li-Po. |
| `BAT1_V_DIV`, `BAT1_A_PER_V` | nie w airframe | Default płyty 11 / 40 (`rc.board_defaults`); zmierzona kalibracja (11.0046) żyje w zapisanych parametrach. |

## 10. Attitude + rate (v3: roll/pitch różnią się tylko `MC_*_P`)

Do 01.09 real nie ustawiał **żadnego** z nich i latał na stockowych wzmocnieniach quada
(MC_YAW_P 2.8, MC_YAWRATE_I 0.1, MC_ROLL/PITCH_P 4.0, D 0.003). Przy parze coax niosącej
yaw I ciąg przewzmocniony yaw rozjeżdża parę i zjada ciąg.

| Parametr | Real | SITL | Uwagi |
|---|---|---|---|
| `MC_ROLL_P`, `MC_PITCH_P` | 2.5 | 2.5 | Czyta `ifo_att_control` (P attitude → rate sp). Niżej NIE jest bezpieczniej: 2.0 z offsetem CG = przewagą integratora, kołysanie roll 0.5 Hz do 8° (SITL 02.12). |
| `MC_YAW_P` | 1.0 (było 0.48, 29.12) | 0.48 | Tylko razem z `MC_YAWRATE_P` 0.4 – z 0.22 kołysze. |
| `MC_ROLLRATE_P/I/D`, `MC_RR_INT_LIM` | 0.7 / 0.2 / 0.0003, 0.8 | 0.7 / 0.4 / 0.0003, 0.8 | `mc_rate_control` (MUSI być startowany w `rc.ifodrone_apps` – regresja 05.08). |
| `MC_PITCHRATE_P/I/D`, `MC_PR_INT_LIM` | 0.7 / 0.2 / 0.0003, 0.8 | 0.7 / 0.4 / 0.0003, 0.8 | |
| `MC_ROLLRATE_K`, `MC_PITCHRATE_K` | 1.0 | default (1.0) | Na realu było 3 – zob. ostrzeżenie niżej. |
| `MC_YAWRATE_P/I/D`, `MC_YR_INT_LIM` | 0.4 / 0.1 / 0.0, 0.30 | 0.22 / 0.01 / 0.0, 0.30 | Real 29.12: moment reakcyjny boostera to stałe zakłócenie; stare nastawy zostawiały 15–26° błędu kursu, nowe ≤ 5° (SITL). I/D/limity równe defaultom też są przypięte – to tabela strojenia, a defaulty PX4 dla MC zmieniały się między wydaniami. |
| *(usunięte)* `MC_YAW_WEIGHT` | 0.4 | | Czyta go tylko `mc_att_control`, który na IFODRONE nie jest startowany. |

**Reguła wzmocnień (v3).** Wychylenie serwa [°] ≈ `MAXA` · `MC_*RATE_P` · (`MC_*_P` · błąd[rad] − rate).
Wzmocnienie pętli b = autorytet serw / bezwładność ≈ 7.4 rad/s² na jednostkę (SITL, trym 0.2), opóźnienie serwa
~0.15 s; tłumienie wymaga `MC_*_P` ≲ b · `MC_*RATE_P` / 2.5. Zapas wzmocnienia ~1.5× (SITL: `RATE_P` 1.0 jeszcze lata,
ale oscyluje do 8°). Strojenie na uwięzi: szybka oscylacja ~1 Hz ⇒ niżej `RATE_P`; wolne kołysanie 0.3–0.5 Hz ⇒ niżej
`RATE_I` (nie `MC_*_P`); ospała orientacja ⇒ wyżej `IFO_EDF_TRIM` (autorytet), nie wzmocnienia.

**UWAGA – stare wartości na płycie.** Na realu latano z `MC_ROLL_P` 4, `MC_ROLLRATE_P` 0.5, `RATE_K` 3 (strojone pod stary
alokator, który wychylał serwa 5–10× mniej na jednostkę). W v3 to **zdecydowanie za agresywne**
(SITL: ATT_P 4 / RATE_P 0.5 oscyluje i przewraca). `set-default` ich nie nadpisze – wymagany `param set`
([Procedura po wgraniu v3](#procedura-parametry-na-płycie-po-wgraniu-v3)).

*Historia (do 02.12.2026).* Strojenie SITL 10.11 wykazało zapas ~1.3 w pętli pitch rate; przyczyną był **model serwa w SDF**
(bezwładność linków `motor_2..5` 0.0167 ≈ 1000× za duża, tarcie złącza 1.0), nie wzmocnienia – naprawione 02.12 (§13).
Stary alokator skalował kolumny serw ciągiem EDF, stąd wzmocnienia nie przenosiły się między realem (trym 0.2) a SITL (0.7);
w v3 oba mają trym 0.2 i ten sam moment na jednostkę żądania.

## 11. Pozycja / tryby manualne (`ifo_pos_control`) i referencje ciągu

| Parametr | Real | SITL | Dlaczego |
|---|---|---|---|
| `IFO_THR_HOVER` | 0.45 **[pin]** (było 0.5) | 0.48 | SITL 02.12: booster sam niesie Fz, `hover_thrust_estimate` 0.480 = przewidziane 1.5·t(0.515) (booster 0.515, coax 0). Środek drążka gazu w Stabilized + człon hover. **Kalibracja per pojazd**, w jednostkach `vehicle_thrust_setpoint` (surowe CT): hover = 2·`CA_ROTOR0_CT`·komenda coax w zawisie = 1.2·0.496 ≈ 0.6 w gz (`hover_thrust_estimate` 0.597). SITL 0.5 → auto takeoff stał ~11 s rozkręcony na ziemi, bo brakujące 0.1 musiał nadrobić integrator Z (`IFO_VEL_Z_I` 0.2) – poprawione 10.11. Real: odczytać `hover_thrust_estimate` z logu zawisu (0.5 oznacza komendę coax ~0.42). **Real 08.12:** zawis w poziomie z logów 32–36 (02.12) = PWM boostera 1820–1940 µs, mediana 1921 ⇒ komenda 0.90 przy `PWM_MAIN_MIN7` 1200 ⇒ Fz 0.45 (jednostka: `CA_ROTOR6_CT` 0.5 = booster 100 %). **Zapas ciągu tylko ~10 %.** Po kolejnym locie odczytać `hover_thrust_estimate`. |
| `MPC_THR_HOVER` | 0.45 **[pin]** (było 0.5) | 0.48 | Czyta go `land_detector` (dopóki estymator hover thrust nie zbiegnie). Nieaktualna wartość = dron „wylądowany”, w Alt/Pos włączony docisk do ziemi. Trzymać równe `IFO_THR_HOVER`. |
| `IFO_THR_XY_MAX` | 0.064 **[pin]** (było 0.2) | 0.046 (było 0.072) | Twardy limit siły bocznej body-XY. **Reguła: ≤ 0.8 · CT_boczny · (1 − `IFO_EDF_MIN`)** = pojemność pary EDF. Real: 0.1·0.8·0.8 = 0.064 (0.2 było 2.5× pojemności pary 0.08 ⇒ EDF przyklejony do 1.0); SITL: 0.072·0.8·0.8 = 0.046. Domyślna wartość modułu (`ifo_pos_control_params.c`) = 0.064. |
| `IFO_THR_MAX` / `IFO_THR_MIN` | **0.5** (było 2.2) / default 0.12 | 1.0 / 0.09 | W trybie boostera pełny ciąg = `CA_ROTOR6_CT` (SITL 1.5 ⇒ 1.0 to ~2× zawis, T/W ~1.9; real od 08.12: 0.5 = `CA_ROTOR6_CT`, więcej booster nie da; przy 2.2 środek drążka i wszystko powyżej dawało 100 % boostera). **Skala jednostek Fz s = 0.72 (11.11, tylko SITL).** Z boosterem i +0.9 kg hover w starych jednostkach CT wynosił ~0.89 > `IFO_THR_MAX` 0.8, a estymator tnie hover do [0.1, 0.9] ⇒ dron nie startował. Fix: wszystkie `CA_ROTOR*_CT` ×s, coax KM ÷s, `IFO_THR_*` ×s (HOVER/MPC_THR_HOVER 0.64, MAX 1.0, MIN 0.09, XY_MAX 0.072). Dolna granica s ≥ 0.65: `CT_side·s·cos35°` musi zostać > 0.05, inaczej alokator zeruje wiersze Fx/Fy. Wynik: `hover_thrust_estimate` 0.643 vs przewidziane 0.644, coax 0.223, booster 0.446. Real zostaje na starych jednostkach do Etapu 4 (§15). |
| *(usunięte 19.12)* `IFO_STB_VD_P`, `IFO_STB_VD_TAU` | – | – | Tłumienie z akcelerometru w Stabilized usunięte razem z parametrami: w Stabilized nie ma sprzężenia od prędkości ani pozycji, Fx/Fy = tylko drążek, więc przy drążkach w środku obie EDF-y pary mają ten sam ciąg. Tłumienie zadawało Fy w fazie z przechyłem (logi realu 19.12, 27–34: drążki 0, Fy do 0.062, para 0.71/0.10). Zapisane wartości na płycie są ignorowane (nieznane parametry). |
| `IFO_VEL_MAX_XY`, `IFO_VEL_XY_P`, `IFO_POS_XY_P` | 2.0, 1.2, 0.6 | jw. | Profil „gentle translation”: każda siła boczna zaburza attitude. |
| `MPC_XY_CRUISE`, `MPC_ACC_HOR`, `MPC_ACC_HOR_MAX`, `MPC_JERK_AUTO` | 2.0, 1.0, 2.0, 2.5 | jw. | Kształtowanie trajektorii auto w `flight_mode_manager`. `MPC_JERK_AUTO` 1.0 → 2.5 (11.11): przy celu `PositionSmoothing` ogranicza prędkość do v ≈ d·J/(2A), czyli setpoint dochodzi wykładniczo z τ = 2·ACC_HOR/JERK = 2 s; „dron staje przed punktem” to był pełznący setpoint, nie regulator (dron trzymał setpoint ±5 cm). SITL 10 m: setpoint w celu po ~8 s zamiast ~15 s, peak pitch bez zmian (~6°), przestrzał ~0.15 m. Uwaga: 2.0 i 1.0 są poniżej `@min` z metadanych (3.0 / 2.0) – PX4 tego nie wymusza, QGC pokaże na czerwono. |
| `IFO_VEL_Z_P` / `IFO_VEL_Z_I` | default 1.0 / 0.2 | jw. | Wolne wznoszenie przy takeoff (vz 0.3 m/s zamiast ~1.1) nie było kwestią wzmocnień: rampa startu zaczyna limit wznoszenia od −g/`IFO_VEL_Z_P` przy dronie stojącym na ziemi, integrator Z nawijał się w dół (~1.8 m/s²) i odwijał ~P/I = 5 s. **Naprawione w kodzie** (10.11, `ifo_pos_control`: `resetIntegralZ()` przez cały stan `rampup`, auto i Altitude): oderwanie 2.2 s po starcie rampy (było 4.0 s), 90 % wysokości po 6.8 s (było 17.3 s), vz_max 1.07 m/s (było 0.31). Wzmocnienia bez zmian. |
| `MPC_YAW_MODE` | 4 | 4 | 4 = „towards waypoint (yaw first)” (**nie** „trzymaj kurs”, jak twierdził stary komentarz): w misji/goto dron najpierw obraca się w miejscu nosem do celu, dopiero potem leci – yaw (różnica coax) i siła boczna EDF nie są żądane jednocześnie. Zweryfikowane w SITL 10.11. Stały kurs = 5 (yaw fixed, powyżej `@max` 4 w metadanych). |

**Rotacja ciągu NED → body tylko kursem (od 02.12, `IfodronePositionControl::publishSetpoints`).** Wektor ciągu jest obracany do
układu body samym kursem (ramka pozioma), nie pełną orientacją. Przy pełnej orientacji boczne EDF-y natychmiast znosiły poziomą
składową boostera T·sin(tilt) – siłę boczną w fazie z przechyłem, która przez ramię EDF sprzęga się z roll/pitch (~+4.7 rad/s²
na rad tiltu w gz) ⇒ narastająca oscylacja 0.35 Hz ⇒ przewrotka (SITL 02.12); na realu jeden EDF przyklejony do 1.0 (logi 86, 31).
Przechył ciała to zadanie pętli attitude, pozostały tilt to dryf dla pętli prędkości. **Zastępuje** decyzję z 15.07 („pełne
attitude w rotacji NED→body”).

## 12. Failsafe

| Parametr | Real | SITL | Dlaczego |
|---|---|---|---|
| `FD_FAIL_R/P` | default 60° | 0 | Real **celowo** na defaulcie: przy domyślnym `CBRK_FLIGHTTERM` detektor rozbraja tylko w oknie `COM_LKDOWN_TKO` (3 s) po starcie, w locie tylko ostrzega – czyli wyłącza silniki przy przewrotce na starcie. Linia `0` była na realu 01–02.09 i zniknęła w `1ce9b8d9cc` (razem z innymi komentarzami); świadomie nie przywrócona – do potwierdzenia przez użytkownika. |

## 13. Tylko SITL

| Parametr | Wartość | Dlaczego |
|---|---|---|
| `SIM_GZ_EN` | 1 | |
| `SYS_AUTOSTART` | 49000 | Efekt uboczny: wartość = runtime default ⇒ `param save` jej nie eksportuje ⇒ przy następnym starcie posix `rcS` widzi inny SYS_AUTOSTART i robi `param reset_all`. **Każdy start SITL zaczyna od tego pliku**, bez starych zapisanych paramów. Nie usuwać, jeśli harness polega na czystym starcie. |
| `SIM_GZ_EC_FUNC/MIN/MAX1..6` | 101..106; 100/1000 coax, 350/1000 EDF | Kalibracja gz: ω = MIN + cmd·(MAX−MIN); coax wisi przy ~0.5, EDF max 6 N. Regresowało raz (crash 15.07) – sprawdzać po każdej zmianie SDF/CT. EDF MIN 350 – niski, żeby EDF-y nie rozkręcały się mocno po uzbrojeniu. Brak `SIM_GZ_EC_REV`: dolny rotor w SDF jest już `cw`, zgodnie z `CA_ROTOR1_KM −0.4`. |
| `SIM_GZ_EC_FUNC7/MIN7/MAX7` | 107; 125/1000 | Booster. ω = 125 + 875·u ⇒ 23.2 N @ 1.0, 7.4 N @ 0.5 na EDF (krzywa QX-64, `motorConstant 2.325e-05`). Model (`models/ifodrone/model.sdf`, fork submodułu): 4 linki `booster_0..3`, wszystkie pluginy `motorNumber 6` (= Y-kabel), `momentConstant 0`, śmigła niebieskie = CCW (0/2), czarne = CW (1/3). `base_link` 2.0 → 2.8 kg, ixx/iyy 0.03 → 0.177, izz 0.05 → 0.343 (inercja roll/pitch ~6× większa – tak samo na realu). Oś jointów w ENU = +Z (w górę) – po zmianie SDF sprawdzić kierunek (zawis: booster ~0.52, coax 0). |
| `SIM_GZ_SV_FUNC/MINA/MAXA/MIN/DIS/MAX1..4` | 201..204; ±60 (od 02.12; było ±35); 1000/1500/2000 | Zmieniać RAZEM z `CA_SV_TL*_MINA/MAXA` (jak real). |
| Model SDF (submoduł `Tools/simulation/gz`, `models/ifodrone/model.sdf`, **niezacommitowane**) | linki tiltu `motor_2..5`: inercja 0.0167 → 0.001; tarcie złącza tiltu 1.0 → 0.25 | Poprawka 02.12: stare wartości (inercja ~1000× za duża, martwa strefa serwa) dawały sufit wzmocnienia rate i oscylację 0.5–0.8 Hz. Bez niej gain-ow v3 (§10) nie stosować. |
| `COM_RC_IN_MODE 0`, `COM_RCL_EXCEPT 4`, `NAV_RCL_ACT 0`, `FD_ACT_EN 0`, `FD_ESCS_EN 0`, `FD_FAIL_R/P 0` | | **Obejścia bezpieczeństwa SITL – nigdy na real.** |
| `CBRK_SUPPLY_CHK 894281` | | Wspólne z realem (§8). |
| *(usunięte)* `SYS_AUTOCONFIG 1` | | No-op: posix `rcS` sprawdza go PRZED airframe'em, a `set-default` nie jest eksportowany. |
| *(usunięte)* `MPC_THR_MAX 30.0` | | Czytają go tylko `mc_att_control`/`mc_pos_control` – nie startowane. Wartość i tak poza zakresem [0, 1]. |
| `MPC_MANTHR_MIN` | 0.13 (29.12) | Czyta go land detector: w Stabilized „landed” tylko gdy Fz ≤ `MPC_MANTHR_MIN` + 0.01. Musi być ≥ `IFO_THR_MIN` (0.12), inaczej integratory nabijają się na ziemi. Skutek uboczny: działa auto-rozbrojenie (10 s bez startu, 2 s po lądowaniu). |
| *(usunięte)* `COM_ARM_WO_GPS 1`, `NAV_DLL_ACT 0`, `SIM_GZ_EC_DIS1..6 0`, `SIM_GZ_EC_REV 0` | | Defaulty. |
| *(usunięte)* `FD_ACT_MOT_THR 0.0` | | Martwy przy `FD_ACT_EN 0`. |

## 14. `rc.ifodrone_defaults` i `rc.ifodrone_apps`

* `rc.ifodrone_defaults` = odpowiednik `rc.mc_defaults` (który dla `VEHICLE_TYPE ifodrone` się nie ładuje):
  `MAV_TYPE 2`, `IMU_GYRO_RATEMAX 800`, `NAV_ACC_RAD 2`, `RTL_RETURN_ALT 30`, `RTL_DESCEND_ALT 10`.
  **Celowo bez `SYS_AUTOSTART`/`SYS_AUTOCONFIG`** – 49000 tutaj + `SYS_AUTOCONFIG 1` w 4072 zrobiły z
  realnej płyty konfigurację samoniszczącą się (01.09).
* `rc.ifodrone_apps`: `crsf_rc` (ttyS4) → `control_allocator` → `ifo_pos_control` → `ifo_att_control` →
  **`mc_rate_control`** (wymagany: `ifo_att_control` emituje tylko rate sp) → `mc_hover_thrust_estimator`
  → `flight_mode_manager` → `land_detector multicopter`.

---

## Rozbieżności real vs SITL

| Parametr | Real | SITL | Decyzja |
|---|---|---|---|
| `IFO_EDF_TRIM` | 0.6 | 0.2 | Rozjechane od 19.12 (real wymaga większego autorytetu). 02.12 było wspólne 0.2. Fizyczne wzmocnienie pętli roll/pitch jest teraz takie samo; SITL z trymem 0.2 przechodzi pełną misję (roll ≤ 1.5°, pitch ≤ 4°). |
| `CA_SV_TL*_MINA/MAXA` | ±60 | ±60 | **Ujednolicone 02.12** (było ±35 w SITL). Real: zmierzyć kąt przy 1000/2000 µs na stole. |
| `MC_ROLL_P`, `MC_PITCH_P` | 2.5 | 2.5 | Ujednolicone 02.12 (jedyny zestaw, który przeszedł SITL nominalnie i z offsetem CG); reszta `MC_*RATE_*` identyczna poza `I` (real 0.2 przy trymie 0.6) i yaw (§10). |
| `IFO_THR_XY_MAX` | 0.064 | 0.046 | Ta sama reguła ≤ 0.8 · CT_boczny · (1 − `IFO_EDF_MIN`), różnica tylko z CT (0.1 vs 0.072). |
| `CA_ROTOR0..6_CT`, `CA_ROTOR0/1_KM`, `IFO_THR_*`, `MPC_THR_HOVER`, `IFO_*_TMF` | 0.6/0.1/0.5, KM 0.4, hover 0.45, `IFO_THR_MAX` 0.5, TMF 0 | side CT ×0.72 (0.072); coax/booster = Fz przy pełnej komendzie z modelem ciągu (0.616/1.5, TMF 0.82/0.78), KM 0.71; hover 0.48 (02.12) | **Skala Fz s = 0.72 tylko w SITL**, do kalibracji realu w Etapie 4 (§11, §15). Nie przenosić 1:1 w żadną stronę. |
| `IFO_EDF_MIN` | 0.2 | 0.2 | Jednakowe, przypięte. |
| `COM_RC_IN_MODE`, `COM_RCL_EXCEPT`, `NAV_RCL_ACT`, `FD_*` | default / 2 | obejścia | Celowe. Nie przenosić. (`CBRK_SUPPLY_CHK` 894281 jest od 08.12 po obu stronach.) |
| `RC_*`, `COM_FLTMODE*`, `COM_ARM_SWISBTN`, `MAN_ARM_GESTURE`, `MAV_*`, `SER_*`, `GPS_*`, sensory, `BAT1_*`, `PWM_*` | ✔ | – | Sprzęt. |
| `SIM_GZ_*`, `SIM_GZ_EN`, `SYS_AUTOSTART` | – | ✔ | Symulator. |
| Ujednolicone 10.11 | | | `MC_AIRMODE` (SITL 1→0), `CA_ROTOR0/1_PZ` (no-op), `IFO_STB_VD_TAU 2.0` dodany do SITL; `IFO_THR_HOVER`/`MPC_THR_HOVER` SITL 0.5→0.6 (kalibracja z `hover_thrust_estimate`). |

## Problemy otwarte

1. **Znak `CA_ROTOR2..5_PZ` i niealokowany moment PZ.** SDF (ENU, z w górę) ma EDF-y na z = +0.045, czyli **nad** CoM; w FRD
   to PZ = **−0.045**, a obie konfiguracje mają +0.045. W v3 wiersze roll/pitch/yaw kolumn Fx/Fy są **wyzerowane**: moment
   dźwigni PZ od siły bocznej (τ_pitch = PZ·Fx) nie jest alokowany i jest zakłóceniem dla integratora rate – znak nie wpływa już
   na alokację, ale wpływa na wielkość zakłócenia. Na realu zmierzyć, czy oś ciągu EDF jest nad czy pod CoM.
2. *(nieaktualne od 19.12 – tłumienie w Stabilized usunięte)* **Ogranicznik `_vel_damp_body` (commit e6e3642) = `IFO_VEL_MAX_XY`.** Maksymalne żądanie tłumienia
   to `IFO_STB_VD_P · IFO_VEL_MAX_XY` = 1.5 · 2 = 3.0 m/s², a cały autorytet boczny to
   `IFO_THR_XY_MAX · g / IFO_THR_HOVER` = 1.26 m/s² (real, 0.064) / 0.94 m/s² (SITL, 0.046, hover 0.48). Zaklamana estymata
   może więc nadal żądać całego autorytetu bocznego (3.0 > 1.26). Zmiana w `src/` (limit liczony z autorytetu) – poza zakresem.
3. `MPC_XY_CRUISE 2.0` / `MPC_ACC_HOR 1.0` poniżej `@min` z metadanych.
4. `rc.board_sensors`: `qmc5883l -X start -a 13` – opcje PO verbie `start` są ignorowane; ratuje to, że
   default adres i tak 0x0d. Poprawnie: `qmc5883l -X -a 13 start`.
5. **Booster – kalibracja realu (Etap 4) czeka na dane/loty.** `CA_ROTOR6_CT 0.5` to placeholder, jednostki Fz niezeskalowane
   (`IFO_DEVEL` nie istnieje – real zawsze w trybie boostera). Procedura: [§15](#15-booster-pionowy-4-edf).
6. **Stabilize + pełny drążek yaw ⇒ wznoszenie do ~1.7 m/s** (stara architektura g·średnia, SITL): ciąg coax ∝ ω²,
   więc różnica przy niskiej średniej dokładała ~44 % ciągu coax. Od 02.12 nieaktualne co do mechanizmu: coax
   = tylko yaw, jego Fz jest odejmowany od boostera z modelem ciągu (`IFO_*_TMF`), w Pos skoki yaw 180° ±4 cm.
   **Niesprawdzone w Stabilize pełnym drążkiem yaw** – do potwierdzenia.
7. **Asymetria boostera a `MC_RR/PR_INT_LIM`.** Test SITL (stara architektura, limit 0.5): jeden EDF −5 % ⇒ stabilne, serwa ~±0.08,
   integratory rate ~0.15 = 30 % limitu, roll/pitch ±1.3°. Asymetria ~15 % wyczerpie limit integratora (v3: limit 0.8;
   z przesunięciem CoM x 1.5 cm / y 1 cm serwa do 0.88 trzymane integratorem, |roll/pitch| ≤ 3.1°).
8. **Awaria jednego EDF-a boostera jest nieodzyskiwalna.** Moment kilka Nm na 0.6 m vs ~1 Nm autorytetu
   tiltów; jeden sygnał = brak redundancji (świadoma decyzja). CG musi leżeć na centroidzie boostera
   (1 cm ≈ 0.25 Nm stałego momentu).
9. **Próg startu bocznych EDF-ów (real).** Sprawdzić, od jakiego PWM boczne EDF-y naprawdę ruszają. Booster startuje od ~1310 µs;
   jeśli boczne zachowują się tak samo, `IFO_EDF_TRIM` 0.1–0.2 przy `PWM_MAIN_MIN3..6` = 1020 oznacza EDF stojący = **zerowy
   autorytet serw** (roll/pitch bez skutku mimo poprawnej alokacji).
10. **Do zmierzenia na realu:** krzywa ciągu bocznego EDF-a na wadze; położenie CoM względem osi serw; czy linia ciągu bocznego EDF-a
    leży nad czy pod CoM (pkt 1); kąt serwa przy 1000/2000 µs (§3).

---

## Pułapki

1. **`param set-default` NIE nadpisuje zapisanych wartości.** Ustawia tylko *default*. Każdy param
   kiedykolwiek zapisany na płycie (QGC, `param set`, import pliku) wygrywa z airframe'em. Poprawka w
   pliku + flash ≠ poprawka na płycie. 01.09 po naprawie `SYS_AUTOSTART` zostało 19 starych
   parametrów (m.in. `CA_METHOD 2`, `CA_ROTOR0_KM −0.4`, `IFO_TILT_HOVER −45`, `PWM_MAIN_FUNC6 103`
   jako duplikat, FUNC7/8 = 0). Wniosek: usunięcie linii równej defaultowi niczego na płycie nie zmienia
   – ani nie psuje, ani nie naprawia.
2. **`param reset_all <wzorce>` – argumenty to lista TRZYMANYCH.** `rcS` woła
   `param reset_all SYS_AUTOSTART SYS_PARAM_VER RC* CAL_* COM_FLTMODE* LND_FLIGHT* TC_* COM_FLIGHT*`.
   Przeżywa: `RC*` (z `RC_MAP_*`, `RC_CRSF_PRT_CFG`, kalibracją), `CAL_*`, `COM_FLTMODE*`.
   Ginie: `SER_*`, `MAV_*`, `COM_RC_IN_MODE`, `COM_ARM_SWISBTN`, `MAN_ARM_GESTURE`, `EKF2_*`,
   `SYS_HAS_MAG`, `SENS_*`, całe `CA_*` i `PWM_MAIN_*`. Jedynym „keep” jest airframe. **Nie używać
   ręcznego `param reset_all` do naprawy** – bez argumentów kasuje WSZYSTKO, łącznie z kalibracjami
   IMU/kompasu/RC (`CAL_*`/`RC*` przeżywają tylko reset wołany z `rcS` z keep-listą). Naprawiać
   punktowo: `param set` albo `param reset <NAZWA>`.
3. **Duplikaty: wygrywa ostatnia linia.** `set-default` nadpisuje bieżący default, więc druga linia
   tego samego parametru po cichu unieważnia pierwszą (SITL: `IFO_THR_XY_MAX 0.2` → `0.1`).
4. **`param save` nie eksportuje wartości równych runtime defaultowi.** Stąd trik z `SYS_AUTOSTART`
   w SITL (reset przy każdym starcie). Z kolei `param show-for-airframe` wypisuje każdy parametr
   z wartością ustawioną przez użytkownika (zapisaną na płycie), bez `RC*`/`CAL_*` – czyli
   kandydatów do nadpisania airframe'u.
5. **`CA_METHOD` musi być 0** (§1). Alokator nie zgłasza błędu – ciąg po prostu nie słucha drążka.
6. *(usunięte w v3)* Pułapki mechanizmów, których już nie ma, w skrócie: `IFO_CA_LIN_TAU` nigdy 0 (pętla algebraiczna), `IFO_EDF_GAIN`/`IFO_TILT_GAIN` przycinane do [0, 1], zerowanie słabych wierszy roll/pitch (|B| < 0.05) i `normalize_rpy`, efekt uboczny przeliczania macierzy co cykl. Historia: v3 ma stałą macierz i wpisy 0.5.
7. **`RC_CRSF_PRT_CFG` nigdy na TELx** (§6). Brak/zła wartość jest całkowicie cicha: płyta się uzbraja,
   telemetria działa, drążki nic nie robią. Po każdej edycji sekcji RC/SERIAL: `grep crsf_rc rc.ifodrone_apps`.
8. **`PWM_MAIN_FUNC*` = fizyczne kable.** Nie „porządkować”. Sprawdzić duplikaty funkcji i funkcje
   nieprzypisane (`103..107`, `201..204` – każda dokładnie raz).
9. **Parametr może być martwy, bo moduł nie startuje.** `mc_att_control`/`mc_pos_control` nie są
   uruchamiane ⇒ `MC_YAW_WEIGHT`, `MPC_THR_MAX`, `MPC_MANTHR_MIN` (poza land detectorem) nic nie robią.
   `IMU_GYRO_DNF_EN 2` bez `IMU_GYRO_FFT_EN 1` nic nie robi (`gyro_fft` nie startuje).
10. **Real nie dziedziczy po SITL.** Każde „działa w sim, nie na realu” zaczynać od diffu paramów, nie od kodu.
11. *(historia, architektura do 01.12)* **Booster jako zwykły 7. rotor = brak gałki podziału Fz.** Pseudo-inwersja dzieli komendy ∝ CT (ciąg ∝ CT²),
    udział stały (~73 % przy CT_b 1.4). Dlatego `IFO_BST_RATIO` (g) i kolumna boostera wsunięta w coax.
12. *(historia)* **g ↑ ⇒ zapas yaw ↓.** Yaw tylko z różnicy coax, |d| ≤ średnia coax. Przy g = 2 coax wisi na ~0.22 (było
    ~0.5 SITL / ~0.42 real). SITL: skok yaw 90° zużył 0.11 z 0.22.
13. *(historia, tryb `IFO_DEVEL 1` usunięty w v3)* **Yaw → Fz przez przycięte średnie coax ×g (naprawione 11.11, nie cofać).** Booster podążał za średnią
    *indywidualnie przyciętych* komend coax: pełny drążek yaw wpychał dolny coax poniżej 0, przycięcie
    podnosiło średnią, ×g ⇒ ~2 g wznoszenia, ucieczka w Stabilize > 30 m. Teraz para coax jest odsaturowana
    **z zachowaniem średniej** (m ∈ [0,1], |d| ≤ min(m, 1−m)), booster liczony z m. Nigdy „clip, potem średnia”.
    Pos/Alt przy pełnym yaw: ±0.3–0.4 m.
14. **Jednostki Fz i hover > 0.7 ⇒ przeskalować.** Fz w surowych CT (skala 1); hover > 0.7 przy `IFO_THR_MAX` 1.0
    i estymatorze tnącym do 0.9 = za mały T/W (dron nie startuje). Skala s (§11) z ograniczeniem **s ≥ 0.65** dotyczyła starej
    macierzy (próg słabych wierszy 0.05 dla `CT_side·s·cos35°`).
15. **`set-default` nie dociera na płytę także dla boostera** – `CA_ROTOR_COUNT 7`, `CA_ROTOR6_*`, `IFO_*_TMF`,
    `PWM_MAIN_FUNC7/MIN7` trzeba `param set` + `param save` (pułapka 1, §15). To samo dla wzmocnień v3 (§10).

## 15. Booster pionowy (4× EDF)

**Sprzęt:** 4× QX-Motor 64 mm (2370 g @ 100 %, 750 g @ 50 % ⇒ F ≈ 23.2·u^1.66 N na EDF, 93 N razem), ciąg w górę,
konfiguracja X, r = 0.605 m (= 0.535 + 0.07), pozycje (±0.428, ±0.428), CW/CCW po przekątnych. Jeden sygnał PWM
(S7) przez Y-kabel do 4 ESC (sygnał + GND do wszystkich, +5 V BEC tylko z jednego). W CA: **jeden** rotor
`CA_ROTOR6` w centroidzie (§2).

**Architektura od 02.12** (`ActuatorEffectivenessIfodrone`): **booster = Fz, coax = tylko yaw.** Booster jest wykrywany
automatycznie: pierwszy rotor o indeksie ≥ 2 bez serwa tiltu (`CA_ROTOR6_TILT 0` w obu airframe'ach). Brak takiego ⇒ ostrzeżenie,
kolumny coax zostają fizyczne (Fz + yaw). Tryb deweloperski (`IFO_DEVEL`) usunięty.

* Kolumna boostera jest fizyczna i jest w pseudo-inwersji – Fz idzie na booster (boczne EDF-y dostają tylko siłę Fx/Fy).
* Kolumny coax mają tylko moment reakcyjny (KM); siła i jej moment względem CoM są z macierzy usunięte.
  Pseudo-inwersja dzieli yaw symetrycznie (góra = −dół), `updateSetpoint()` zamienia to na **jeden silnik naraz**:
  ten, którego moment reakcyjny ma znak żądania (górny KM > 0: +yaw, dolny: −yaw), drugi stoi (komenda 0).
* Pracujący coax dokłada Fz: booster dostaje `t_b = t_b,pinv − (CT_coax/CT_b)·t_coax`. **Priorytet ciągu:**
  t_coax ≤ t_b,pinv·CT_b/CT_coax – yaw nigdy nie daje Fz ponad żądanie (przy zerowym gazie, np. na ziemi, brak yaw).
  Przy nasyconym boosterze (żądanie > `CA_ROTOR6_CT`) Fz coax pomaga.
* Model ciągu (`IFO_CX_TMF`, `IFO_BST_TMF`, jak `THR_MDL_FAC`): pseudo-inwersja liczy ułamki ciągu t, komendy
  u = t⁻¹(t). Bez niego kompensacja liniowymi CT myli się 1.5–4× (SITL: spadki wysokości do 1 m przy skokach yaw).
  Yaw staje się liniowy w żądaniu (moment reakcyjny ∝ ciąg).
* Status alokatora (`unallocated_thrust`, czyta go `mc_hover_thrust_estimator`) dostaje z powrotem Fz coax i
  korektę modelu ciągu (`getUnallocatedControl()`), więc estymator zawisu widzi fizyczny ciąg.

Do 01.12: booster podążał za średnią coax (`u_boost = g·mean`, `IFO_BST_RATIO`), kolumna boostera wsunięta w coax
(pułapki 11–13, `plan.md`).

**Stan:** SITL 49000 zweryfikowany 02.12 (start, zawis, skoki yaw ±90°/180°, lądowanie):
zawis booster 0.515 / coax 0, `hover_thrust_estimate` 0.480; przy skokach yaw coax do 0.32, nigdy oba naraz,
wysokość ±4 cm, yaw 180° w ~7 s (przeregulowanie 7–8°). Misja v3 (start, zawis, reposition 5 m N i z powrotem + yaw 90°,
4 m E, lądowanie): roll max 1.5°, pitch max 4.0° (p95 0.4° / 2.1°), start ≤ 0.1°. Real 4072: kalibracja jednostek Fz
(`CA_ROTOR6_CT` placeholder 0.5) czeka na Etap 4.

**Procedura realu – strojenie na żywo (booster = Fz):**

*Zasady.* Parametr zmieniony w QGC albo `param set` działa od razu, bez rebootu (wyjątki: `CA_ROTOR_COUNT`, `CA_AIRFRAME`,
`PWM_MAIN_FUNC*`, `SDLOG_PROFILE`). **Tylko na ziemi, rozbrojony:** `CA_ROTOR*_CT`, `IFO_*_TMF`, `IFO_THR_HOVER`,
`IFO_THR_MAX` – przesuwają jednostki Fz albo komendę boostera, w locie to skok ciągu. W zawisie wolno małymi krokami:
`CA_ROTOR0/1_KM`, `MC_YAWRATE_*`. PX4 sam zapisuje zmiany na płycie, a zapisane wygrywają z airframe'em (pułapka 1) –
wartości końcowe przepisać do `4072_ifodrone`. Na czas strojenia `SDLOG_PROFILE 17` (= 1 + 16: silniki i setpointy w pełnej
częstotliwości zamiast 10 Hz), reboot. Podgląd na żywo w MAVLink Console: `listener actuator_motors -n 1` (`control[0]`/`[1]`
coax, `control[6]` booster), `listener vehicle_thrust_setpoint -n 1`, `listener hover_thrust_estimate -n 1`. Po każdym locie:
`python3 Tools/ifodrone/booster_tune.py <log.ulg>` (parametry, łańcuch ciągu, zawis, współczynnik k dla yaw).

*Dane z logu* (wszystkie w domyślnym profilu):

| Temat.pole | Po co |
|---|---|
| `manual_control_setpoint.throttle` | Czy drążek dochodzi do +1 (kalibracja RC). |
| `vehicle_thrust_setpoint.xyz[2]` | Żądane Fz (ujemne = w górę). W Stabilize = drążek: dół `IFO_THR_MIN`, środek `IFO_THR_HOVER`, góra `IFO_THR_MAX`. W Alt/Pos – odpowiedź regulatora wysokości (rośnie ⇒ dron „brakuje ciągu”). |
| `actuator_motors.control[6]` / `[0]`, `[1]` | Komenda boostera (1.0 = pełny) / coax (przy braku yaw 0). |
| `actuator_outputs.output[6]` | PWM S7 (µs) – czy dochodzi do `PWM_MAIN_MAX7`. |
| `control_allocator_status.unallocated_thrust[2]`, `unallocated_torque[2]`, `actuator_saturation[6]` | Booster w nasyceniu / niezrealizowany yaw. |
| `hover_thrust_estimate.hover_thrust`, `valid`, `hover_thrust_var` | Punkt zawisu w jednostkach Fz ⇒ `IFO_THR_HOVER`, `MPC_THR_HOVER`. |
| `vehicle_local_position.z`, `vz` | Wysokość przy manewrach yaw. |
| `vehicle_land_detected.landed`, `ground_contact`, `maybe_landed` | Moment oderwania; blokada startu w Alt/Pos. |
| `battery_status.voltage_v` | Spadek napięcia przy pełnym boosterze. |

1. **Stół – krzywe ciągu (bez tego nie ufać kompensacji yaw).** Dron przykręcony do ciężkiej podstawy na wadze
   (podstawa + dron > ~12 kg, booster daje do ~9.5 kg), pełna bateria. Ciąg F(u) = (odczyt przy 0 − odczyt przy u)·9.81 N
   dla u = 0, 0.2, 0.4, 0.6, 0.8, 1.0: booster `actuator_test set -m 7 -v <u> -t 3`, górny coax `-m 1`, dolny `-m 2`
   (każdy osobno – w locie też pracuje zawsze tylko jeden). Dla każdego: ΔF(u) = F(u) − F(0), t = ΔF(u)/ΔF(1),
   **f = Σ(t − u)(u² − u) / Σ(u² − u)²** ⇒ `IFO_BST_TMF`, `IFO_CX_TMF` (górny i dolny – średnia). Jeśli EDF-y ruszają
   dopiero od jakiejś komendy (booster ~1314 µs), najpierw `PWM_MAIN_MIN7` = PWM startu, potem pomiar – martwa strefa
   zawyża f i robi dziurę na dole gazu.
2. **Jednostki i wartości startowe (na ziemi).** W = masa startowa · 9.81 N. Jednostka U = W/0.5 (zawis ≈ 0.5, więc
   `IFO_THR_HOVER` = `MPC_THR_HOVER` = 0.5 zostają). `CA_ROTOR6_CT` = 0.5·ΔF_b(1)/W; `CA_ROTOR0_CT`, `CA_ROTOR1_CT` =
   0.5·ΔF_coax(1)/W (każdy swój); `CA_ROTOR0_KM` = +0.24/`CA_ROTOR0_CT`, `CA_ROTOR1_KM` = −0.24/`CA_ROTOR1_CT` (wiersz yaw
   0.24 jak dziś 1.6·0.15; znaki: górny +, dolny −, nigdy nie odwracać); `IFO_THR_MAX` = `CA_ROTOR6_CT` (pełny drążek =
   pełny booster). **Warunek startu: `CA_ROTOR6_CT` ≥ 0.7** (T/W boostera ≥ 1.4); poniżej 0.55 booster sam nie uniesie
   drona – najpierw odchudzić. `CT_side` zostaje 0.1, chyba że znasz ciąg EDF-a bocznego: F_side(1)/U (musi być > 0.05).
3. **Pierwsze uniesienie – uwięź, Stabilize** (Fz = drążek wprost, bez logiki startu i detektora lądowania). Powoli gaz.
   Oczekiwane oderwanie przy drążku ~środek (Fz ≈ `IFO_THR_HOVER`); coax stoją, dopóki nie ruszasz yaw. Oderwanie
   wyraźnie poniżej środka – booster mocniejszy niż model, w porządku (krok 4 to skoryguje). Oderwanie dopiero przy
   górze albo wcale – tabela „Dron się nie unosi” niżej.
4. **Zawis – Alt, 1–2 m, 20–30 s bez drążków.** Z logu `hover_thrust_estimate` (valid, odchylenie < 0.02) = h. Wylądować,
   `IFO_THR_HOVER` = `MPC_THR_HOVER` = h (`ifo_pos_control` bierze tylko parametr, nie estymator; detektor lądowania
   bierze `MPC_THR_HOVER`, dopóki estymator nie zbiegnie). h > 0.75·`CA_ROTOR6_CT` = za mały zapas na wznoszenie.
5. **Kompensacja yaw – Alt/Pos, 2 m.** Pełny drążek yaw ~2 s w lewo, 5 s przerwy, ~2 s w prawo, 5 s przerwy, 3×.
   Skrypt liczy dla każdego manewru k = 1 − ΔFz_sp / Fz_coax,model (ile ciągu coax jest naprawdę vs model):
   * |k − 1| ≤ 0.1 – OK.
   * k < 1 (dron opada przy yaw, regulator dodaje Fz) – model zawyża ciąg coax ⇒ `CA_ROTOR0/1_CT` ×k i `CA_ROTOR0/1_KM` ÷k
     (yaw bez zmian, zmienia się tylko kompensacja; skrypt podaje gotowe wartości). k > 1 (wznosi się) – ta sama formuła.
   * k zależy od wychylenia (małe manewry k ≪ 1, duże ≈ 1) ⇒ `IFO_CX_TMF` za małe, +0.1; odwrotnie −0.1.
   * Źle tylko w jedną stronę ⇒ CT/KM tylko tego rotora (+yaw = górny, −yaw = dolny).
6. **Dynamika yaw** (w zawisie, małymi krokami). Ospały yaw, `unallocated_torque[2]` ≠ 0 ⇒ coax w nasyceniu albo
   priorytet ciągu (za mały gaz) – |KM| ↓ (więcej coax na jednostkę żądania) lub `MC_YAWRATE_P` ↑; oscylacja – odwrotnie.

**Dron się nie unosi – od drążka do śmigła** (Stabilize, uwięź, pełny gaz; skrypt, sekcja „thrust chain”). Najważniejsze:
**`CA_ROTOR6_CT` nie daje fizycznie więcej ciągu** – zmienia tylko jednostki. Jeśli booster ma już komendę 1.0 i PWM max,
żaden parametr alokatora nie pomoże.

| Gdzie się urywa | Przyczyna | Co zmienić |
|---|---|---|
| `manual_control_setpoint.throttle` max < ~0.95 | Kalibracja RC (`RC3_MIN/MAX/TRIM`; trim gazu ma być na dole) | Przekalibrować radio w QGC. |
| Fz < `IFO_THR_MAX` przy pełnym drążku | Nie Stabilize; w Alt/Pos logika startu (wiersz niżej) | Pierwsze próby w Stabilize. |
| Fz = `IFO_THR_MAX`, booster `control[6]` < 1 | `IFO_THR_MAX` < `CA_ROTOR6_CT` (booster = t⁻¹(`IFO_THR_MAX`/`CA_ROTOR6_CT`)) | `IFO_THR_MAX` = `CA_ROTOR6_CT`. |
| Booster `control[6]` = 0 przy gazie | Brak rotora bez serwa po parze coax (ostrzeżenie „booster not found” przy starcie; `CA_ROTOR6_TILT` ≠ 0), `CA_ROTOR_COUNT` < 7 | `param show IFO_*`, `param set`, reboot przy `CA_ROTOR_COUNT`. |
| `control[6]` = 1, PWM S7 < 2000 | `PWM_MAIN_FUNC7` ≠ 107 albo `PWM_MAIN_MAX7` niski | `PWM_MAIN_FUNC7 107`, `PWM_MAIN_MAX7 2000`. |
| PWM 2000, EDF-y nie na pełnych obrotach | Endpointy ESC (ESC skalibrowane na wyższe max) | Wspólna kalibracja 4 ESC przez Y-kabel na 1000–2000 µs. |
| `battery_status.voltage_v` < 3.5 V/ogniwo przy pełnym boosterze | Spadek napięcia (ciąg ~ V²) | Bateria / pomiar na stole przy tym samym napięciu. |
| Wszystko na max, dalej nie leci | Booster fizycznie za słaby (ΔF_b(1) < W). Coax nie pomogą – w tym trybie pracują tylko dla yaw | Odchudzić; rezerwa Fz z coax przy nasyconym boosterze = zmiana w kodzie (niezrobiona). |
| Leci w Stabilize, nie startuje w Alt/Pos | Start wymaga gazu powyżej środka (deadband), potem rampa `IFO_TKO_RAMP_T`; do tego czasu ciąg trzymany nisko. Albo detektor lądowania widzi „niski ciąg” – próg `MPC_THR_MIN` + 0.3·(`MPC_THR_HOVER` − `MPC_THR_MIN`) przy za wysokim `MPC_THR_HOVER` | `MPC_THR_HOVER` = `IFO_THR_HOVER` = h z kroku 4. |
| Odrywa się dopiero przy prawie pełnym drążku / w Alt wolno nabiera wysokości | `IFO_THR_HOVER` za niski (środek drążka i feedforward Alt za słabe, nadrabia integrator Z) | `IFO_THR_HOVER` = `MPC_THR_HOVER` = h; jeśli h > 0.75·`CA_ROTOR6_CT` – za mały zapas. |

---

## Procedura: parametry na płycie po wgraniu v3

Od 08.12 airframe `4072_ifodrone` zawiera **wszystko**, czego płyta potrzebuje (łącznie z `SENS_BOARD_ROT`, konfiguracją IMU/EKF
i `CBRK_SUPPLY_CHK`, które dotąd były tylko na płycie). Zamiast listy `param set` wystarczy więc reset do defaultów airframe'u.
`set-default` nadal nie nadpisuje zapisanych wartości (pułapka 1) – dlatego reset jest konieczny: stare wzmocnienia z płyty
(ATT_P 4, RATE_P 0.5) są w v3 za agresywne.

**Reset z zachowaniem kalibracji (zalecany)** – zostają `CAL_*` (IMU, baro), `RC*` i `COM_FLTMODE*`:

```sh
param set SYS_AUTOCONFIG 1
param save
reboot
```

`SYS_AUTOCONFIG 1` = „Reset parameters to airframe defaults”; reset wykonuje `rcS` przy następnym starcie, przed wczytaniem airframe'u.
W QGC ten sam parametr powinna ustawiać opcja *Parameters → Tools → Reset to vehicle's configuration defaults* (potem restart) –
pewniejsze są komendy powyżej.

**NIE** *Reset all to firmware's defaults* (ani `param reset_all` bez argumentów): w tym firmware kasuje on także kalibrację
akcelerometru/żyroskopu i tryby lotu. Dron da się po nim skonfigurować (airframe 4072 jest defaultem płyty), ale wymaga ponownej
kalibracji czujników, a pozycja 6 przełącznika trybów zmieni się z Hold (4, na płycie) na Land (11, z airframe'u).

Co się zmieni względem stanu płyty z 02.12 (reszta zostaje bez zmian):

| Parametr | Płyta 02.12 | Po resecie | Skąd |
|---|---|---|---|
| `MC_ROLL_P`, `MC_PITCH_P` | 4 | 2.5 | v3 (§10) |
| `MC_ROLLRATE_P` / `_I`, `MC_PITCHRATE_P` / `_I` | 0.5 / 0.2 | 0.7 / 0.2 | v3, I od 29.12 |
| `MC_RR_INT_LIM`, `MC_PR_INT_LIM` | 0.5 | 0.8 | v3 |
| `IFO_THR_XY_MAX` | 0.2 | 0.064 | v3 (§11) |
| `CA_R2_SLEW`..`CA_R5_SLEW` | 0 | 0.5 | zastępują `IFO_EDF_SLEW` |
| `IFO_THR_HOVER`, `MPC_THR_HOVER` | 0.5 | 0.45 | zawis z logów 32–36 (§11) |
| `IFO_THR_MAX` | 2.5 | 0.5 | = `CA_ROTOR6_CT` (§11) |
| `IFO_EDF_TRIM`, `IFO_EDF_MIN` | 0.1 | 0.6 / 0.2 | airframe; 0.1 było ustawione na płycie wieczorem 02.12 |
| `IFO_COAX_EN` | 0 | 1 | airframe; 0 było do testów bez coax (bez yaw) |
| `PWM_MAIN_MIN7` | 1020 | 1200 | airframe; booster rusza od ~1310 µs |

Po resecie sprawdź: `param show SENS_BOARD_ROT` (2), `param show SYS_HAS_MAG` (0), `param show MC_ROLL_P` (2.5),
`param show IFO_THR_MAX` (0.5).

**Test na stole** (dron trzymany w ręku, uzbrojony przy wyłączonym boosterze albo ze śmigłami zabezpieczonymi): pochyl drona ręką ⇒
oba serwa pary dla danej osi wychylają się **symetrycznie i w stronę korekty**; przy `MC_*_P` 2.5 / `MC_*RATE_P` 0.7 ok. 2.5° serwa na
1° błędu. Brak ruchu serw przy poprawnych komendach: sprawdzić próg startu bocznych EDF-ów (Problemy otwarte, pkt 9) – ale na
stole sprawdza się tylko kierunek i symetrię serw.

---
## Procedura weryfikacji parametrów na płycie

**A. Konsola (MAVLink shell / NSH), po boocie z nowym firmware'em:**

```sh
param show SYS_AUTOSTART          # musi być 4072
param show-for-airframe           # wszystkie parametry z wartością zapisaną na płycie (bez RC*/CAL_*).
                                  # Każdy, który jest też w 4072_ifodrone z INNĄ wartością, to stara
                                  # wartość nadpisująca airframe -> param set <NAME> <wartość z airframe>
param show CA_METHOD              # 0
param show IFO_EDF_TRIM            # 0.6
param show PWM_MAIN_FUNC*         # tabela z §5, każda funkcja raz
crsf_rc status                    # running na /dev/ttyS4
mc_rate_control status            # running
```

Poprawki: `param set <NAME> <wartość>` dla każdego rozjechanego, potem `param save` i reboot.
Alternatywnie `param reset <NAME1> <NAME2> ...` (reset wybranych do defaultu = wartości z airframe po rebootcie).

**B. Z logu (`.ulg`) – porównanie z plikiem airframe:**

```python
import re, sys
from pyulog import ULog

airframe, ulg = sys.argv[1], sys.argv[2]   # 4072_ifodrone, log.ulg
want = {}
for ln in open(airframe):
    m = re.match(r'\s*param set-default\s+([A-Z0-9_]+)\s+(\S+)', ln)
    if m:
        want[m.group(1)] = float(m.group(2))

have = ULog(ulg, [], False).initial_parameters
for name, val in sorted(want.items()):
    if name not in have:
        print(f'{name:20} airframe={val:<10} BRAK W LOGU (param nie istnieje w tym firmware?)')
    elif abs(have[name] - val) > 1e-4:
        print(f'{name:20} airframe={val:<10} plyta={have[name]}')
```

Puste wyjście = płyta zgodna z airframe'em. Każda linia = `param set` na płycie. Dodatkowo sprawdzić
w logu: `CA_METHOD`, `MC_*`, `IFO_*` oraz brak niechcianych wartości dla parametrów **nieobecnych** w
airframe (np. `RC_CRSF_PRT_CFG` ≠ 0, `CA_SV*_SLEW` ≠ 0, `FD_FAIL_R/P`).

## Ocena zmian z 08.09 (clipping)

* `IFO_STB_VD_TAU 2.0` – **sensowne.** Matematyka w komentarzu się zgadza: przy τ = 10 s bias
  0.26 m/s² nasyca kanał boczny, przy 2 s potrzeba 1.31 m/s². Dodane też do SITL.
* Ogranicznik `_vel_damp_body` do `IFO_VEL_MAX_XY` w `ifo_pos_control` – **kierunek dobry, wartość za
  duża** ([Problemy otwarte](#problemy-otwarte), pkt 2).
* `IMU_GYRO_DNF_EN 2` – **nie działało i nie celowało w problem.** Bit 1 = dynamiczny notch z FFT,
  który wymaga `IMU_GYRO_FFT_EN 1` (inaczej `gyro_fft` nie startuje); nigdzie nie był ustawiony. Poza
  tym to filtr **żyroskopu**, a łańcuch z 08.09 idzie przez **akcelerometr** (`vehicle_acceleration` →
  `_vel_damp_body`). Linia usunięta. Jeśli chcesz notch FFT dla pętli rate, dodaj oba:
  `IMU_GYRO_FFT_EN 1` + `IMU_GYRO_DNF_EN 2` i sprawdź `cpuload` (już ~54 %).
* Clipping akcelerometru (5139 zdarzeń przy rozpędzaniu EDF-ów) to problem mechaniczny – izolacja
  drgań FC / wyważenie EDF-ów; parametrami się tego nie naprawi.
* (historia – `IFO_TILT_HOVER` usunięty w v3) Niezacommitowane `param set-default IFO_TILT_HOVER 0.0` pod `IFO_STB_VD_TAU` – **duplikat** linii z
  sekcji serw (ta sama wartość, więc bez skutku), łamiący regułę zapisaną kilka linii niżej („nie
  ustawiać drugi raz”). Usunięty. Jeśli celem było naprawienie −45 na płycie: `set-default` tego nie
  zrobi – `param set IFO_TILT_HOVER 0` + `param save`.
