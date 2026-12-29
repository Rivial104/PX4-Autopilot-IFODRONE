# Strojenie IFODRONE – Stabilized, yaw na coax

Zasady: **jedna zmiana naraz**, tylko na ziemi i po rozbrojeniu. Każdy start na uwięzi, z działającym kill switchem.
Po zmianie `param save`. Wartości startowe pochodzą z symulacji, nie z pomiarów.

## 1. Coax na wadze (śmigła założone, dron obciążony lub przypięty do podstawy)
1. Zważ drona: masa `m` [kg].
2. Górny silnik: `actuator_test set -m 1 -v 0.4 -t 5`. Zapisz, o ile kg spadło wskazanie wagi (`ΔF`).
3. Dolny silnik: to samo z `-m 2`.
4. Osobno dla każdego silnika: `CT = 0.45 · ΔF / (0.4 · m)`, `KM = 0.24 / CT`.
5. Ustaw przez `param set`: `CA_ROTOR0_CT`, `CA_ROTOR0_KM` (górny, plus), `CA_ROTOR1_CT`, `CA_ROTOR1_KM` (dolny, **minus**).

Bez wagi zostaw `CT 0.15` i `KM ±1.6`.

## 2. Kierunki (śmigła główne zdjęte, uzbrojony, gaz ok. ¼)
- Przechyl drona: serwa przeciwdziałają i wracają do środka po wyrównaniu.
- Obróć o 20°: rusza jeden silnik coax i kręci się do powrotu na kurs. Obrót w drugą stronę: rusza drugi.

Coś działa odwrotnie albo wcale: **nie startować**.

## 3. Roll i pitch (zawis 20–30 s, yaw w środku)
| Objaw | Zmiana |
|---|---|
| szybkie drgania | `IFO_EDF_TRIM` 0.6 → 0.5 |
| ospały, ucieka na bok | `IFO_EDF_TRIM` 0.6 → 0.7 |
| wolno się kołysze (okres 2–3 s) | `MC_ROLLRATE_I` i `MC_PITCHRATE_I` 0.2 → 0.1 |

Dobrze: przechył poniżej ok. 3°, po puszczeniu drążka wraca do poziomu bez dobijania.

## 4. Gaz w zawisie
Przy drążku w środku dron wisi. Wznosi się: `IFO_THR_HOVER` i `MPC_THR_HOVER` o 0.02 w dół. Opada: o 0.02 w górę (najwyżej 0.48).
Nie odrywa się na pełnym gazie: brak ciągu, trzeba zdjąć masę.

## 5. Yaw (dopiero gdy punkty 3 i 4 są dobre)
Najpierw sam zawis, potem mały drążek na 1–2 s, na końcu pełny. Puść drążek i patrz na kurs **i wysokość**.

| Objaw | Zmiana |
|---|---|
| kurs się kołysze | `MC_YAW_P` 1.0 → 0.5 |
| coax szybko włącza się i wyłącza | `MC_YAWRATE_P` 0.4 → 0.3 i `MC_YAW_P` → 0.7 |
| stoi obok kursu i wraca bardzo wolno | `MC_YAWRATE_I` 0.1 → 0.15 |
| opada przy yaw | `CT` 0.15 → 0.10, `KM` ±2.4 |
| wznosi się przy yaw | `CT` 0.15 → 0.24, `KM` ±1.0 |

`KM · CT` ma zawsze wynosić **0.24**, inaczej zmienia się też siła yaw.
Coax stoi na 100 %, a dron dalej się obraca: brakuje siły yaw, nastawy tego nie naprawią.

## 6. Po każdym locie
1. Sprawdź temperaturę bocznych EDF-ów i napięcie baterii miernikiem (odczyt w PX4 nie działa).
2. Zgraj log do `LOGS/` i uruchom `python3 Tools/ifodrone/booster_tune.py <log.ulg>`.
3. Zapisz, co zmieniłeś i co to dało. Sprawdzone wartości przepisz do airframe'u `4072_ifodrone`.

Lista parametrów startowych i kontrola przed lotem: `STABILIZE-REVIEW.md`.
