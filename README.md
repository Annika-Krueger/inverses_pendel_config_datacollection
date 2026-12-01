# Inverses Pendel – Konfiguration und Datenerfassung

Messfirmware für ein **Furuta-Pendel** (rotierendes inverses Pendel) auf einem STM32F103C8T6 („Blue Pill“) sowie ein Python-Skript zur Auswertung. Ziel ist die **Parameteridentifikation** des Systems als Grundlage für den späteren Reglerentwurf:

- **Pendel:** Eigenkreisfrequenz ω₀, Dämpfungsgrad ζ, optional Trägheitsmoment J_p und Dämpfung b_p (Ausschwingversuch)
- **Arm/Motor:** Verstärkung K und Zeitkonstante T (Modell 1. Ordnung) sowie Totzone (Sprungantwort)

Die Firmware nimmt Messungen auf Befehl über die serielle Schnittstelle auf und gibt sie als CSV-Block aus. `auswertung/auswertung.py` liest die Logdateien ein, wertet sie aus und erzeugt Diagramme.

---

## Hardware

| Komponente | Anschluss | Peripherie |
|---|---|---|
| Mikrocontroller | STM32F103C8T6, 72 MHz (HSE 8 MHz + PLL ×9) | – |
| Arm-Encoder (Motor) | PB6 / PB7 | TIM4, Encoder-Modus TI1+TI2 |
| Pendel-Potentiometer | PA3 | ADC1 IN3, Continuous Mode |
| Motortreiber TB6612FNG, Kanal B | PWMB = PB1, BIN1 = PB13, BIN2 = PB12 | TIM3 CH4, PWM 10 kHz |
| (Kanal A, ungenutzt) | AIN1 = PB14, AIN2 = PB15, PB0 | TIM3 CH3 |
| PC-Verbindung | TX = PA9, RX = PA10 | USART1, 115200 8N1 |
| Status-LED | PA4 (Low = an) | GPIO |
| OLED (vorbereitet) | DC = PA15, RST = PB3, SDA = PB4, SCL = PB5 | GPIO |
| Abtasttakt | – | TIM2, 1 MHz Zählertakt, 16 Hz … 2 kHz |
| Programmierung | SWDIO = PA13, SWCLK = PA14 | ST-Link |

STBY des TB6612 ist fest verdrahtet. Die OLED-Ausgabe ist nur als leere `weak`-Funktion `Messung_Anzeige()` vorhanden und kann bei Bedarf selbst implementiert werden.

---

## Projektstruktur

```
├── Core/
│   ├── Inc/messung.h        Messmodul: Pin-/Timer-Zuordnung, Puffergröße, API
│   ├── Src/messung.c        Messmodul: Befehle, Abtastung, Motor, Selbsttest
│   └── Src/main.c           CubeMX-Initialisierung, ruft Messung_Init/Loop auf
├── Drivers/                 STM32 HAL und CMSIS
├── auswertung/
│   └── auswertung.py        Auswertung der Messungen (Python)
├── inverses_pendel_config_datacollection.ioc   CubeMX-Konfiguration
└── STM32F103C8TX_FLASH.ld   Linker-Skript
```

---

## Firmware bauen und flashen

1. Öffne **STM32CubeIDE** (Version 2.x) und wähle **File → Import → Existing Projects into Workspace**. Wähle dort den Projektordner aus.
2. Erstelle das Projekt mit **Project → Build Project**.
3. Schließe den ST-Link an und flashe das Programm mit **Run → Run As → STM32 C/C++ Application**.

Nach dem Start meldet sich die Firmware über USART1 mit

```
# Furuta-Messmodul bereit. Befehle: c x z f b p s t
```

Die LED blinkt langsam, wenn die Firmware bereit ist, und schnell, solange eine Messung läuft.

---

## Messungen durchführen

Verbinde einen USB-UART-Adapter mit PA9/PA10 und öffne ein Terminal, z. B. PuTTY, mit **115200 Baud, 8N1**. Schließ jeden Befehl mit Enter ab.

| Befehl | Funktion |
|---|---|
| `t` | Selbsttest der Konfiguration (Takte, Timer, PWM, ADC) mit OK/FEHLER-Meldungen |
| `c` | Live-Ausgabe von Encoder und ADC (10 Hz), Ende mit `x` |
| `x` | Abbruch, Motor bremsen |
| `z` | Encoderposition auf 0 setzen |
| `f` | Motor im Freilauf (Arm von Hand drehbar) |
| `b` | Motor-Kurzschlussbremse |
| `p [fs] [n]` | **Ausschwingversuch Pendel**, Motor gebremst. Standard: fs = 100 Hz, n = 2000 (20 s) |
| `s <duty%> [ms] [fs]` | **Sprungantwort Arm**: nach 0,1 s Spannungssprung mit duty % (negativ = andere Richtung), nach ms Millisekunden bremsen. Standard: 400 ms, fs = 1000 Hz |

Beispiele:

```
t
p
p 200 2000
s 30
s -50 300 1000
```

Nach jeder Messung gibt die Firmware einen Datenblock aus:

```
# START typ=pendel fs=100 n=2000 duty=0 step=0 stepend=0
i,enc,adc
0,123,2047
...
# END
```

Pro Messung passen höchstens **2000 Abtastwerte** in den RAM (`MESS_N` in `messung.h`).

**Tipp:** Stell in PuTTY unter *Session → Logging* „All session output“ ein. Dann landen alle Messblöcke direkt in einer `.log`-Datei.

---

## Auswertung

Voraussetzung ist Python 3.10 oder neuer mit folgenden Paketen:

```powershell
pip install numpy scipy matplotlib
```

Führ das Skript im Ordner `auswertung` aus:

```powershell
python auswertung.py messung.log
python auswertung.py *.log --u-akku 12.1 --m 0.035 --l 0.12
python auswertung.py messung.log --n-enc 1080 --out ergebnisse_tag2
```

Das Skript findet alle Blöcke zwischen `# START` und `# END` und erzeugt im Ausgabeordner (Standard: `ergebnisse/`)

- für jede Messung eine **CSV-Datei** mit umgerechneten Winkeln,
- für jede Messung ein **Diagramm (PNG)**,
- die Zusammenfassung **`ergebnisse.txt`**, die auch auf der Konsole erscheint.

### Wichtige Optionen

| Option | Bedeutung |
|---|---|
| `--out` | Ausgabeordner |
| `--n-enc` | Encoder-Counts pro Armumdrehung (Standard 1079,65) |
| `--sign-enc` | Vorzeichen des Encoders (−1 oder 1) |
| `--adc0` | ADC-Wert bei hängendem Pendel (Nullpunkt) |
| `--counts-pro-grad` | Steigung des Potentiometers in Counts pro Grad |
| `--u-akku` | Versorgungsspannung in V. Ohne diese Angabe wird K pro 100 % Duty angegeben |
| `--m`, `--l` | Pendelmasse in kg und Abstand Drehachse–Schwerpunkt in m (für J_p und b_p) |

Die Standardwerte der Kalibrierung stehen in der Klasse `Kalibrierung` am Anfang von `auswertung.py`.

---

## Anpassen

- **Pins und Timer:** Die Zuordnung steht in `Core/Inc/messung.h`. Wenn du in CubeMX (`.ioc`) etwas änderst, passt du sie dort an.
- **USB statt UART:** Mit `MESS_USB_CDC = 1` in `messung.h` läuft die Kommunikation über USB-CDC. Dafür musst du USB_DEVICE vorher in CubeMX aktivieren.
- **Vorzeichen:** Ein positiver Duty soll den Encoderwert erhöhen. Prüf das mit `s 25 200`. Andernfalls passt du das Vorzeichen in der Auswertung (`--sign-enc`) an.
