# MinTurtle

Kompakter Lernroboter auf Basis eines Seeed Studio XIAO ESP32-S3. Zwei NEMA-8-Schrittmotoren mit TMC2209-Treibern sorgen für reproduzierbare Fahrwege und Drehungen auf engem Raum.

![Zusammengebauter MinTurtle Roboter](hardware/docs/minturtle-robot.png)

## Hardware (Version 3)

Die Hauptplatine misst 41,2 × 49,9 mm (4-Lagen-FR-4, 1,6 mm) und ist in KiCad 9 erstellt. Alle SMD-Bauteile sitzen auf der Oberseite für einseitige Bestückung; der XIAO ESP32-S3, der Schiebeschalter sowie der Akku- und Servo-Anschluss werden durchgesteckt bestückt.

![MinTurtle V3 Hauptplatine in 3D mit XIAO ESP32-S3](hardware/docs/pcb-3d.png)

| Bereich | Umsetzung |
|---|---|
| Mikrocontroller | Seeed Studio XIAO ESP32-S3 (gesteckt über Buchsenleisten) |
| Antrieb | 2× TMC2209-LA (UART auf GPIO 43/44, 560 mΩ Sense-Widerstände, 200 mA RMS) |
| Stromversorgung | 2S-Li-Ion-Akku, 3 A PTC (`F1`), AO3401A Verpolschutz (`Q1`), SMBJ10A TVS (`D2`) |
| 5-V-Regler | TPS563200 Buck-Wandler (650 kHz, 3,3 µH, 3× 22 µF MLCC + 2× 330 µF Elko; zusätzlich 2× 330 µF an `VM`) |
| Sensor-Bus | 3× JST-SH 1 mm (`I2C1` bis `I2C3`), Qwiic / STEMMA QT / PiicoDev-Belegung (3,3 V, 4,7 kΩ Pull-ups) |
| Erweiterungen | 3-Pin JST-SH für WS2812B-LEDs (`LED1`, GPIO 8) und 3-Pin-Stiftleiste für SG90-Servo (`Servo1`, GPIO 9) |

| Oberseite | Unterseite |
|---|---|
| ![PCB Oberseite](hardware/docs/pcb-top.png) | ![PCB Unterseite](hardware/docs/pcb-bottom.png) |

- [Schaltplan (PDF)](hardware/docs/schematic.pdf)
- [Thermische Analyse (Ngspice 2D-Wärmenetzwerk)](hardware/docs/thermal.png)

### Mechanik (`hardware/3d-models/`)

Die 3D-Druckteile des Roboters liegen als STEP-Dateien im Ordner `hardware/3d-models/`:

- `EduV2_Chassis.step` (Grundchassis)
- `PCB_Halter.step` (Halterung für die Hauptplatine)
- `ErhöhungV2.step` (Distanzstück / Erhöhung)
- `RAD.step` (Rad für NEMA-8-Welle)

## Firmware & Steuerung (`software/`)

Die Firmware liegt als PlatformIO-Projekt unter `software/` und nutzt das Arduino-Framework für den ESP32-S3:

- **Antrieb:** `FastAccelStepper` erzeugt die STEP-Pulse in Hardware (RMT/MCPWM). Die TMC2209-Treiber laufen im StealthChop- oder SpreadCycle-Modus und nutzen die interne 2,5-V-Referenz.
- **Sensoren:** Farbsensor (TCS34725, Adresse `0x29`) und ToF-Distanzsensor (VL53L0X, per Software auf `0x30` umgeschaltet) teilen sich den I²C-Bus.
- **Bedienung:** Steuerung per Bluetooth Low Energy (BLE) oder über die lokale Web-Oberfläche (Access Point, aus LittleFS ausgeliefert). Mehrspieler-Modi kommunizieren über ESP-NOW.

### Kompilieren und Flashen

```bash
cd software
pio run -t upload
pio run -t uploadfs
```

## Projektstruktur

```text
hardware/
  MinTurtle_V3.kicad_sch   Schaltplan (KiCad 9)
  MinTurtle_V3.kicad_pcb   Platinenlayout (KiCad 9)
  MinTurtle_V3.kicad_pro   Projektdatei
  3d-models/               3D-Druckteile des Roboters (STEP)
  production/              Gerber-ZIP, BOM, CPL, IPC-Netlist (JLCPCB)
  docs/                    Roboterfoto, 3D-PCB-Ansichten, Schaltplan-PDF, Thermik-Plot
  LICENSE                  CERN-OHL-P-2.0
software/
  platformio.ini           PlatformIO-Konfiguration
  src/                     ESP32-S3 Firmware (C++)
  data/                    Web-Oberfläche und Schriften für LittleFS
```

## Lizenz

Die Hardware-Dateien unter `hardware/` stehen unter der [CERN-OHL-P-2.0](hardware/LICENSE).
