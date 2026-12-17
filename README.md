# Virtual Engine

Echtzeit-Motorsimulation mit live erzeugtem Motorsound und 3D-Ansicht des laufenden Motors.

Physik und Klang laufen im Audio-Callback mit 48 kHz auf demselben Takt: Jeder Zylinder erzeugt seinen Auspuffschlag beim simulierten Kurbelwinkel. Dadurch folgen Drehzahl, Zündfolge und Klang der Kurbelwelle exakt, vom Leerlauf bis zum Begrenzer.

## Funktionen

- **Cockpit:** Drehzahlmesser und eine zweite Anzeige für das, was das Getriebe antreibt (Tacho beim Auto, Propellerdrehzahl beim Flugmotor), Ganganzeige mit Schaltblitzen, Ladedruck, Pedalanzeige
- **Motor-Ansicht (3D):**
  - Kurbelwelle, Pleuel, Kolben, Ventile, Nockenwellen, Krümmer und Turbolader, synchron zum Sound
  - Brennraum mit Ansaugladung, Zündfunke und Flamme
  - Krümmer, die unter Last glühen
  - Bewegungsunschärfe bei hoher Drehzahl
- **Zehn Motoren**, jeder mit eigenem Getriebe, Klang und Antrieb: ein Fahrzeug oder ein Propeller auf dem Prüfstand
- **Zeitlupe** bis 1/100: Die Simulation läuft langsamer, jeder einzelne Zündschlag klingt dabei echt. Pedale reagieren in Echtzeit.
- **Optionen:** Schubknallen, Drehzahlbegrenzer, Turbo-Geräusch (Aus, Abblasventil „Pssh“, Verdichterpumpen „Stututu“)
- **Motorschaden:** Über der kritischen Drehzahl hält der Motor einen Moment durch (gut eine halbe Sekunde, kürzer je weiter darüber) und zittert in der 3D-Ansicht immer stärker. Fällt die Drehzahl rechtzeitig wieder darunter, erholt er sich; sonst explodiert er. Ventiltrieb, Krümmer, Zündkerzen, Ansaugung und Splitter fliegen dann in alle Richtungen und fehlen danach am Motor, die Oberfläche ist verkohlt. Ein neuer Motor ist mit `R` eingebaut.

## Motoren

| Motor | Bauart |
|---|---|
| R3 1.0 Turbo | Reihe, 3 Zylinder |
| R4 2.0 Sauger | Reihe, 4 Zylinder |
| R4 2.0 Diesel | Reihe, 4 Zylinder, Turbo |
| Boxer 4 2.5 Turbo | Boxer, 4 Zylinder, ungleich lange Krümmer |
| R6 3.0 Biturbo | Reihe, 6 Zylinder |
| V8 6.2 Crossplane | V8 90°, Crossplane-Kurbelwelle, untenliegende Nockenwelle |
| V8 3.9 Flatplane | V8 90°, Flatplane-Kurbelwelle |
| V10 5.2 Sauger | V10 90°, Hubzapfenversatz |
| V12 6.5 Sauger | V12 60° |
| Stern 7 7.0 Flugmotor | Sternmotor, 7 Zylinder, luftgekühlt, Haupt- und Nebenpleuel; treibt über das Getriebe einen Holzpropeller auf einem Prüfstand an |

## Steuerung

Die Belegung ist für zwei Hände auf einer 60%-Tastatur ausgelegt.

| Taste | Funktion |
|---|---|
| `Leertaste` | Gas |
| `Shift` | Kupplung |
| `D` | Bremse |
| `↑` / `I` | Hochschalten (Kupplung getreten) |
| `↓` / `K` | Runterschalten (Kupplung getreten) |
| `E` | Zündung an / aus |
| `R` | Neuen Motor einbauen |
| `,` / `.` | Zeitlupe langsamer / schneller |
| `M` | Cockpit / Motor-Ansicht umschalten |

In der Motor-Ansicht dreht Ziehen mit der Maus die Kamera, das Mausrad zoomt, ein Doppelklick setzt die Ansicht zurück.

## Herunterladen

Fertige Programme für Linux (x86_64), Windows (x86_64) und macOS (Apple Silicon) gibt es unter [Releases](https://github.com/MarioS271/virtual-engine/releases). Jeder Stand von `main` wird dort automatisch veröffentlicht; das oberste Release ist das neueste.

- **Windows:** Zip entpacken, `virtual-engine.exe` starten.
- **Linux:** Archiv entpacken, `./virtual-engine` starten. Gebraucht wird die ALSA-Bibliothek (`libasound2`), die auf den meisten Systemen schon installiert ist.
- **macOS:** Archiv entpacken. Das Programm ist nicht signiert; vor dem ersten Start einmal `xattr -d com.apple.quarantine virtual-engine` im entpackten Ordner ausführen, dann `./virtual-engine` starten.

## Bauen und starten

Voraussetzungen:

- Rust 1.95 oder neuer
- Unter Linux die ALSA-Entwicklungsdateien, z. B. `sudo apt install libasound2-dev` (Debian/Ubuntu) oder `sudo dnf install alsa-lib-devel` (Fedora)
- Für die 3D-Ansicht eine Grafikkarte mit Vulkan, Metal, DirectX 12 oder OpenGL ES. Ohne sie zeigt die Motor-Ansicht einen Hinweis, der Rest funktioniert normal.

```sh
cargo run --release
```

Ohne Audiogerät läuft die Simulation stumm weiter; unten im Fenster erscheint dann ein Hinweis.

## Tests

```sh
cargo test --release
```

Die 3D-Ansicht lässt sich ohne Fenster in PNG-Bilder rendern:

```sh
VE_SNAP_DIR=/pfad/zum/ordner cargo test --release snapshots -- --ignored
```

`VE_SNAP_ONLY=v8` rendert nur die Bilder, deren Name mit `v8` beginnt.

## Lizenz

GNU General Public License, Version 3 oder neuer. Der vollständige Text steht in [LICENSE](LICENSE).
