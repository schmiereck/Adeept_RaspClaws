# FT55 - Schneller Gyro

Der Server liest den Gyro des MPU6050 jetzt selbst 50-mal pro Sekunde (`Server/gyro.py`) statt einmal je Statuszeile. Beim Laufen wackelt der Körper zu schnell für fünf Einzelwerte pro Sekunde.

**Einheit:** Die Sensor-Bibliothek liefert rad/s. Bisher gingen diese Zahlen unverändert als °/s weiter. Jetzt rechnet `gyro.py` um, alle Werte in der Statuszeile sind °/s. `/raspclaws/imu` bekommt dadurch die richtigen rad/s (vorher 57-mal zu klein).

**Statuszeile**, letzter Teil:

```
G:x,y,z A:x,y,z Y:winkel,zeit,nullpunkt; V:anzahl,mx,my,vx,vy;
```

- `G`, `A`: wie bisher, `G` jetzt in °/s
- `Y`: seit dem Start aufsummierte Drehung um die Hochachse in Grad (links positiv, läuft über 360 hinaus), Zeit des Werts auf der Uhr des Roboters, 1 = Nullpunkt bekannt
- `V`: Mittel und Varianz von x und y über die letzten 0,2 s, für die Gang-Kalibrierung

Den Nullpunkt lernt der Server von selbst, sobald der Roboter etwa eine halbe Sekunde still steht.

**GUI:**

- Die Anzeige braucht keine Umrechnung mehr. Ihr Vollausschlag ist jetzt ±50°/s statt ±250°/s, damit man das Wackeln beim Laufen sieht.
- Die Gang-Kalibrierung wertet alle 50 Werte pro Sekunde aus. Ablauf, Schwelle (8 %) und Bedeutung der Zahl sind gleich, nur die Einheit ist °/s: Aus 0,15 wird etwa 8,6. Mit einem älteren Server rechnet sie wie vorher.

**Statuszeilen** kommen jetzt gleich nach dem Verbinden, nicht erst nach den zehn `VIDEO_READY`.

Der Sensor filtert mit 21 Hz (vorher 260 Hz). Das gilt auch für die Beschleunigung, die der Modus „Steady“ benutzt.

**Offen:** Der IMU-Winkel der ROS-Aktion `Rotate` (`action_servers.py`) bleibt 0. Dort wird ein Wörterbuch erwartet, es kommt aber ein Text.

Tests ohne Roboter: `python Server/test_gyro.py`, `python Client/test_gait_calib.py`.
