# FT54 - Kalibrierungs-Backup

Die laufende Servo-Kalibrierung bleibt auf dem Pi in `Server/head_offset.json`. Diese Datei steht nicht im Git, damit ein Update sie nicht überschreibt.

Dieselbe Kalibrierung liegt zusätzlich als `Server/head_offset.default.json` im Projekt. Fehlt `head_offset.json` auf einem neu aufgesetzten Pi, kopiert der Server die Vorlage einmal dorthin. Eine schon vorhandene Datei wird nicht ersetzt.

Stand 2026-12-19, nach dem Servotausch, der Gang-Kalibrierung und dem Geradeaus-Ausgleich −5:

- Offsets: `[0, 25, 30, 15, 0, 40, 0, -15, -10, -15, 0, -15, 0, 0]`
- Kamera-Offsets: Pan 0, Tilt 0
- Anschläge: Beine 100–520, Pan 100–500, Tilt 176–270
- Geradeaus: −5

Die Strecken- und Winkelwerte der Gang-Kalibrierung stehen schon in `Server/calibration.yaml`.

Zum Zurückspielen von Hand, nur wenn die laufende Datei fehlt oder ersetzt werden soll:

```bash
cp /home/pi/Adeept_RaspClaws/Server/head_offset.default.json /home/pi/Adeept_RaspClaws/Server/head_offset.json
sudo systemctl restart gui_server.service
```
