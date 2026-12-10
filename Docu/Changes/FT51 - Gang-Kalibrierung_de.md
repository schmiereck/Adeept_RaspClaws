# FT51 - Gang-Kalibrierung

Die GUI kann die sechs Höhen-Offsets selbst suchen. Knopf **Gang [U]** öffnet den Dialog, **Start** lässt den Roboter mehrfach etwa einen Meter vor und zurück laufen.

Gemessen wird die Schwankung von Roll und Nick am Gyroskop, ohne den Mittelwert. Geprüft werden Dreibein, Nick und Roll, jeweils plus und minus 15. Ein Wert ersetzt den bisherigen nur, wenn er mindestens 8 % ruhiger ist. Gespeichert wird er nur, wenn eine Wiederholung denselben Vorsprung gegen einen zweiten Ausgangslauf hält. Sonst bleiben die alten Höhen.

Kamera-Offsets und die Vor/Zurück-Offsets werden nicht angefasst. Während der Suche sind Laufen, Drehen und der Geschwindigkeitsregler gesperrt. **Abbrechen** stoppt und setzt die Höhen zurück.
