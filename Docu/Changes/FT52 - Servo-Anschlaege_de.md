# FT52 - Servo-Anschläge

Im Dialog **Kalibrierung** hat jeder Servo unter dem Offset eine Zeile **Anschlag**. Dort stehen der kleinste und der größte Puls. **Setzen** übernimmt das Paar sofort. **Speichern** schreibt Offsets und Anschläge zusammen auf den Pi.

Die Grenzen bleiben im Treiberbereich 100 bis 520. Ein vertauschtes Paar wird gedreht. Die Nullstellung plus Offset bleibt erreichbar, dafür wird der Anschlag bei Bedarf aufgeweitet. Ein Servo fährt nur an den Rand, wenn er außerhalb des neuen Anschlags steht.

Ohne gespeicherte Anschläge gelten die bisherigen Werte: Beine 100–520, Kamera seitlich 100–500, Kamera hoch/runter 165–270. Eine ältere Offset-Datei wird beim Lesen nicht umgeschrieben.
