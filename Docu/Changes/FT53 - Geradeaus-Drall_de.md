# FT53 - Geradeaus-Drall

Beim Geradeauslauf haben links und rechts dieselbe Schrittlänge. Ein mechanischer Linksdrall bleibt damit stehen. Der Schieber **Drall** in der GUI verkürzt eine Seite.

Eine positive Zahl macht den linken Schritt in Fahrtrichtung länger und den rechten kürzer. Vorwärts geht die Nase dadurch nach rechts, der Linksdrall wird kleiner. Eine negative Zahl wirkt zur anderen Seite. Bögen, Drehen und die Zickzack-Stücke bleiben unverändert.

Der Wert steht in `Server/head_offset.json` unter `straight` und gilt nach einem Neustart weiter. Fehlt der Eintrag, bleibt der Ausgleich auf 0 und die Datei wird beim Lesen nicht umgeschrieben.
