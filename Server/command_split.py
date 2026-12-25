"""Splits received TCP data into single commands.

The clients send commands without a separator ("DS", then "right"). When both arrive in one packet, the
server saw "DSright", knew no such command and dropped both: the robot kept walking backward for 40 s while
it was told to turn (HexaPush live run 2026-12-25). A dropped "DSTS" would mean that a stop is ignored.
"""

import re

import protocol


def _pattern():
        names = {value for key, value in vars(protocol).items()
                 if key.startswith('CMD_') and isinstance(value, str) and value}
        names |= set(protocol.GUI_TO_MOVE_COMMAND_MAP)
        # Longest first: "forwardLeftArc" before "forward", "policeOff" before "police".
        parts = []
        for name in sorted(names, key=len, reverse=True):
                parts.append(re.escape(name) + (r'\s*[-+0-9.,]*' if name.endswith(':') else ''))
        return re.compile('|'.join(parts))


_COMMAND = _pattern()


def split_commands(text):
        """Returns (commands, unknown): the known commands in order and the text between them, if any."""
        commands, unknown, end = [], [], 0
        for match in _COMMAND.finditer(text):
                unknown.append(text[end:match.start()])
                commands.append(match.group())
                end = match.end()
        unknown.append(text[end:])
        return commands, [part.strip() for part in unknown if part.strip()]
