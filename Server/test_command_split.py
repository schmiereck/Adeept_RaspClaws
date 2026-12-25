"""Run: python -m pytest Server/test_command_split.py"""

import itertools
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import protocol
from command_split import split_commands

PLAIN = sorted({v for k, v in vars(protocol).items()
                if k.startswith('CMD_') and isinstance(v, str) and not v.endswith(':')})
WITH_VALUE = ['setSpeed:35', 'setArcFactor:0.7', 'setHeadPos:12,310', 'applyOffset:3,-14', 'setStraight:-4',
              'setServoStop:5,120,480', 'setHeadOffset:' + ','.join(str(i - 20) for i in range(42))]


def test_the_merged_command_of_the_live_run():
        assert split_commands('DSright') == (['DS', 'right'], [])
        assert split_commands('DSTS') == (['DS', 'TS'], [])


def test_single_commands_stay_as_they_are():
        for command in PLAIN + WITH_VALUE:
                assert split_commands(command) == ([command], [])


def test_every_pair_is_split():
        for a, b in itertools.product(PLAIN + WITH_VALUE, repeat=2):
                assert split_commands(a + b) == ([a, b], []), (a, b)
                assert split_commands(a + '\n' + b + '\n') == ([a, b], []), (a, b)


def test_unknown_text_is_reported_and_the_rest_still_runs():
        assert split_commands('hello') == ([], ['hello'])
        assert split_commands('xx DS') == (['DS'], ['xx'])
        assert split_commands('') == ([], [])
