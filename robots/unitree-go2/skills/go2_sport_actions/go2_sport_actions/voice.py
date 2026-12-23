# SPDX-License-Identifier: Apache-2.0
"""Small explicit Chinese command vocabulary for the Client-facing Skill.

An utterance is mapped to one canonical plan, never to an arbitrary SDK name.
Negations and stop/cancel phrases are not interpreted as execute commands.
"""

from __future__ import annotations

import re

from . import voice_zh as zh


def is_cancel_utterance(text: str) -> bool:
    return isinstance(text, str) and re.sub(zh.PUNCTUATION, "", text) in zh.STOP_UTTERANCES


def action_from_utterance(text: str) -> str | None:
    if not isinstance(text, str):
        return None
    utterance = re.sub(zh.PUNCTUATION, "", text)
    if (
        not utterance
        or any(word in utterance for word in zh.NEGATIONS)
        or utterance.endswith(zh.QUESTIONS)
        or any(word in utterance for word in zh.EXCLUDED)
    ):
        return None
    matches: list[str] = []
    if zh.HANDSTAND in utterance:
        walking = any(word in utterance for word in zh.WALK)
        matches.append("handstand_walk" if walking else "handstand")
    for action, phrases in zh.ACTIONS.items():
        if any(phrase in utterance for phrase in phrases):
            matches.append(action)
    # Do not silently execute one half of a multi-action sentence.
    return matches[0] if len(matches) == 1 else None
