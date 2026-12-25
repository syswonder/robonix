# SPDX-License-Identifier: Apache-2.0
"""Mandarin action vocabulary, disambiguation and cancellation."""

import unittest

from go2_sport_actions.voice import action_from_utterance, is_cancel_utterance


class VoiceTests(unittest.TestCase):
    def test_explicit_commands(self):
        cases = {
            "请跳舞": "dance", "跳支舞": "dance", "跳个舞吧": "dance",
            "跳第一支舞": "dance", "跳第二支舞": "dance",
            "拜年": "new_year_greeting", "拜个年": "new_year_greeting",
            "倒立向前走": "handstand_walk",
            "做个倒立": "handstand", "伸展一下": "stretch",
            "打个招呼": "hello", "卧下再起身": "crouch",
            "卧倒再起身": "crouch",
        }
        for utterance, expected in cases.items():
            self.assertEqual(action_from_utterance(utterance), expected)

    def test_negation_and_unrelated_speech_are_not_actions(self):
        for utterance in ("不要跳舞", "别倒立", "停止跳舞", "导航到门口",
                          "有人跳舞吗", "先跳舞再鞠躬", "给大家鞠个躬", "倒立后空翻",
                          "向前跳", "左右摆动", "先跳舞再向前跳"):
            self.assertIsNone(action_from_utterance(utterance))

    def test_cancel_utterance_is_separate_from_execute(self):
        self.assertTrue(is_cancel_utterance("停止动作"))
        self.assertTrue(is_cancel_utterance("停下！"))
        self.assertFalse(is_cancel_utterance("不要跳舞"))


if __name__ == "__main__":
    unittest.main()
