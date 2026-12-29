import json
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from rbnx_pick import wire


class WireTests(unittest.TestCase):
    def call(self, structured, text=None, is_error=False):
        reply = SimpleNamespace(
            isError=is_error,
            structuredContent=structured,
            content=[SimpleNamespace(text=text)] if text is not None else [],
        )

        class Session:
            async def __aenter__(self):
                return self

            async def __aexit__(self, *exc):
                return False

            async def initialize(self):
                pass

            async def call_tool(self, method, arguments):
                return reply

        class Http:
            async def __aenter__(self):
                return (None, None, None)

            async def __aexit__(self, *exc):
                return False

        edge = MagicMock(endpoint="http://127.0.0.1:1/mcp")
        atlas = MagicMock()
        atlas.connect_capability.return_value = edge
        client = wire.AtlasClient(SimpleNamespace(id="consumer"), {"detector": "det"})
        with patch.object(wire, "ATLAS", atlas), \
                patch.object(wire, "streamablehttp_client", lambda *a, **k: Http()), \
                patch.object(wire, "ClientSession", lambda *a, **k: Session()):
            return client.call("detector", "detect", request_json="{}")

    def test_unwraps_fastmcp_result_wrapper(self):
        wrapped = {"result": {"ok": True, "holding": "CONFIRMED"}}
        self.assertEqual(self.call(wrapped), {"ok": True, "holding": "CONFIRMED"})

    def test_flat_structured_content_is_unchanged(self):
        flat = {"ok": True, "holding": "CONFIRMED"}
        self.assertEqual(self.call(flat), flat)

    def test_none_structured_content_uses_text_json(self):
        flat = {"ok": True, "holding": "CONFIRMED"}
        self.assertEqual(self.call(None, text=json.dumps(flat)), flat)

    def test_ok_false_raises_value_error(self):
        with self.assertRaisesRegex(ValueError, "GRIP_LOST"):
            self.call({"result": {"ok": False, "message": "GRIP_LOST"}})
        with self.assertRaisesRegex(ValueError, "E_HOLD: lost grip"):
            self.call({"ok": False, "message": "lost grip", "error_code": "E_HOLD"})

    def test_result_json_in_wrapped_response_is_decoded(self):
        result = {"holding": "CONFIRMED"}
        wrapped = {"result": {"ok": True, "message": "", "result_json": json.dumps(result)}}
        self.assertEqual(self.call(wrapped), result)


if __name__ == "__main__":
    unittest.main()
