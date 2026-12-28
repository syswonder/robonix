# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import asyncio
import json
import unittest

from mcp.server.fastmcp import FastMCP

from robonix_api import Service, mcp_contract


class _ResetRequest:
    def __init__(self, value: int = 0) -> None:
        self.value = value

    @classmethod
    def json_schema(cls) -> dict:
        return {
            "type": "object",
            "properties": {"value": {"type": "integer"}},
            "required": ["value"],
        }

    @classmethod
    def from_dict(cls, data: dict) -> _ResetRequest:
        return cls(int(data.get("value", 0)))


class _ResetResponse:
    def __init__(self, value: int = 0) -> None:
        self.value = value

    @classmethod
    def json_schema(cls) -> dict:
        return {
            "type": "object",
            "properties": {"value": {"type": "integer"}},
            "required": ["value"],
        }

    def to_dict(self) -> dict:
        return {"value": self.value}


class McpContractCollisionTest(unittest.TestCase):
    def test_provider_rejects_duplicate_mcp_tool_name(self) -> None:
        alpha = "robonix/service/demo/alpha/reset"
        beta = "robonix/service/demo/beta/reset"
        svc = Service(id="demo", namespace="robonix/service/demo")

        @svc.mcp(alpha)
        def reset_alpha(req: _ResetRequest) -> _ResetResponse:
            return _ResetResponse(req.value + 1)

        with self.assertRaises(ValueError) as ctx:

            @svc.mcp(beta)
            def reset_beta(req: _ResetRequest) -> _ResetResponse:
                return _ResetResponse(req.value + 100)

        msg = str(ctx.exception)
        self.assertIn("reset", msg)
        self.assertIn(alpha, msg)
        self.assertIn(beta, msg)

        declared: list[str] = []
        svc.declare_capability = lambda **kw: declared.append(kw["contract_id"])  # type: ignore[method-assign]
        svc._declare_mcp_handlers()
        self.assertEqual(declared, [alpha])

        result = asyncio.run(svc._mcp_app.call_tool("reset", {"value": 1}))
        content = result[0] if isinstance(result, tuple) else result
        self.assertEqual(json.loads(content[0].text), {"value": 2})

    def test_mcp_contract_rejects_collision_with_existing_fastmcp_tool(self) -> None:
        beta = "robonix/service/demo/beta/reset"
        app = FastMCP("demo")

        @app.tool()
        def reset(value: int) -> dict[str, int]:
            return {"value": value}

        with self.assertRaises(ValueError) as ctx:

            @mcp_contract(app, contract_id=beta)
            def reset_beta(req: _ResetRequest) -> _ResetResponse:
                return _ResetResponse(req.value + 100)

        msg = str(ctx.exception)
        self.assertIn("reset", msg)
        self.assertIn(beta, msg)

    def test_aliases_on_one_handler_and_separate_providers_are_allowed(self) -> None:
        alpha = "robonix/service/demo/alpha/reset"
        beta = "robonix/service/demo/beta/reset"
        svc_a = Service(id="demo_a", namespace="robonix/service/demo")
        svc_b = Service(id="demo_b", namespace="robonix/service/demo")

        @svc_a.mcp(alpha, aliases=(beta,))
        def reset_shared(req: _ResetRequest) -> _ResetResponse:
            return _ResetResponse(req.value + 1)

        @svc_b.mcp(beta)
        def reset_other(req: _ResetRequest) -> _ResetResponse:
            return _ResetResponse(req.value + 100)

        declared: list[str] = []
        svc_a.declare_capability = lambda **kw: declared.append(kw["contract_id"])  # type: ignore[method-assign]
        svc_a._declare_mcp_handlers()
        self.assertEqual(declared, [alpha, beta])


if __name__ == "__main__":
    unittest.main()
