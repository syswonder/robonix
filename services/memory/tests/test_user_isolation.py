"""Per-user isolation tests for RememberPipeline and RetrievePipeline."""

from __future__ import annotations

import asyncio

from memory_service.core.remember import RememberPipeline
from memory_service.core.retrieve import RetrievePipeline
from memory_service.core.types import LogRecord, RememberRequest, SearchRequest
from memory_service.storage.graph_store import GraphStore
from memory_service.storage.tag_index import TagIndex
from memory_service.storage.vector_store import VectorStore


def _make_pipelines(tmp_path):
    graph = GraphStore(data_dir=str(tmp_path))
    tags = TagIndex()
    vectors = VectorStore()
    return (
        RememberPipeline(graph, tags, vectors),
        RetrievePipeline(graph, tags, vectors),
        graph,
    )


def test_users_and_anonymous_memories_are_strictly_isolated(tmp_path):
    remember, retrieve, graph = _make_pipelines(tmp_path)

    async def run():
        await remember.execute(
            RememberRequest(
                session_id="s-alice",
                plan_id="p-1",
                log_record=LogRecord(msg="Alice prefers oat milk latte in the kitchen"),
                user_id="user_alice",
            )
        )
        await remember.execute(
            RememberRequest(
                session_id="s-bob",
                plan_id="p-2",
                log_record=LogRecord(msg="Bob prefers black espresso in the kitchen"),
                user_id="user_bob",
            )
        )
        await remember.execute(
            RememberRequest(
                session_id="s-anon",
                plan_id="p-3",
                log_record=LogRecord(msg="Shared anonymous kitchen coffee note"),
                user_id="",
            )
        )

        alice_res = await retrieve.execute(SearchRequest(query="kitchen", user_id="user_alice"))
        bob_res = await retrieve.execute(SearchRequest(query="kitchen", user_id="user_bob"))
        anon_res = await retrieve.execute(SearchRequest(query="kitchen", user_id=""))

        assert len(alice_res.nodes) == 1
        assert alice_res.nodes[0].user_id == "user_alice"
        assert "Alice" in alice_res.nodes[0].raw_log.msg

        assert len(bob_res.nodes) == 1
        assert bob_res.nodes[0].user_id == "user_bob"
        assert "Bob" in bob_res.nodes[0].raw_log.msg

        assert len(anon_res.nodes) == 1
        assert anon_res.nodes[0].user_id == ""
        assert "anonymous" in anon_res.nodes[0].raw_log.msg

    asyncio.run(run())

    # Reload from disk and verify user_id persists across restart
    reloaded = GraphStore(data_dir=str(tmp_path))
    owners = sorted(reloaded.get_node(nid).user_id for nid in reloaded.all_ids())
    assert owners == ["", "user_alice", "user_bob"]
