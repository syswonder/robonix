"""Query cleaning and result text: guard line, no links, dates, length."""
from __future__ import annotations

from zoneinfo import ZoneInfo

from support import sample_results
from web_search_skill.text import GUARD_LINE, NO_RESULTS, clean_query, format_results

SH = ZoneInfo("Asia/Shanghai")
UTC = ZoneInfo("UTC")


def test_query_whitespace_collapsed_and_cut():
    assert clean_query("  rain\n\t tomorrow   city ", 128) == "rain tomorrow city"
    assert len(clean_query("x" * 300, 128)) == 128
    assert clean_query("ab   cd", 3) == "ab"
    assert clean_query("   \n ", 128) == ""
    assert clean_query(None, 128) == ""


def test_guard_line_first_and_one_line_per_result():
    lines = format_results(sample_results()["results"], SH, 600).split("\n")
    assert lines[0] == GUARD_LINE
    assert lines[1] == "Rain expected tomorrow | Example News | 2026-06-02 | Showers move in overnight. Details at"
    assert lines[2] == "Second item |  |  | Plain snippet."
    assert len(lines) == 3


def test_no_url_and_no_link_fragments():
    text = format_results(sample_results()["results"], UTC, 600)
    lowered = text.lower()
    assert "http" not in lowered
    assert "www" not in lowered
    assert "example.com" not in lowered
    assert "example.org" not in lowered


def test_link_fragments_removed_in_every_field():
    item = {
        "title": "See HTTP://A.example/b now",
        "site_name": "www.site.example",
        "snippet": "a https://x.example/y?z=1 b www.w.example c",
        "url": "https://never.example/",
    }
    line = format_results([item], UTC, 600).split("\n")[1]
    assert line == "See now |  |  | a b c"


def test_dates_in_configured_zone():
    def one(date):
        return format_results([{"title": "t", "date": date}], SH, 600).split("\n")[1]
    assert one("2026-06-01T20:00:00+00:00") == "t |  | 2026-06-02 | "
    assert one("2026-06-01T15:59:59Z") == "t |  | 2026-06-01 | "
    assert one("2026-06-01T16:00:00Z") == "t |  | 2026-06-02 | "
    assert one("2026-06-01T08:00:00") == "t |  | 2026-06-01 | "
    assert one("yesterday") == "t |  |  | "
    assert one(None) == "t |  |  | "
    assert one(1717200000) == "t |  |  | "


def test_pipe_inside_a_field_does_not_split_the_line():
    line = format_results([{"title": "a | b", "snippet": "c"}], UTC, 600).split("\n")[1]
    assert line == "a / b |  |  | c"


def test_total_length_capped():
    items = [{"title": "T" * 80, "snippet": "S" * 250, "site_name": "Site"} for _ in range(5)]
    text = format_results(items, UTC, 600)
    assert len(text) == 600
    assert text.startswith(GUARD_LINE + "\n")


def test_empty_results_say_so():
    assert format_results([], UTC, 600) == f"{GUARD_LINE}\n{NO_RESULTS}"
    assert format_results([{"url": "https://x.example"}], UTC, 600) == f"{GUARD_LINE}\n{NO_RESULTS}"
