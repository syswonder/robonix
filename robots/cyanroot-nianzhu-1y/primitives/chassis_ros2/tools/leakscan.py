#!/usr/bin/env python3
"""Leak scanner for a git repository: working tree plus the whole history.

Checks every tracked or untracked (not ignored) file in the working tree, and
every commit reachable from any ref: author and committer identities, commit
messages, file paths, and file contents. Rules come from leakscan_rules.json
next to this script; private words come from an external denylist file that
must never be stored in the scanned repository.

Denylist format: one entry per line, matched case-insensitively as a
substring; lines starting with "re:" are regular expressions; blank lines and
lines starting with "#" are ignored.

Usage:
    leakscan.py [--repo PATH] [--denylist FILE]
The denylist path may also come from the LEAKSCAN_DENYLIST environment
variable. Exit status: 0 clean, 1 findings, 2 usage or setup error.
Findings never echo the matched text.
"""

import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path

RULES_FILE = Path(__file__).with_name("leakscan_rules.json")


def git(repo, *args, data=None):
    return subprocess.run(["git", "-C", str(repo), *args], input=data,
                          capture_output=True, check=True).stdout


def load_denylist(path):
    lines = (raw.strip() for raw in Path(path).read_text(encoding="utf-8").splitlines())
    entries = [line for line in lines if line and not line.startswith("#")]
    substrings, regexes = [], []
    for number, entry in enumerate(entries, 1):
        if entry.startswith("re:"):
            regexes.append((number, re.compile(entry[3:], re.IGNORECASE)))
        else:
            substrings.append((number, entry.lower()))
    return substrings, regexes


class Scanner:
    def __init__(self, rules, denylist):
        self.rules = [(r["name"], re.compile(r["regex"])) for r in rules["text_rules"]]
        self.suffixes = tuple(rules["forbidden_suffixes"])
        self.substrings, self.regexes = denylist
        self.findings = []

    def _hits(self, text):
        lower = text.lower()
        for name, rule in self.rules:
            if rule.search(text):
                yield name
        for number, word in self.substrings:
            if word in lower:
                yield f"denylist entry {number}"
        for number, rule in self.regexes:
            if rule.search(text):
                yield f"denylist entry {number}"

    def text(self, where, text):
        for number, line in enumerate(text.splitlines(), 1):
            for hit in self._hits(line):
                self.findings.append(f"{where}:{number}: {hit}")

    def path(self, where, path):
        if path.lower().endswith(self.suffixes):
            self.findings.append(f"{where}: forbidden file type")
        for hit in self._hits(path):
            self.findings.append(f"{where}: path: {hit}")

    def content(self, where, data):
        if b"\0" not in data:
            self.text(where, data.decode("utf-8", errors="replace"))


def scan_tree(repo, scanner):
    names = git(repo, "ls-files", "-co", "--exclude-standard", "-z").split(b"\0")
    files = [n.decode("utf-8", errors="replace") for n in names if n]
    for name in files:
        scanner.path(f"tree {name}", name)
        target = Path(repo) / name
        if target.is_file():
            scanner.content(f"tree {name}", target.read_bytes())
    return len(files)


def scan_commits(repo, scanner):
    log = git(repo, "log", "--all", "--format=%H%x00%an <%ae>%x00%cn <%ce>%x00%B%x01")
    commits = [c for c in log.decode("utf-8", errors="replace").split("\x01") if c.strip()]
    for record in commits:
        sha, author, committer, message = record.strip("\n").split("\0", 3)
        where = f"commit {sha[:12]}"
        scanner.text(f"{where} author", author)
        scanner.text(f"{where} committer", committer)
        scanner.text(f"{where} message", message)
    return len(commits)


def scan_blobs(repo, scanner):
    paths = {}
    for line in git(repo, "rev-list", "--all", "--objects").decode().splitlines():
        sha, _, path = line.partition(" ")
        if path:
            paths.setdefault(sha, set()).add(path)
    if not paths:
        return 0
    batch = git(repo, "cat-file", "--batch", data="\n".join(paths).encode() + b"\n")
    count, pos = 0, 0
    while pos < len(batch):
        end = batch.index(b"\n", pos)
        header = batch[pos:end].decode().split()
        if len(header) != 3:  # "<sha> missing"
            pos = end + 1
            continue
        sha, kind, size = header
        body = batch[end + 1:end + 1 + int(size)]
        pos = end + 2 + int(size)
        if kind != "blob":
            continue
        count += 1
        for path in sorted(paths[sha]):
            scanner.path(f"history {sha[:12]} {path}", path)
        scanner.content(f"history {sha[:12]} {sorted(paths[sha])[0]}", body)
    return count


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--repo", default=".", help="repository to scan")
    parser.add_argument("--denylist", default=os.environ.get("LEAKSCAN_DENYLIST"),
                        help="external denylist file (or LEAKSCAN_DENYLIST)")
    args = parser.parse_args(argv)
    if not args.denylist or not Path(args.denylist).expanduser().is_file():
        print("leakscan: denylist file missing; pass --denylist or set LEAKSCAN_DENYLIST",
              file=sys.stderr)
        return 2
    repo = Path(args.repo).expanduser().resolve()
    denylist_path = Path(args.denylist).expanduser().resolve()
    if repo in denylist_path.parents:
        print("leakscan: the denylist must live outside the scanned repository", file=sys.stderr)
        return 2
    try:
        git(repo, "rev-parse", "--git-dir")
    except (subprocess.CalledProcessError, FileNotFoundError):
        print(f"leakscan: not a git repository: {repo}", file=sys.stderr)
        return 2
    rules = json.loads(RULES_FILE.read_text(encoding="utf-8"))
    scanner = Scanner(rules, load_denylist(denylist_path))
    files = scan_tree(repo, scanner)
    commits = scan_commits(repo, scanner)
    blobs = scan_blobs(repo, scanner)
    for finding in scanner.findings:
        print(finding)
    print(f"leakscan: {len(scanner.findings)} findings; "
          f"{files} tree files, {commits} commits, {blobs} history blobs")
    return 1 if scanner.findings else 0


if __name__ == "__main__":
    sys.exit(main())
