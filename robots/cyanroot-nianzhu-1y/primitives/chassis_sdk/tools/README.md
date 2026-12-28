# tools

Self-checks to run before publishing. They use only the Python standard library and git, so they also work on other repositories.

| File                  | What it does                                                                                                                                                                                                                                                                       |
| --------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `leakscan.py`         | Scans a git repository's working tree and its whole history (identities, commit messages, paths, file contents) for private words, non-ASCII CJK text, secrets, private network addresses, internal record ids, and forbidden file types. Exit 0 clean, 1 findings, 2 setup error. |
| `leakscan_rules.json` | Built-in rules for `leakscan.py`. Private words are not here: they live in an external denylist file outside every repository.                                                                                                                                                     |
| `catalog_check.py`    | Runs the Robonix package catalog's six checks locally, plus a standard-contracts-only check. Needs PyYAML and a Robonix `capabilities/` directory. Exit 0 all pass, 1 a check failed, 2 usage error.                                                                               |
| `catalog_entry.yaml`  | The catalog entry this package will submit; check 2 compares the manifest name against it.                                                                                                                                                                                         |

```bash
python3 tools/leakscan.py --repo <path-to-repo> --denylist <path-to-denylist>
# or: LEAKSCAN_DENYLIST=<path-to-denylist> python3 tools/leakscan.py --repo <path-to-repo>
```

The scan fails (exit 2) when no denylist is given, when the denylist sits inside the scanned repository, or when the path is not a git repository. Findings name the rule and location but never print the matched text. Branch and tag names are not scanned: publish only the main branch.

```bash
python3 tools/catalog_check.py --repo . --capabilities-dir <robonix>/capabilities
```
