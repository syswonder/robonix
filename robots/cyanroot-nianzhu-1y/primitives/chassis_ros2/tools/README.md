# tools

Self-checks to run before publishing. Python standard library, PyYAML and git.

| File                                 | What it does                                                                                                                                                                                                               |
| ------------------------------------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `leakscan.py`, `leakscan_rules.json` | Scan the working tree and the whole history for private words (external denylist), CJK text, secrets, private addresses, internal ids and forbidden file types. Shared with the sibling package. Usage in the file header. |
| `catalog_check.py`                   | Local version of the six Robonix package-catalog checks (manifest, name, fields, maintainers, contracts, depends).                                                                                                         |
| `robonix_contracts.txt`              | Contract ids and modes defined by Robonix; used by `catalog_check.py` unless `--capabilities-dir` points at a Robonix checkout.                                                                                            |
| `shared_files.py`                    | Compare the files shared with the sibling package (spec, conformance suite, leak scan) and print both SHA-256 hashes.                                                                                                      |

```bash
python3 tools/leakscan.py --repo . --denylist <file outside the repository>
python3 tools/catalog_check.py
python3 tools/shared_files.py <sibling repository> [--ref <commit>]
```
