"""docs/incidents/incidents.jsonl: one valid record per line with every required field (format of docs/incidents/README.md)."""
import json
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIELDS = {"id", "date", "robot", "symptom", "logs", "root_cause", "evidence", "fix_commit", "test_added"}


def records():
    return [json.loads(line) for line in (ROOT / "docs/incidents/incidents.jsonl").read_text().splitlines() if line.strip()]


def test_every_record_has_the_fields_and_a_unique_id():
    rs = records()
    assert len(rs) >= 20
    assert len({r["id"] for r in rs}) == len(rs)
    for r in rs:
        assert FIELDS <= set(r), r["id"]
        assert re.fullmatch(r"INC-\d{4}-\d{2}-\d{2}-\d{2}", r["id"]) and re.match(r"\d{4}-\d{2}-\d{2}T", r["date"])
        ev = r["evidence"]
        assert ev["status"] in ("complete", "partial") and ev["lines"], r["id"]
        if ev["status"] == "complete":
            assert r["logs"], r["id"]                     # complete evidence names its logs
        else:
            assert ev.get("missing"), r["id"]             # partial says what is missing
        assert r["test_added"], r["id"]


def test_fix_commits_exist():
    for r in records():
        for c in re.findall(r"\b[0-9a-f]{7,40}\b", r["fix_commit"]):
            assert subprocess.run(["git", "-C", str(ROOT), "cat-file", "-e", c + "^{commit}"]).returncode == 0, (r["id"], c)


def test_cited_test_files_exist():
    for r in records():
        for t in r["test_added"]:
            path = t.split("::")[0].split(" ")[0]
            if path.endswith(".py") and not t.startswith("none"):
                assert (ROOT / path).exists(), (r["id"], path)
