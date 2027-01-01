"""Guard additive metadata adoption without imposing one result format on all labs."""
import ast
import json
import unittest
from pathlib import Path

LABS = Path(__file__).resolve().parents[1]
PAGES = json.loads(Path(__file__).with_name("contract_registry.json").read_text())["pages"]


class ResultContractTests(unittest.TestCase):
    def test_current_shared_metadata_writers_remain_connected(self):
        for page in PAGES:
            if page["results"] != "shared_metadata":
                continue
            with self.subTest(page=page["key"]):
                source = ast.parse((LABS / page["result_writer"]).read_text(encoding="utf-8"))
                called = {node.func.id for node in ast.walk(source)
                          if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)}
                self.assertTrue({"run_metadata", "write_result"} <= called)
