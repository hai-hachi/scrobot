"""Test-only inventory: keep scope aligned with catalog and saved YAML owners.

Adoption labels describe the reviewed baseline, not newly enforced visual rules.
No runtime imports depend on this registry.
"""
import json
import unittest
import yaml
from pathlib import Path

from tools.labs.catalog import LABS
from tools.labs.shared.lab_configs import FILES

ROOT = Path(__file__).resolve().parents[1]
REGISTRY = json.loads(Path(__file__).with_name("contract_registry.json").read_text())


class ContractRegistryTests(unittest.TestCase):
    def test_backend_inventory_matches_standalone_catalog(self):
        backends = {b["key"]: b for b in REGISTRY["backends"]}
        self.assertEqual(len(backends), len(REGISTRY["backends"]))
        self.assertEqual(set(backends), {lab.key for lab in LABS})
        for lab in LABS:
            with self.subTest(lab=lab.key):
                self.assertEqual(lab.entrypoint, "tools/labs/" + backends[lab.key]["entrypoint"])
                self.assertTrue((ROOT / backends[lab.key]["entrypoint"]).is_file())

    def test_each_saved_yaml_key_has_one_owner(self):
        keys = [key for b in REGISTRY["backends"] for key in b["owned_yaml"]]
        self.assertEqual(len(keys), len(set(keys)))
        self.assertEqual(set(keys), set(FILES))

    def test_hub_is_retired(self):
        path = ROOT / 'lab_hub'
        self.assertFalse(path.exists() or path.is_symlink())
        self.assertTrue(all(p['backend'] for p in REGISTRY['pages']))

    def test_domain_jobs_cover_all_active_pages(self):
        jobs = REGISTRY["domain_jobs"]
        self.assertEqual(len(jobs), len(set(jobs)))
        self.assertEqual(set(jobs), {p["key"] for p in REGISTRY["pages"]})

    def test_ci_domain_matrix_matches_inventory(self):
        workflow = ROOT.parents[1] / ".github/workflows/lab_domain_contracts.yml"
        include = yaml.safe_load(workflow.read_text())["jobs"]["domain"]["strategy"]["matrix"]["include"]
        names = [job["lab"] for job in include]
        self.assertEqual(len(names), len(set(names)))
        self.assertEqual(set(names), set(REGISTRY["domain_jobs"]))

    def test_active_page_inventory_and_exceptions(self):
        pages = REGISTRY["pages"]
        self.assertEqual(len({p["key"] for p in pages}), len(pages))
        self.assertEqual(len({p["html"] for p in pages}), len(pages))
        self.assertEqual({p["backend"] for p in pages if p["backend"]},
                         {lab.key for lab in LABS})
        for page in pages:
            with self.subTest(page=page["key"]):
                self.assertTrue((ROOT / page["html"]).is_file())
                self.assertIn(1920, page["viewport_widths"])
                self.assertIn(2560, page["viewport_widths"])
                if page["key"] == "mission":
                    self.assertEqual(set(page["viewport_widths"]), {1920, 2560})
        self.assertEqual({p["key"] for p in pages if p["backend"] == "nav2"},
                         {"planner", "tracker", "integration"})


if __name__ == "__main__":
    unittest.main()
