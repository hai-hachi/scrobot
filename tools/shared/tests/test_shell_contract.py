import unittest
from pathlib import Path

SHARED = Path(__file__).resolve().parents[1]


class ShellContractTests(unittest.TestCase):
    def test_shell_factory_and_native_hooks(self):
        layout = (SHARED / "lab_layout.js").read_text()
        components = (SHARED / "lab_components.js").read_text()
        self.assertIn("function createShell(name)", layout)
        self.assertIn("createShell(names[lab])", layout)
        self.assertIn("node.dataset.scComponent = role", components)
        self.assertIn("shellRoles();", components)
        self.assertNotIn("cloneNode(", layout)
