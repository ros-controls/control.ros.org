#!/usr/bin/env python3
"""Check that the published llms files match the versions configured in conf.py."""

import re
import tempfile
import unittest
from pathlib import Path

from generate_llms_full import stitch_text_file

BASE_DIR = Path(__file__).resolve().parent.parent
LLMS_TXT = (BASE_DIR / "_static" / "llms.txt").read_text(encoding="utf-8")
# conf.py cannot be imported without sphinx, so read the two settings as text
CONF = (BASE_DIR / "conf.py").read_text(encoding="utf-8")
LATEST = re.search(r'^smv_latest_version = "(\w+)"', CONF, re.M).group(1)
EOL = re.findall(r'"(\w+)"', re.search(r"^smv_eol_versions = \[(.*?)\]", CONF, re.M | re.S).group(1))


class TestLlmsTxt(unittest.TestCase):
    def test_latest_version_is_listed_as_released(self):
        self.assertIn(f"- [{LATEST.capitalize()}](/{LATEST}/)", LLMS_TXT)

    def test_eol_versions_are_not_listed(self):
        self.assertEqual([v for v in EOL if f"(/{v}/)" in LLMS_TXT], [])

    def test_full_documentation_link_is_absolute(self):
        # llms.txt is copied into every version folder, llms-full.txt exists only at the site root
        self.assertIn("(https://control.ros.org/llms-full.txt)", LLMS_TXT)

    def test_full_documentation_names_its_version(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "llms-full.txt"
            stitch_text_file(tmp, str(output))
            self.assertIn("Rolling", output.read_text(encoding="utf-8").splitlines()[0])


if __name__ == "__main__":
    unittest.main()
