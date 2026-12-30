#!/usr/bin/env python3
"""Tests for the CLI installer, `scripts/install.sh`.

Users pipe it into `sh` straight from the release page, so nothing else in CI
would notice if it broke. Stand-ins for `curl` and `uname` give it a release
whose binaries are small scripts.

Run: python3 -m unittest discover -s scripts/qa/tests
"""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

INSTALLER = Path(__file__).resolve().parents[2] / "install.sh"

STAND_INS = {
    "uname": """\
#!/bin/sh
case "$1" in -m) echo x86_64 ;; *) echo Linux ;; esac
""",
    # Packs `~/released` as all three binaries of the requested archive.
    "curl": """\
#!/bin/sh
for url; do :; done
case "$url" in
  *.tar.gz)
    dir=$(basename "$url" .tar.gz)
    mkdir "$HOME/$dir"
    for name in dora dora-record-node dora-replay-node; do
      cp "$HOME/released" "$HOME/$dir/$name"
    done
    tar -cz -C "$HOME" "$dir" ;;
  # The latest tag, both as API output and as the end of the release's URL.
  *) echo '"tag_name": "v9.9.9" https://github.com/dora-rs/dora/releases/tag/v9.9.9' ;;
esac
""",
}


class TestInstall(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name)
        self.bin = self.home / ".dora/bin"
        self.stand_ins = self.home / "stand-ins"
        self.stand_ins.mkdir()
        for name, script in STAND_INS.items():
            (self.stand_ins / name).write_text(script)
            (self.stand_ins / name).chmod(0o755)

    def install(self, released):
        """Run the installer for a release whose binaries are this script."""
        (self.home / "released").write_text(released)
        return subprocess.run(
            ["sh"],
            input=INSTALLER.read_text(),
            env={
                "HOME": str(self.home),
                "PATH": f"{self.stand_ins}:{os.environ['PATH']}",
                "SHELL": "/bin/bash",
            },
            capture_output=True,
            text=True,
        )

    def test_installs_binaries_that_run(self):
        proc = self.install("#!/bin/sh\necho dora-cli 9.9.9\n")
        self.assertEqual(0, proc.returncode, proc.stderr)
        self.assertEqual(
            ["dora", "dora-record-node", "dora-replay-node"],
            sorted(os.listdir(self.bin)),
        )
        self.assertIn(str(self.bin), (self.home / ".bashrc").read_text())

    def test_keeps_the_installed_dora_if_the_new_one_cannot_run(self):
        self.bin.mkdir(parents=True)
        (self.bin / "dora").write_text("installed before")
        # What a glibc binary looks like on Alpine: its loader does not exist.
        proc = self.install("#!/no/such/loader\n")
        self.assertEqual(1, proc.returncode, proc.stdout)
        self.assertIn("dora v9.9.9 can't run on this system", proc.stderr)
        self.assertEqual(["dora"], os.listdir(self.bin))
        self.assertEqual("installed before", (self.bin / "dora").read_text())
        self.assertFalse((self.home / ".bashrc").exists())


if __name__ == "__main__":
    unittest.main()
