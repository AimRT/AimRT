# Copyright (c) 2026 The AimRT Authors.

import os
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from aimrt_cli.generator.project_generator import ProjectGenerator


class ProjectGeneratorTest(unittest.TestCase):
    @patch("aimrt_cli.generator.project_generator.subprocess")
    def test_formatter_does_not_change_callers_directory(self, process):
        run = process.run
        config = Path(__file__).resolve().parents[1] / "aimrt_cli" / "configure_example.yaml"
        original = Path.cwd()
        with tempfile.TemporaryDirectory() as root:
            try:
                root = Path(root).resolve()
                os.chdir(root)
                Path("project.yaml").write_bytes(config.read_bytes())
                for output in ("first project", "second"):
                    generator = ProjectGenerator(cfg_path="project.yaml", output_dir=output)
                    generator.generate()
                    self.assertEqual(Path.cwd(), Path(root))
                    self.assertTrue(Path(output, "format.sh").is_file())
                    self.assertEqual(Path(run.call_args.kwargs["cwd"]).resolve(), root / output)

                run.side_effect = subprocess.CalledProcessError(1, "sh format.sh")
                with self.assertRaises(subprocess.CalledProcessError):
                    ProjectGenerator(cfg_path="project.yaml", output_dir="third").generate()
                self.assertEqual(Path.cwd(), Path(root))
            finally:
                os.chdir(original)
