# SPDX-License-Identifier: MulanPSL-2.0

import hashlib
import os
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from contextlib import redirect_stdout
from io import StringIO
from unittest.mock import MagicMock, patch

import numpy as np
from PIL import Image, ImageDraw

from code_tools import model


class ModelTests(unittest.TestCase):
    def setUp(self):
        root = Path(self.enterContext(TemporaryDirectory()))
        self.cache = root / "cache"
        self.source = root / "test.onnx"
        self.source.write_bytes(b"test")
        self.enterContext(patch.dict(os.environ, CODE_TOOLS_MODEL_URL=root.as_uri(),
                                     CODE_TOOLS_MODEL_DIR=str(self.cache)))
        self.enterContext(patch.multiple(
            model, _sessions=None,
            _FILES=[(self.source.name, 4, hashlib.sha256(b"test").hexdigest())],
        ))
        self.ort = MagicMock()
        self.enterContext(patch.dict(sys.modules, onnxruntime=self.ort))

    def test_progress_repair_and_reuse(self):
        self.cache.mkdir()
        target = self.cache / self.source.name
        target.write_bytes(b"junk")
        with redirect_stdout(StringIO()) as output:
            model.start_model()
            model.start_model()
        self.assertIn("Downloading test.onnx 4/4 bytes", output.getvalue())
        self.assertIn("Loading SlimSAM ...\nSlimSAM ready", output.getvalue())
        self.ort.InferenceSession.assert_called_once()
        self.assertEqual(target.read_bytes(), b"test")

    def test_bad_digest_never_reaches_runtime(self):
        self.source.write_bytes(b"fake")
        with self.assertRaisesRegex(ValueError, "SHA-256"):
            model.start_model()
        self.assertFalse(list(self.cache.iterdir()))
        self.ort.InferenceSession.assert_not_called()

    def test_cached_weights_skip_download_and_report_load_failure(self):
        self.cache.mkdir()
        self.source.rename(self.cache / self.source.name)
        self.ort.InferenceSession.side_effect = ValueError("cannot load ONNX")
        with patch.object(model, "urlopen") as fetch:
            with self.assertRaisesRegex(ValueError, "cannot load ONNX"):
                model.start_model()
        fetch.assert_not_called()


@unittest.skipUnless(os.getenv("CODE_TOOLS_MODEL_DIR"), "set CODE_TOOLS_MODEL_DIR for real SlimSAM")
class SlimSAMTests(unittest.TestCase):
    def test_click_in_landscape_and_portrait(self):
        model.start_model()
        for w, h in [(480, 240), (240, 480)]:
            image = Image.new("RGB", (w, h), "#e8e8e8")
            draw = ImageDraw.Draw(image)
            draw.ellipse((50, 50, 170, 170), fill="#d33228")
            draw.rectangle((w - 180, h - 180, w - 50, h - 50), fill="#2880d3")
            pixels = np.asarray(image)
            for point, channel in [((110, 110), 0), ((w - 110, h - 110), 2)]:
                mask = model.segment(image if channel == 0 else pixels, point)
                expected = pixels[:, :, channel] > pixels[:, :, 1]
                self.assertEqual(mask.dtype, bool)
                self.assertEqual(mask.shape, (h, w))
                self.assertTrue(mask[point[1], point[0]])
                self.assertGreater((mask & expected).sum() / (mask | expected).sum(), 0.9)
