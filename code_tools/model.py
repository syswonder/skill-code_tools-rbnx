# SPDX-License-Identifier: MulanPSL-2.0
"""Point-prompted SlimSAM segmentation on CPU."""

import hashlib
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from urllib.request import urlopen

import numpy as np
from PIL import Image

_URL = (
    "https://huggingface.co/Xenova/slimsam-77-uniform/resolve/"
    "5850ab45f587c112167512ffef949107115e26a0/onnx"
)
_FILES = (
    ("vision_encoder.onnx", 23276014, "9f8433273a6750b587779baa0cf5508111001bf7e7acfcf585d370139fd366d0"),
    ("prompt_encoder_mask_decoder.onnx", 16557892, "f4514391764fbd56e08e119060d874ecd7d52994bfb1968af159e12d4943b5bb"),
)
_sessions = None


def _weights() -> list[Path]:
    root = Path(os.getenv("CODE_TOOLS_MODEL_DIR", "~/.cache/code_tools/slimsam-77-uniform")).expanduser()
    root.mkdir(parents=True, exist_ok=True)
    url = os.getenv("CODE_TOOLS_MODEL_URL", _URL).rstrip("/")
    paths = []
    for name, size, digest in _FILES:
        path = root / name
        paths.append(path)
        if path.is_file() and path.stat().st_size == size:
            with path.open("rb") as cached:
                if hashlib.file_digest(cached, "sha256").hexdigest() == digest:
                    continue

        _download(f"{url}/{name}", path, size, digest)
    return paths


def _download(url: str, path: Path, size: int, digest: str):
    name = path.name
    # A second Python process may be filling the same cache.
    with TemporaryDirectory(dir=path.parent) as staging:
        tmp = Path(staging) / name
        sha = hashlib.sha256()
        with urlopen(url, timeout=30) as source, tmp.open("wb") as out:
            while chunk := source.read(256 * 1024):
                if out.tell() + len(chunk) > size:
                    raise ValueError(f"{name} exceeds expected size of {size} bytes")
                out.write(chunk)
                sha.update(chunk)
                print(f"\rDownloading {name} {out.tell()}/{size} bytes", end="", flush=True)
            print(flush=True)
            if out.tell() != size or sha.hexdigest() != digest:
                raise ValueError(f"{name} failed size or SHA-256 check")
        tmp.replace(path)


def start_model() -> None:
    """Download missing weights and load SlimSAM once in this interpreter."""
    global _sessions
    if _sessions is None:
        paths = _weights()
        print("Loading SlimSAM ...", flush=True)
        import onnxruntime as ort

        options = ort.SessionOptions()
        options.intra_op_num_threads = 2
        _sessions = tuple(
            ort.InferenceSession(str(path), options, providers=["CPUExecutionProvider"])
            for path in paths
        )
    print("SlimSAM ready", flush=True)


def segment(image, point) -> np.ndarray:
    """Return a boolean mask at the original image size for an (x, y) pixel."""
    if _sessions is None:
        start_model()

    if not isinstance(image, Image.Image):
        image = Image.fromarray(np.asarray(image))
    w, h = image.size
    x, y = point
    if not (0 <= x < w and 0 <= y < h):
        raise ValueError(f"point must be inside the {w}x{h} image")

    # SAM scales the longest edge and pads only the bottom and right.
    scale = 1024 / max(w, h)
    rw, rh = max(1, int(w * scale + 0.5)), max(1, int(h * scale + 0.5))
    rgb = image.convert("RGB").resize((rw, rh), Image.Resampling.BILINEAR)
    pixels = np.asarray(rgb, dtype=np.float32) / 255
    pixels -= [0.485, 0.456, 0.406]
    pixels /= [0.229, 0.224, 0.225]
    padded = np.zeros((1, 3, 1024, 1024), dtype=np.float32)
    padded[0, :, :rh, :rw] = pixels.transpose(2, 0, 1)

    encoder, decoder = _sessions
    embedding, position = encoder.run(None, {"pixel_values": padded})
    scores, masks = decoder.run(None, {
        "image_embeddings": embedding,
        "image_positional_embeddings": position,
        "input_points": np.array([[[[x * rw / w, y * rh / h]]]], dtype=np.float32),
        "input_labels": np.ones((1, 1, 1), dtype=np.int64),
    })
    logits = Image.fromarray(masks[0, 0, scores[0, 0].argmax()])
    logits = logits.resize((1024, 1024), Image.Resampling.BILINEAR).crop((0, 0, rw, rh))
    return np.asarray(logits.resize((w, h), Image.Resampling.BILINEAR)) > 0
