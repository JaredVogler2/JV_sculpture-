"""Independent QR decoders applied to rendered / photographed shadows.

Four real decoders are wrapped:
  cv2_aruco : OpenCV QRCodeDetectorAruco  (OpenCV, ArUco-style finder search)
  cv2_std   : OpenCV QRCodeDetector       (OpenCV legacy contour/flood-fill search)
  zxing     : zxing-cpp                   (independent implementation)
  zbar      : ZBar via pyzbar             (independent implementation)
They only ever receive pixel data.
"""
from __future__ import annotations

import cv2
import numpy as np

try:  # optional decoders: report availability instead of failing imports
    import zxingcpp
except Exception:  # pragma: no cover
    zxingcpp = None
try:
    from pyzbar import pyzbar
except Exception:  # pragma: no cover
    pyzbar = None

DECODERS = ("cv2_aruco", "cv2_std", "zxing", "zbar")
PRIMARY = ("cv2_aruco", "zxing", "zbar")      # used for acceptance statistics

_std = cv2.QRCodeDetector()
_aruco = cv2.QRCodeDetectorAruco()


def available() -> dict:
    return {"cv2_aruco": True, "cv2_std": True, "zxing": zxingcpp is not None, "zbar": pyzbar is not None,
            "opencv_version": cv2.__version__}


def decode_all(img: np.ndarray) -> dict[str, list[str]]:
    """Return every string decoded by each decoder from an 8-bit grey/BGR image."""
    if img.dtype != np.uint8:
        img = np.clip(img, 0, 255).astype(np.uint8)
    out: dict[str, list[str]] = {}
    try:
        txt = _aruco.detectAndDecode(img)[0]
        out["cv2_aruco"] = [txt] if txt else []
    except cv2.error:
        out["cv2_aruco"] = []
    try:
        txt = _std.detectAndDecode(img)[0]
        out["cv2_std"] = [txt] if txt else []
    except cv2.error:
        out["cv2_std"] = []
    out["zxing"] = ([r.text for r in zxingcpp.read_barcodes(img, formats=zxingcpp.BarcodeFormat.QRCode)]
                    if zxingcpp is not None else [])
    out["zbar"] = ([r.data.decode("utf-8", "replace") for r in pyzbar.decode(img, symbols=[pyzbar.ZBarSymbol.QRCODE])]
                   if pyzbar is not None else [])
    return out


def decode_flags(img: np.ndarray, payload: str) -> dict[str, bool]:
    """Exact-payload success per decoder."""
    res = decode_all(img)
    return {k: (payload in v) for k, v in res.items()}


def sample_modules(img: np.ndarray, corners_px: np.ndarray, n: int, quiet: float = 0.0) -> np.ndarray:
    """Mean grey level of every module given the 4 symbol corners (TL, TR, BR, BL) in pixels.

    Used for module-error maps: geometry comes from the optical layout, values
    from the rendered image (never from the reference bitmap).
    """
    size = 12
    dst = np.array([[0, 0], [n * size, 0], [n * size, n * size], [0, n * size]], dtype=np.float32)
    H = cv2.getPerspectiveTransform(corners_px.astype(np.float32), dst)
    warp = cv2.warpPerspective(img, H, (n * size, n * size), flags=cv2.INTER_AREA)
    core = warp.reshape(n, size, n, size)[:, 3:9, :, 3:9]       # central 50 % of each module
    return core.mean(axis=(1, 3))


SCAN_PYRAMID = (1.0, 0.7, 0.5, 0.35)


def scan_attempt(img: np.ndarray, payload: str, scales=SCAN_PYRAMID) -> dict:
    """One "scan attempt" = a decoder run over a small image pyramid.

    Real scanner apps work on successive preview frames at whatever size the
    symbol happens to have; a pyramid is the still-image equivalent.  Returns
    per-decoder success for the pyramid plus the native-scale-only result.
    """
    native = decode_flags(img, payload)
    best = dict(native)
    hit = {k: (1.0 if v else None) for k, v in native.items()}
    for sc in scales:
        if sc == 1.0 or all(best.values()):
            continue
        small = cv2.resize(img, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA)
        f = decode_flags(small, payload)
        for k, v in f.items():
            if v and not best[k]:
                best[k], hit[k] = True, sc
    return {"pyramid": best, "native": native, "scale_hit": hit}
