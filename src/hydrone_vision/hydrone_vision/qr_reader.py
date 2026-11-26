"""QR reading without ROS: frame in, decoded texts out.

Decoders, all OpenCV 4.5.4 with contrib (the Nano's image):
  crop     (default) finds dark squarish high-contrast blobs, then decodes each
           one as an upscaled crop with wechat. The full-frame detectors give
           up on a 10 cm code past ~0.75 m (2-3 px per module), and wechat on
           the whole frame costs ~1 s on a noisy wall; this stays cheap when
           nothing is in view (Nano: 17 ms empty, 39 ms with a code)
  opencv   cv2.QRCodeDetector on the whole frame. Detects but never decodes on
           the Nano: its OpenCV has no quirc
  wechat   cv2.wechat_qrcode_WeChatQRCode on the whole frame, no CNN models

`Reader` keeps only the texts in `accept` (the Phase 4 letters A-E by default)
and says which of them are new. Anything else it decodes goes to `others`, so
an unexpected code in the arena shows up in the log instead of vanishing.
"""

import cv2
import numpy as np

LETTERS = ('A', 'B', 'C', 'D', 'E')


def _blobs(gray, s, min_px, max_px):
    """Squarish dark blobs at 1/s resolution, as boxes in full-res pixels."""
    g = gray if s == 1 else cv2.resize(gray, None, fx=1 / s, fy=1 / s, interpolation=cv2.INTER_AREA)
    g = cv2.GaussianBlur(g, (3, 3), 0)     # sensor noise would turn into specks below
    bw = cv2.adaptiveThreshold(g, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV, 31, 10)
    # the modules of a code merge into one blob, noise specks mostly don't
    bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    cs, _ = cv2.findContours(bw, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cs:
        x, y, w, h = cv2.boundingRect(c)
        if not (min_px <= w * s <= max_px and min_px <= h * s <= max_px) or max(w, h) > 2.5 * min(w, h):
            continue
        if cv2.contourArea(c) >= 0.45 * w * h:
            out.append((x * s, y * s, w * s, h * s))
    return out


def _flips(patch):
    """Black/white flips per line across the middle of a patch, the fewer way.
    A code flips ~4-10 times (21 modules); a blotch or a shadow ~2."""
    # 42..96 px: never so small the modules blur away (the box can be the whole sheet)
    n = int(np.clip(max(patch.shape), 42, 96))
    p = cv2.GaussianBlur(cv2.resize(patch, (n, n), interpolation=cv2.INTER_AREA), (3, 3), 0)
    bw = cv2.adaptiveThreshold(p, 1, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY, 31, 5)
    mid = bw[n // 4:3 * n // 4].astype(np.int8)
    return min(np.abs(np.diff(mid, axis=1)).sum(1).mean(), np.abs(np.diff(mid.T, axis=1)).sum(1).mean())


def candidates(gray, max_n=3, min_px=18, max_px=420):
    """Boxes (x, y, w, h) that could be a code, most contrasted first.

    Full res finds far codes (2-3 px modules); half res finds near ones, whose
    white modules are too wide for the closing to bridge. Up close the finder
    squares show up as blobs of their own (1/3 of the code): a box inside one
    up to 4x its size is dropped. A small code inside a big noisy blob is not."""
    boxes = sorted(_blobs(gray, 1, min_px, max_px) + _blobs(gray, 2, 60, max_px),
                   key=lambda b: -b[2] * b[3])
    out = []
    for x, y, w, h in boxes:
        cx, cy = x + w / 2, y + h / 2
        if any(b[1] <= cx <= b[1] + b[3] and b[2] <= cy <= b[2] + b[4] and max(b[3], b[4]) <= 4 * max(w, h)
               for b in out):
            continue
        patch = gray[y:y + h, x:x + w]
        std = float(patch.std())
        # flat (dark board, shadow) or smooth (blotches) is no code
        if std > 18 and _flips(patch) >= 3.5:
            out.append((std, x, y, w, h))
    out.sort(reverse=True)
    return [b[1:] for b in out[:max_n]]


def make_decoder(backend='crop'):
    """A function gray image -> list of decoded strings (empty ones dropped)."""
    if backend == 'opencv':
        det = cv2.QRCodeDetector()

        def decode(gray):
            ok, texts, _, _ = det.detectAndDecodeMulti(gray)
            return [t for t in texts if t] if ok else []
        return decode
    if backend == 'wechat':
        det = cv2.wechat_qrcode_WeChatQRCode()

        def decode(gray):
            texts, _ = det.detectAndDecode(gray)
            return [t for t in texts if t]
        return decode
    if backend == 'crop':
        we = cv2.wechat_qrcode_WeChatQRCode()

        def decode(gray):
            found = []
            H, W = gray.shape
            for x, y, w, h in candidates(gray):
                m = int(0.35 * max(w, h))          # room for the quiet zone
                crop = gray[max(y - m, 0):min(y + h + m, H), max(x - m, 0):min(x + w + m, W)]
                k = min(max(160.0 / max(w, h), 1.0), 6.0)
                crop = cv2.resize(crop, None, fx=k, fy=k, interpolation=cv2.INTER_CUBIC)
                # wechat only: the Nano's OpenCV has no quirc, its QRCodeDetector never decodes
                r, _ = we.detectAndDecode(crop)
                if r and r[0]:
                    found.append(r[0])
            return found
        return decode
    raise ValueError(f'qr backend {backend!r}: crop, opencv or wechat')


def normalize(text):
    return text.strip().upper()


class Reader:
    def __init__(self, backend='crop', accept=LETTERS):
        self.decode = make_decoder(backend)
        self.accept = tuple(accept)
        self.seen = []          # accepted, in reading order
        self.others = set()     # decoded but not accepted

    def read(self, frame):
        """Decode one BGR or gray frame. Returns (new accepted, new others)."""
        gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        new, odd = [], []
        for t in map(normalize, self.decode(gray)):
            if t in self.accept:
                if t not in self.seen:
                    self.seen.append(t)
                    new.append(t)
            elif t not in self.others:
                self.others.add(t)
                odd.append(t)
        return new, odd
