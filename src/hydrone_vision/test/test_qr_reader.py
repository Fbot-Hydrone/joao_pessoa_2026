"""qr_reader on the rulebook's own codes (Fig. 11): accepted once, the rest kept aside."""
import os

import cv2
import numpy as np
import pytest

from hydrone_vision.qr_reader import Reader

CODES = os.path.join(os.path.dirname(__file__), 'qr_codes')


def frame(*letters):
    img = np.full((480, 640), 200, np.uint8)
    for i, t in enumerate(letters):
        q = cv2.imread(os.path.join(CODES, f'{t}.png'), cv2.IMREAD_GRAYSCALE)
        img[100:250, 40 + i * 200:190 + i * 200] = cv2.resize(q, (150, 150))
    return img


# full-frame wechat (no CNN models) reads only one of two codes in a frame
@pytest.mark.parametrize('backend', ['crop', 'opencv'])
def test_each_letter_once(backend):
    r = Reader(backend)
    assert sorted(r.read(frame('A', 'C'))[0]) == ['A', 'C']
    assert r.read(frame('A', 'C')) == ([], [])
    assert r.read(cv2.cvtColor(frame('E'), cv2.COLOR_GRAY2BGR))[0] == ['E']
    assert r.seen[2] == 'E'


@pytest.mark.parametrize('backend', ['crop', 'opencv', 'wechat'])
def test_other_text_not_accepted(backend):
    r = Reader(backend, accept=('A',))
    assert r.read(frame('B')) == ([], ['B'])
    assert r.read(frame('B')) == ([], [])
    assert r.seen == []


def test_far_code_small_in_frame():
    # ~45 px, a 10 cm code at ~1.25 m: the full-frame detectors miss it
    img = np.full((480, 640), 150, np.uint8)
    q = cv2.imread(os.path.join(CODES, 'D.png'), cv2.IMREAD_GRAYSCALE)
    img[300:345, 400:445] = cv2.resize(q, (45, 45), interpolation=cv2.INTER_AREA)
    assert Reader('crop').read(img)[0] == ['D']


def test_empty_wall():
    assert Reader().read(np.full((480, 640), 120, np.uint8)) == ([], [])


def test_bad_backend():
    with pytest.raises(ValueError):
        Reader('zbar')
