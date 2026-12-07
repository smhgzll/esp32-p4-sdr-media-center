#!/usr/bin/env python3
"""
Test vectors for test_alac.c: a stereo and a mono 16-bit 44.1 kHz signal (sines, noise, silence, full-scale square,
identical channels, a partial last frame) encoded by ffmpeg's ALAC encoder at several settings.

  python3 alac_vectors.py OUTDIR      (needs numpy and ffmpeg)

Writes OUTDIR/<name>.pkt (u8[24] magic cookie, u32 LE count, then per packet u32 LE size + data) and OUTDIR/<name>.pcm
(the original interleaved int16 LE samples).
"""
import os
import struct
import subprocess
import sys
import wave

import numpy as np


def signal():
    fs = 44100
    n = fs * 3
    t = np.arange(n) / fs
    L = 0.4 * np.sin(2 * np.pi * 440 * t) + 0.2 * np.sin(2 * np.pi * 3150 * t)
    R = 0.3 * np.sin(2 * np.pi * 660 * t + 1) + 0.05 * np.random.RandomState(1).randn(n)
    L[fs // 2:fs] = 0
    R[fs // 2:fs] = 0  # silence: runs of zeros
    a, b = int(1.2 * fs), int(1.4 * fs)
    L[a:b] = np.sign(np.sin(2 * np.pi * 100 * t[a:b])) * 0.999  # full-scale square
    a, b = int(1.5 * fs), int(1.8 * fs)
    R[a:b] = np.random.RandomState(2).uniform(-1, 1, b - a)  # full-scale noise (escape codes)
    a, b = int(2.0 * fs), int(2.3 * fs)
    L[a:b] = R[a:b]  # identical channels
    x = np.stack([L, R], 1)
    x = np.clip(np.round(x * 32767), -32768, 32767).astype('<i2')
    return fs, x[: n - 1234]  # partial last frame


def write_wav(path, fs, x):
    w = wave.open(path, 'wb')
    w.setnchannels(x.shape[1])
    w.setsampwidth(2)
    w.setframerate(fs)
    w.writeframes(x.tobytes())
    w.close()


def caf_packets(path):
    d = open(path, 'rb').read()
    assert d[:4] == b'caff'
    pos = 8
    cookie = None
    sizes = []
    data = None
    while pos + 12 <= len(d):
        typ = d[pos:pos + 4]
        size = struct.unpack('>q', d[pos + 4:pos + 12])[0]
        body = d[pos + 12: pos + 12 + size] if size >= 0 else d[pos + 12:]
        if typ == b'kuki':
            # ALAC cookie, possibly wrapped in 'frma' / 'alac' atoms
            k = body
            i = k.find(b'\x00\x00\x00\x24alac')  # the 36-byte 'alac' atom: size, type, version/flags, cookie
            if i >= 0:
                k = k[i + 12: i + 12 + 24]
            cookie = k[:24]
        elif typ == b'pakt':
            npk = struct.unpack('>q', body[:8])[0]
            p = 24
            for _ in range(npk):
                v = 0
                while True:
                    c = body[p]
                    p += 1
                    v = (v << 7) | (c & 0x7F)
                    if not c & 0x80:
                        break
                sizes.append(v)
        elif typ == b'data':
            data = body[4:]  # edit count
        if size < 0:
            break
        pos += 12 + size
    assert cookie and sizes and data is not None, path
    pk = []
    off = 0
    for s in sizes:
        pk.append(data[off:off + s])
        off += s
    return cookie, pk


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '.'
    os.makedirs(out, exist_ok=True)
    fs, x = signal()
    write_wav(os.path.join(out, 'src.wav'), fs, x)
    write_wav(os.path.join(out, 'mono.wav'), fs, x[:, :1].copy())
    cases = [
        ('l0', 'src.wav', ['-compression_level', '0']),
        ('l1', 'src.wav', ['-compression_level', '1']),
        ('l2', 'src.wav', ['-compression_level', '2']),
        ('lpc30', 'src.wav', ['-min_prediction_order', '1', '-max_prediction_order', '30']),
        ('mono', 'mono.wav', []),
    ]
    for name, src, opts in cases:
        caf = os.path.join(out, name + '.caf')
        subprocess.check_call(['ffmpeg', '-loglevel', 'error', '-y', '-i', os.path.join(out, src), '-c:a', 'alac']
                              + opts + ['-f', 'caf', caf])
        cookie, pk = caf_packets(caf)
        with open(os.path.join(out, name + '.pkt'), 'wb') as f:
            f.write(cookie)
            f.write(struct.pack('<I', len(pk)))
            for p in pk:
                f.write(struct.pack('<I', len(p)))
                f.write(p)
        pcm = x if src == 'src.wav' else x[:, :1].copy()
        open(os.path.join(out, name + '.pcm'), 'wb').write(pcm.tobytes())
        print(name, len(pk), 'packets')


if __name__ == '__main__':
    main()
