#!/usr/bin/env python3
"""make_voice_set.py — 음성 명령 시험 음성을 만든다 (음성 가상환경 voice_venv 의 파이썬으로)

  ~/capstone_ws/voice_venv/bin/python tools/make_voice_set.py [출력폴더]   기본 ~/capstone_ws/voice_data/set
  검증 세트: ... make_voice_set.py ~/capstone_ws/voice_data/heldout --cases docs/voice_compare/cases_heldout.json --fleurs-skip 30

  문장   docs/voice_compare/cases.json (정답은 사람이 적음)
  목소리 Windows Heami (로컬 SAPI, 보통 빠르기 · 빠르게) + edge-tts 3 (SunHi 여 · InJoon 남 · Hyunsu 남)
         edge-tts 는 Microsoft 온라인 음성합성이라 문장 글자가 그쪽으로 간다 (무료, 개인정보 없음)
  잡음   없음 · 보통 (SNR 10 dB) · 시끄러움 (SNR 3 dB) — 엔진처럼 낮게 웅웅대는 소리 + 바람 같은 넓은 잡음
  더해   말 없는 잡음만 6 개, 공개 실제 음성 FLEURS 한국어 dev 30 개 (CC BY 4.0, 명령이 아닌 말)
  출력   <출력>/*.wav (16 kHz 모노) + <출력>/set.jsonl
"""
import asyncio
import csv
import io
import json
import os
import subprocess

import numpy as np
import soundfile as sf

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SR = 16000
EDGE = [('sunhi', 'ko-KR-SunHiNeural'), ('injoon', 'ko-KR-InJoonNeural'), ('hyunsu', 'ko-KR-HyunsuMultilingualNeural')]
HEAMI = [('heami', 0), ('heami_fast', 3)]
NOISE = [('clean', None), ('snr10', 10.0), ('snr3', 3.0)]
FLEURS = os.path.expanduser('~/capstone_ws/voice_data/fleurs')
RNG = np.random.default_rng(7)


def to16k(x, sr):
    if x.ndim > 1:
        x = x.mean(axis=1)
    if sr != SR:
        k = max(1, int(round(sr / SR)))
        if k > 1:                                     # 간단한 저역통과 (이동평균) 뒤 선형보간
            x = np.convolve(x, np.ones(k) / k, mode='same')
        t = np.arange(int(len(x) * SR / sr)) * (sr / SR)
        x = np.interp(t, np.arange(len(x)), x)
    return x.astype(np.float32)


def pad(x, a=0.4, b=0.5):
    return np.concatenate([np.zeros(int(a * SR), np.float32), x, np.zeros(int(b * SR), np.float32)])


def boat_noise(n):
    """엔진 웅웅 (60·120 Hz 근처 + 갈색 잡음) + 바람 (흰 잡음 약간)"""
    t = np.arange(n) / SR
    f0 = 58 + 3 * np.sin(2 * np.pi * 0.3 * t)
    hum = 0.6 * np.sin(2 * np.pi * np.cumsum(f0) / SR) + 0.3 * np.sin(4 * np.pi * np.cumsum(f0) / SR)
    brown = np.cumsum(RNG.standard_normal(n))
    brown = brown - np.convolve(brown, np.ones(4000) / 4000, mode='same')
    brown /= np.std(brown) + 1e-9
    white = RNG.standard_normal(n)
    z = hum + 0.8 * brown + 0.3 * white
    return (z / (np.std(z) + 1e-9)).astype(np.float32)


def add_noise(x, snr):
    if snr is None:
        return x
    sp = x[np.abs(x) > 0.02 * np.max(np.abs(x))]
    p_s = np.mean(sp ** 2) if len(sp) else np.mean(x ** 2)
    nz = boat_noise(len(x))
    y = x + nz * np.sqrt(p_s / (10 ** (snr / 10.0)))
    return (y / max(1.0, np.max(np.abs(y)) / 0.95)).astype(np.float32)


def heami(text, rate, path_wsl):
    txt = path_wsl[:-4] + '.txt'
    open(txt, 'w', encoding='utf-8').write(text)       # 한글은 UTF-8 파일로 넘긴다 (콘솔 인코딩을 피함)
    win = subprocess.run(['wslpath', '-w', path_wsl], capture_output=True, text=True).stdout.strip()
    wtx = subprocess.run(['wslpath', '-w', txt], capture_output=True, text=True).stdout.strip()
    ps = ("Add-Type -AssemblyName System.Speech; $s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
          "$s.SelectVoice('Microsoft Heami Desktop'); $s.Rate = %d; "
          "$f = New-Object System.Speech.AudioFormat.SpeechAudioFormatInfo(16000, "
          "[System.Speech.AudioFormat.AudioBitsPerSample]::Sixteen, [System.Speech.AudioFormat.AudioChannel]::Mono); "
          "$s.SetOutputToWaveFile('%s', $f); $s.Speak((Get-Content -Raw -Encoding UTF8 '%s')); $s.Dispose()"
          % (rate, win, wtx))
    subprocess.run(['powershell.exe', '-NoProfile', '-Command', ps], check=True, capture_output=True)
    os.remove(txt)
    x, sr = sf.read(path_wsl)
    return to16k(x, sr)


async def edge(text, voice):
    import edge_tts
    buf = io.BytesIO()
    async for ch in edge_tts.Communicate(text, voice).stream():
        if ch['type'] == 'audio':
            buf.write(ch['data'])
    buf.seek(0)
    x, sr = sf.read(buf)
    return to16k(x, sr)


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('out', nargs='?', default='~/capstone_ws/voice_data/set')
    ap.add_argument('--cases', default=os.path.join(ROOT, 'docs', 'voice_compare', 'cases.json'))
    ap.add_argument('--fleurs-skip', type=int, default=0, help='FLEURS 앞 문장 몇 개를 건너뜀 (검증 세트는 30)')
    a = ap.parse_args()
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    cases = json.load(open(a.cases, encoding='utf-8'))['cases']
    rows = []

    def save(name, x, meta):
        sf.write(os.path.join(out, name), x, SR, subtype='PCM_16')
        rows.append(dict(meta, file=name))

    for c in cases:
        voices = []
        for tag, rate in HEAMI:
            tmp = os.path.join(out, '_tmp.wav')
            voices.append((tag, heami(c['text'], rate, tmp)))
        for tag, v in EDGE:
            voices.append((tag, asyncio.run(edge(c['text'], v))))
        for tag, x in voices:
            x = pad(x / (np.max(np.abs(x)) + 1e-9) * 0.8)
            for nt, snr in NOISE:
                save('%s_%s_%s.wav' % (c['id'], tag, nt), add_noise(x, snr),
                     {'id': c['id'], 'group': c['group'], 'text': c['text'], 'expect': c['expect'],
                      'voice': tag, 'noise': nt, 'source': 'tts'})
        print(c['id'], c['text'], flush=True)
    if os.path.exists(os.path.join(out, '_tmp.wav')):
        os.remove(os.path.join(out, '_tmp.wav'))

    for i in range(6):                                   # 말 없는 잡음만
        x = boat_noise(int(2.0 * SR)) * (0.05 if i < 3 else 0.3)
        save('noise_%d.wav' % i, x.astype(np.float32),
             {'id': 'noise%d' % i, 'group': '잡음만', 'text': '', 'expect': None, 'voice': '-',
              'noise': 'quiet' if i < 3 else 'loud', 'source': 'noise'})

    tsv = os.path.join(FLEURS, 'dev.tsv')
    if os.path.exists(tsv):                              # 공개 실제 음성 (명령 아님)
        idx = {f: os.path.join(dp, f) for dp, _, fs in os.walk(os.path.join(FLEURS, 'dev')) for f in fs}
        seen, n = set(), 0
        for r in csv.reader(open(tsv, encoding='utf-8'), delimiter='\t'):
            if r[0] in seen or r[1] not in idx:
                continue
            seen.add(r[0])
            if len(seen) <= a.fleurs_skip:
                continue
            x, sr = sf.read(idx[r[1]])
            x = to16k(x, sr)[: 8 * SR]
            save('fleurs_%s.wav' % r[0], x, {'id': 'fleurs_' + r[0], 'group': '실제 사람 말 (명령 아님)',
                                             'text': r[2], 'expect': None, 'voice': 'fleurs', 'noise': 'real',
                                             'source': 'fleurs'})
            n += 1
            if n >= 30:
                break
    with open(os.path.join(out, 'set.jsonl'), 'w', encoding='utf-8') as f:
        for r in rows:
            f.write(json.dumps(r, ensure_ascii=False) + '\n')
    print('저장 : %s  (%d 개)' % (out, len(rows)))


if __name__ == '__main__':
    main()
