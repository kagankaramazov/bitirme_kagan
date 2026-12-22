"""Listen on Windows and run the same robot in Gazebo through Docker."""

import argparse
from base64 import b64decode
from collections import deque
from contextlib import nullcontext
from datetime import datetime
import json
from pathlib import Path
from queue import Empty, Full, Queue
import re
import subprocess
from threading import Event, Lock, Thread
from time import monotonic
from uuid import uuid4
import wave
import winsound

import numpy as np
import sounddevice as sd
from faster_whisper import WhisperModel


ROOT = Path(__file__).resolve().parents[1]
RATE = 16000
BLOCK = 640
PHRASE = 'Pardon, aksesuar reyonu nerede?'


def is_accessories_question(text):
    plain = text.lower().translate(str.maketrans('ıöüçğş', 'ioucgs')).replace('\u0307', '')
    words = re.findall(r'[a-z]+', plain)
    return ('aksesuar' in words and any(word.startswith('reyon') for word in words)
            and any(word in {'nerede', 'nerde'} for word in words))


class Utterance:
    def __init__(self, level):
        self.level = level
        self.leading = deque(maxlen=6)
        self.blocks = []
        self.voiced = self.quiet = 0

    def push(self, block):
        voice = float(np.sqrt(np.mean(block * block))) >= self.level
        if not self.blocks and not voice:
            self.leading.append(block)
            return None
        if not self.blocks:
            self.blocks.extend(self.leading)
            self.leading.clear()
        self.blocks.append(block)
        self.voiced += int(voice)
        self.quiet = 0 if voice else self.quiet + 1
        if self.quiet < 11 and len(self.blocks) < 95:
            return None
        speech = np.concatenate(self.blocks) if self.voiced >= 3 else None
        self.blocks.clear()
        self.voiced = self.quiet = 0
        return speech


def transcribe(model, source):
    segments, _ = model.transcribe(source, language='tr', beam_size=2, without_timestamps=True,
                                   condition_on_previous_text=False, temperature=0.0,
                                   hotwords='aksesuar, reyon')
    return ' '.join(segment.text.strip() for segment in segments).strip()


def read_replay(path):
    with wave.open(str(path), 'rb') as audio:
        if (audio.getframerate(), audio.getnchannels(), audio.getsampwidth()) != (RATE, 1, 2):
            raise ValueError('WAV kaydı 16 kHz, mono ve 16 bit PCM olmalı.')
        return np.frombuffer(audio.readframes(audio.getnframes()), dtype='<i2').astype(np.float32) / 32768


def verify(events):
    def find_after(start, name, text=''):
        for index in range(start, len(events)):
            event, caption = events[index]
            if event == name and text in caption:
                return index
        raise RuntimeError(f'Beklenen olay eksik: {name} {text}')

    speech_cut = find_after(0, 'BARGE_IN', 'konuşması kesildi')
    first_answer = find_after(speech_cut + 1, 'ANSWER', 'Aksesuar reyonu')
    repeated = find_after(first_answer + 1, 'DIRECTIONS')
    movement_cut = find_after(repeated + 1, 'BARGE_IN', 'Hareket durdu')
    second_answer = find_after(movement_cut + 1, 'ANSWER', 'Aksesuar reyonu')
    motion_resumed = find_after(second_answer + 1, 'NAVIGATION_RESUMED')
    if events[movement_cut][1].split()[-1] != events[motion_resumed][1].split()[-1]:
        raise RuntimeError('Robot kesintiden sonra farklı bir ara hedefe geçti.')
    find_after(motion_resumed + 1, 'MISSION_COMPLETE')


def run(args, model, output):
    chunks = Queue(maxsize=30)
    replays = Queue()
    replay_audio = read_replay(args.replay) if args.replay else None
    events = []
    ready = Event()
    finished = Event()
    log_lock = Lock()
    container = f'bitirme-mikrofon-{uuid4().hex[:10]}'
    utterance = Utterance(args.level)

    def capture(data, frames, timing, status):
        try:
            chunks.put_nowait((monotonic(), data[:, 0].copy()))
        except Full:
            pass

    def log(line):
        with log_lock, (output / 'microphone.txt').open('a', encoding='utf-8') as file:
            print(line, flush=True)
            print(line, file=file)

    def receive(stream):
        prompted = set()
        voice_file = output / 'tts-current.wav'
        try:
            for line in stream:
                try:
                    message = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if 'audio' in message:
                    if not args.mute:
                        winsound.PlaySound(None, 0)
                        if message['audio']:
                            voice_file.write_bytes(b64decode(message['audio']))
                            winsound.PlaySound(str(voice_file), winsound.SND_FILENAME |
                                               winsound.SND_ASYNC | winsound.SND_NODEFAULT)
                    continue
                event = message['event']
                caption = message.get('caption', '')
                events.append((event, caption))
                log(f'{event}  {caption}')
                if event == 'INPUT_READY':
                    ready.set()
                if event in {'DIRECTIONS', 'NAVIGATING'} and event not in prompted:
                    prompted.add(event)
                    if args.replay:
                        replays.put(None)
                    else:
                        when = 'Robot konuşuyor' if event == 'DIRECTIONS' else 'Robot hareket ediyor'
                        log(f'{when}. Şimdi söyle: {PHRASE}')
        except Exception as error:
            log(f'Demo akışı hatası: {error}')
        finally:
            finished.set()

    mode = 'WAV tekrar oynatımı' if args.replay else 'Canlı Windows mikrofonu'
    log(f'Giriş kaynağı: {mode}')
    deadline = monotonic() + 180
    last_command = float('-inf')
    input_stream = nullcontext() if args.replay else sd.InputStream(
        samplerate=RATE, blocksize=BLOCK, channels=1, dtype='float32', device=args.input, callback=capture)
    command = ['docker', 'run', '--rm', '--pull=never', '-i', '--name', container,
               '-e', 'DEMO_INPUT=replay' if args.replay else 'DEMO_INPUT=microphone',
               '--shm-size=512m', '--mount', f'type=bind,source={output},destination=/artifacts',
               args.image, 'bash', 'scripts/record_demo.sh', '--live']
    with (output / 'container-stderr.txt').open('w', encoding='utf-8') as stderr, input_stream:
        proc = subprocess.Popen(command, cwd=ROOT, text=True, encoding='utf-8', errors='replace',
                                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=stderr)
        reader = Thread(target=receive, args=(proc.stdout,), daemon=True)
        reader.start()
        try:
            while not ready.wait(0.2):
                if finished.is_set() or monotonic() > deadline:
                    raise RuntimeError('Gazebo mikrofon oturumu hazır olmadı.')
            proc.stdin.write('guide\n')
            proc.stdin.flush()
            while not finished.is_set() and monotonic() < deadline:
                try:
                    if args.replay:
                        replays.get(timeout=0.15)
                        source = replay_audio
                    else:
                        stamp, block = chunks.get(timeout=0.15)
                        if monotonic() - stamp > 0.6:
                            continue
                        source = utterance.push(block)
                        if source is None:
                            continue
                except Empty:
                    continue
                heard = transcribe(model, source)
                if heard:
                    log(f'ASR  {heard}')
                if is_accessories_question(heard) and monotonic() - last_command >= 2.0:
                    proc.stdin.write('accessories\n')
                    proc.stdin.flush()
                    last_command = monotonic()
                    log('MIKROFON_KOMUTU  aksesuar')
            if not finished.is_set():
                raise RuntimeError('Gazebo oturumu zamanında tamamlanmadı.')
            if proc.wait(timeout=10):
                raise RuntimeError('Gazebo oturumu hata ile kapandı.')
            verify(events)
            log('PASS  Her iki sesli kesinti cevaplandı ve görev tamamlandı.')
        finally:
            proc.stdin.close()
            try:
                proc.wait(timeout=6)
            except subprocess.TimeoutExpired:
                subprocess.run(['docker', 'stop', '--time', '2', container], check=False)
                proc.wait(timeout=6)
            reader.join(timeout=2)
            if not args.mute:
                winsound.PlaySound(None, 0)
                (output / 'tts-current.wav').unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True, type=Path, help='Yerel faster-whisper model klasörü')
    parser.add_argument('--device', choices=['cpu', 'cuda'], default='cpu', help='Whisper aygıtı')
    parser.add_argument('--input', type=int, help='Windows mikrofon aygıt numarası')
    parser.add_argument('--level', type=float, default=0.012, help='Mikrofon RMS konuşma eşiği')
    parser.add_argument('--image', default='bitirme-mikrofon:local')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--mute', action='store_true', help='Windows hoparlöründen robot sesini oynatma')
    parser.add_argument('--wait', action='store_true', help='Hazırlık bitince Enter ile başla')
    parser.add_argument('--replay', type=Path, help='Doğrulama için mikrofona alternatif WAV dosyası')
    args = parser.parse_args()
    if not (args.model / 'model.bin').is_file() or (args.replay and not args.replay.is_file()):
        parser.error('Model veya WAV dosyası bulunamadı.')
    if not 0 < args.level < 1:
        parser.error('--level 0 ile 1 arasında olmalı.')
    output = (args.output or ROOT / 'artifacts' / f"gazebo_mikrofon_{datetime.now():%Y%m%d_%H%M%S}").resolve()
    output.mkdir(parents=True, exist_ok=False)
    print(f'Kayıt klasörü: {output}', flush=True)
    print(f'Yerel Türkçe konuşma tanıma yükleniyor ({args.device})…', flush=True)
    compute_type = 'int8_float16' if args.device == 'cuda' else 'int8'
    model = WhisperModel(str(args.model), device=args.device, compute_type=compute_type, cpu_threads=4,
                         local_files_only=True)
    transcribe(model, np.zeros(RATE, dtype=np.float32))
    if args.wait:
        input('Hazır. Gazebo demosunu başlatmak için Enter’a bas. ')
    run(args, model, output)


if __name__ == '__main__':
    main()
