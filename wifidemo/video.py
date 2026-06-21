#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.9"
# dependencies = [
#   "numpy",
# ]
# ///
"""
Stream a video file (mp4/webm/anything ffmpeg can read) to the Pico W NTSC
generator over WiFi, frame by frame.

ffmpeg decodes + scales + greyscales + resamples fps in one pass and pipes raw
8-bit gray frames to us. Each frame -> NTSC field (sync/porch baked in) -> packed
32-bit words -> TCP, matching the Pico sketch exactly.

Requires ffmpeg on PATH.

Run with uv (no manual pip):
    uv run send_video.py clip.mp4 --ip 192.168.1.50 --fps 15
    uv run send_video.py clip.webm --ip 192.168.1.50 --fps 10 --loop
    ./send_video.py clip.mp4            # if chmod +x

Notes:
  - 240p / 3-bit output is the medium; high fps over WiFi is limited. 10-20 fps
    is realistic. Start low.
  - --contrast/--brightness let you pre-grade since 3-bit has only ~6 visible greys.
"""

import socket, struct, subprocess, sys, argparse, time, shutil
import numpy as np

# ---- must match the Pico sketch ----
LINE_SAMPLES = 794
SYNC_N, FP_N, BP_N = 59, 19, 59
ACTIVE_N = LINE_SAMPLES - SYNC_N - FP_N - BP_N          # 657
TOTAL_LINES, ACTIVE_LINES = 262, 240
VSYNC_LINES, BLANK_TOP = 3, 13
SAMPLES_PER_WORD = 10
CODE_SYNC, CODE_BLACK, CODE_WHITE = 0, 2, 7

FRAME_W, FRAME_H = ACTIVE_N, ACTIVE_LINES
FRAME_BYTES = FRAME_W * FRAME_H

# precompute the constant (non-active) parts once -----------------------------
def _line_template(active_row):
    line = np.empty(LINE_SAMPLES, dtype=np.uint8)
    i = 0
    line[i:i+FP_N]=CODE_BLACK; i+=FP_N
    line[i:i+SYNC_N]=CODE_SYNC; i+=SYNC_N
    line[i:i+BP_N]=CODE_BLACK; i+=BP_N
    line[i:i+ACTIVE_N]=CODE_BLACK if active_row is None else active_row; i+=ACTIVE_N
    return line

def _vsync_line():
    line=np.empty(LINE_SAMPLES,dtype=np.uint8)
    n=LINE_SAMPLES-FP_N
    line[:n]=CODE_SYNC; line[n:]=CODE_BLACK
    return line

_VSYNC = _vsync_line()
_BLANK = _line_template(None)
_BOTTOM = TOTAL_LINES - VSYNC_LINES - BLANK_TOP - ACTIVE_LINES

def luma_to_code(v):
    lo, hi = CODE_BLACK, CODE_WHITE
    return np.clip(np.round(lo + (v/255.0)*(hi-lo)), lo, hi).astype(np.uint8)

def frame_to_payload(gray):  # gray: (H, W) uint8
    codes = luma_to_code(gray)  # (240, 657)
    samples = np.empty(LINE_SAMPLES*TOTAL_LINES, dtype=np.uint8)
    idx=0
    for _ in range(VSYNC_LINES):
        samples[idx:idx+LINE_SAMPLES]=_VSYNC; idx+=LINE_SAMPLES
    for _ in range(BLANK_TOP):
        samples[idx:idx+LINE_SAMPLES]=_BLANK; idx+=LINE_SAMPLES
    for y in range(ACTIVE_LINES):
        line=samples[idx:idx+LINE_SAMPLES]
        line[:FP_N]=CODE_BLACK
        line[FP_N:FP_N+SYNC_N]=CODE_SYNC
        line[FP_N+SYNC_N:FP_N+SYNC_N+BP_N]=CODE_BLACK
        line[FP_N+SYNC_N+BP_N:]=codes[y]
        idx+=LINE_SAMPLES
    for _ in range(_BOTTOM):
        samples[idx:idx+LINE_SAMPLES]=_BLANK; idx+=LINE_SAMPLES
    return pack_words(samples)

def pack_words(samples):
    n=len(samples); nwords=(n+SAMPLES_PER_WORD-1)//SAMPLES_PER_WORD
    pad=nwords*SAMPLES_PER_WORD-n
    if pad: samples=np.concatenate([samples,np.zeros(pad,dtype=np.uint8)])
    s=samples.reshape(nwords,SAMPLES_PER_WORD).astype(np.uint32)
    w=np.zeros(nwords,dtype=np.uint32)
    for i in range(SAMPLES_PER_WORD):
        w |= (s[:,i]&0x7)<<(i*3)
    return w.tobytes()

def ffmpeg_cmd(path, fps, contrast, brightness):
    # eq filter for pre-grading; scale to active size; gray output
    vf=(f"fps={fps},scale={FRAME_W}:{FRAME_H}:flags=lanczos,"
        f"eq=contrast={contrast}:brightness={brightness},format=gray")
    return ["ffmpeg","-hide_banner","-loglevel","error","-re" if False else "-nostdin",
            "-i",path,"-vf",vf,"-f","rawvideo","-pix_fmt","gray","-"]

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("video")
    ap.add_argument("--ip",default="192.168.1.50")
    ap.add_argument("--port",type=int,default=5005)
    ap.add_argument("--fps",type=float,default=12.0,help="target frames/sec to send")
    ap.add_argument("--loop",action="store_true")
    ap.add_argument("--contrast",type=float,default=1.0)
    ap.add_argument("--brightness",type=float,default=0.0)
    args=ap.parse_args()

    if not shutil.which("ffmpeg"):
        sys.exit("ffmpeg not found on PATH")

    frame_period=1.0/args.fps
    with socket.create_connection((args.ip,args.port),timeout=5) as s:
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        while True:
            proc=subprocess.Popen(ffmpeg_cmd(args.video,args.fps,args.contrast,args.brightness),
                                  stdout=subprocess.PIPE)
            n=0; t0=time.time()
            try:
                while True:
                    raw=proc.stdout.read(FRAME_BYTES)
                    if len(raw)<FRAME_BYTES:
                        break
                    gray=np.frombuffer(raw,dtype=np.uint8).reshape(FRAME_H,FRAME_W)
                    payload=frame_to_payload(gray)
                    s.sendall(struct.pack("<I",len(payload)))
                    s.sendall(payload)
                    n+=1
                    # pace to target fps
                    target=t0+n*frame_period
                    dt=target-time.time()
                    if dt>0: time.sleep(dt)
            finally:
                proc.stdout.close(); proc.wait()
            elapsed=time.time()-t0
            print(f"sent {n} frames in {elapsed:.1f}s ({n/max(elapsed,1e-3):.1f} fps actual)")
            if not args.loop:
                break

if __name__=="__main__":
    main()
