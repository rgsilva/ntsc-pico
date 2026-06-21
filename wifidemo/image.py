#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.9"
# dependencies = [
#   "numpy",
#   "pillow",
# ]
# ///
"""
Send image(s) to the Pico W NTSC generator over WiFi.  (Option A: full packed field)

Run directly with uv (no manual pip):
    uv run send_image.py photo.jpg --ip 192.168.1.50
    uv run send_image.py --pattern bars --ip 192.168.1.50
    uv run send_image.py slideshow/ --ip 192.168.1.50 --interval 5   # folder loop
    ./send_image.py photo.jpg                                        # if chmod +x

Protocol (matches the Pico sketch):
    persistent TCP socket. Per frame: 4-byte little-endian length, then the packed
    field (10 x 3-bit samples per 32-bit word, little-endian) = FIELD_WORDS*4 bytes.
"""

import socket, struct, sys, argparse, time, os, glob
import numpy as np
from PIL import Image

# ---- must match the Pico sketch ----
LINE_SAMPLES = 794
SYNC_N, FP_N, BP_N = 59, 19, 59
ACTIVE_N = LINE_SAMPLES - SYNC_N - FP_N - BP_N          # 657
TOTAL_LINES, ACTIVE_LINES = 262, 240
VSYNC_LINES, BLANK_TOP = 3, 13
SAMPLES_PER_WORD = 10
CODE_SYNC, CODE_BLACK, CODE_WHITE = 0, 2, 7

def luma_to_code(v):
    lo, hi = CODE_BLACK, CODE_WHITE
    return np.clip(np.round(lo + (v/255.0)*(hi-lo)), lo, hi).astype(np.uint8)

def build_field(active_codes):
    samples = np.empty(LINE_SAMPLES*TOTAL_LINES, dtype=np.uint8)
    idx = 0
    def put_line(row):
        nonlocal idx
        samples[idx:idx+FP_N]=CODE_BLACK; idx+=FP_N
        samples[idx:idx+SYNC_N]=CODE_SYNC; idx+=SYNC_N
        samples[idx:idx+BP_N]=CODE_BLACK; idx+=BP_N
        samples[idx:idx+ACTIVE_N]=CODE_BLACK if row is None else row; idx+=ACTIVE_N
    def put_vsync():
        nonlocal idx
        n=LINE_SAMPLES-FP_N
        samples[idx:idx+n]=CODE_SYNC; idx+=n
        samples[idx:idx+FP_N]=CODE_BLACK; idx+=FP_N
    bottom=TOTAL_LINES-VSYNC_LINES-BLANK_TOP-ACTIVE_LINES
    for _ in range(VSYNC_LINES): put_vsync()
    for _ in range(BLANK_TOP): put_line(None)
    for y in range(ACTIVE_LINES): put_line(active_codes[y])
    for _ in range(bottom): put_line(None)
    assert idx==LINE_SAMPLES*TOTAL_LINES
    return samples

def pack_words(samples):
    n=len(samples); nwords=(n+SAMPLES_PER_WORD-1)//SAMPLES_PER_WORD
    pad=nwords*SAMPLES_PER_WORD-n
    if pad: samples=np.concatenate([samples,np.zeros(pad,dtype=np.uint8)])
    s=samples.reshape(nwords,SAMPLES_PER_WORD).astype(np.uint32)
    w=np.zeros(nwords,dtype=np.uint32)
    for i in range(SAMPLES_PER_WORD):
        w |= (s[:,i]&0x7)<<(i*3)
    return w.tobytes()

def image_to_payload(path):
    img=Image.open(path).convert("L").resize((ACTIVE_N,ACTIVE_LINES),Image.LANCZOS)
    return pack_words(build_field(luma_to_code(np.asarray(img,dtype=np.uint8))))

def bars_payload():
    codes=np.empty((ACTIVE_LINES,ACTIVE_N),dtype=np.uint8)
    for x in range(ACTIVE_N):
        codes[:,x]=CODE_BLACK+(x*6)//ACTIVE_N
    return pack_words(build_field(codes))

def send_one(sock, payload):
    sock.sendall(struct.pack("<I", len(payload)))
    sock.sendall(payload)

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("source", nargs="?", help="image file or folder")
    ap.add_argument("--ip", default="192.168.1.50")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--pattern", choices=["bars"])
    ap.add_argument("--interval", type=float, default=5.0, help="seconds between frames in folder mode")
    ap.add_argument("--loop", action="store_true", help="loop forever")
    args=ap.parse_args()

    if args.pattern=="bars":
        items=[("bars", bars_payload())]
    elif args.source and os.path.isdir(args.source):
        files=sorted(glob.glob(os.path.join(args.source,"*")))
        files=[f for f in files if f.lower().endswith((".png",".jpg",".jpeg",".bmp",".gif"))]
        if not files: ap.error("no images in folder")
        items=[(f, image_to_payload(f)) for f in files]
        print(f"slideshow: {len(items)} images")
    elif args.source:
        items=[(args.source, image_to_payload(args.source))]
    else:
        ap.error("provide an image, a folder, or --pattern bars")

    with socket.create_connection((args.ip,args.port),timeout=5) as s:
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        first=True
        while True:
            for name,payload in items:
                if not first: time.sleep(args.interval)
                send_one(s,payload)
                print(f"sent {name} ({len(payload)/1024:.1f} KB)")
                first=False
            if not args.loop and len(items)==1:
                break
            if not args.loop and len(items)>1:
                break
    print("done")

if __name__=="__main__":
    main()
