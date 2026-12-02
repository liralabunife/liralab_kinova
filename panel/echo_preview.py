#!/usr/bin/env python3
"""Raw ultrasound image for the panel while nobody else uses the capture card (no networks needed).

Runs in the "aurovas" container, started by panel.py. Writes /dev/shm/aurovas_echo_preview.jpg at about 15 Hz, cropped
as the recorded images (DatasetRecorder.hpp, _roi). It ends, and frees the card at once, when the panel removes
/dev/shm/aurovas_preview.run or stops touching it for 5 s.
"""
import os
import sys
import threading
import time

import cv2

RUN = "/dev/shm/aurovas_preview.run"
OUT = "/dev/shm/aurovas_echo_preview.jpg"
X, Y, W, H = 335, 125, 765, 475


def watch():                       # os._exit: also when read() is blocked because there is no video signal
    while True:
        try:
            if time.time() - os.stat(RUN).st_mtime > 5:
                os._exit(0)
        except OSError:
            os._exit(0)
        time.sleep(0.05)


threading.Thread(target=watch, daemon=True).start()
cap = cv2.VideoCapture(sys.argv[1] if len(sys.argv) > 1 else "/dev/video0", cv2.CAP_V4L2)
if not cap.isOpened():
    sys.exit("ultrasound preview: the capture card is busy or missing")
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))      # raw YUYV 720p does not fit in USB 2 at full rate
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
cap.set(cv2.CAP_PROP_FPS, 30)
last = 0.0
while True:
    ok, f = cap.read()
    if not ok:
        time.sleep(0.05)
        continue
    if time.time() - last < 0.045:
        continue
    last = time.time()
    if f.shape[0] >= Y + H and f.shape[1] >= X + W:
        f = f[Y:Y + H, X:X + W]
    ok, jpg = cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if ok:
        with open(OUT + ".tmp", "wb") as out:
            out.write(jpg.tobytes())
        os.replace(OUT + ".tmp", OUT)
