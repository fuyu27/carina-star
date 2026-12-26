# Puts the rendered screens in a round bezel: preview.py ALL.rgb OUT_DIR
import subprocess, sys
import numpy as np
from PIL import Image, ImageDraw
d = np.fromfile(sys.argv[1], np.uint8).reshape(-1, 240, 240, 3)
N, S = 540, 480
big = Image.new('L', (S * 2, S * 2), 0); ImageDraw.Draw(big).ellipse((4, 4, S * 2 - 5, S * 2 - 5), fill=255)
mask = big.resize((S, S), Image.LANCZOS)
b = Image.new('RGB', (N * 2, N * 2), (238, 234, 250)); ImageDraw.Draw(b).ellipse((20, 20, N * 2 - 21, N * 2 - 21), fill=(28, 28, 36))
back = b.resize((N, N), Image.LANCZOS)
frames = list(range(0, 490)) + list(range(960, 1015))
p = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{N}x{N}', '-r', '25', '-i', '-',
    '-c:v', 'libx264', '-crf', '16', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', sys.argv[2] + '/star preview.mp4'], stdin=subprocess.PIPE)
g = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{N}x{N}', '-r', '12.5', '-i', '-',
    '-vf', 'split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=none', sys.argv[2] + '/star preview.gif'], stdin=subprocess.PIPE)
for k, i in enumerate(frames):
    im = back.copy(); im.paste(Image.fromarray(d[i]).resize((S, S), 0), (30, 30), mask)
    raw = im.tobytes(); p.stdin.write(raw)
    if k % 2 == 0: g.stdin.write(raw)
p.stdin.close(); g.stdin.close(); p.wait(); g.wait()
