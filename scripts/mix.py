"""Final mix: music + sound effects at fixed gains, one static make-up gain to -14 LUFS and a
true-peak limiter. No dynamic loudness normalisation, so quiet moments stay quiet.

    python3 scripts/mix.py [--music audio/music.wav] [--sfx audio/sfx.wav] [--out audio/mix.wav]
"""
import argparse
import re
import subprocess


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--music", default="audio/music.wav")
    ap.add_argument("--sfx", default="audio/sfx.wav")
    ap.add_argument("--out", default="audio/mix.wav")
    ap.add_argument("--music-db", type=float, default=0.0)
    ap.add_argument("--sfx-db", type=float, default=-3.0)
    ap.add_argument("--lufs", type=float, default=-14.0)
    a = ap.parse_args()
    base = (f"[0:a]volume={a.music_db}dB[m];[1:a]volume={a.sfx_db}dB[s];"
            f"[m][s]amix=inputs=2:normalize=0:duration=longest")
    r = subprocess.run(["ffmpeg", "-hide_banner", "-nostats", "-i", a.music, "-i", a.sfx, "-filter_complex",
                        base + ",ebur128=peak=true[o]", "-map", "[o]", "-f", "null", "-"],
                       capture_output=True, text=True)
    i = float(re.findall(r"I:\s+(-?[\d.]+) LUFS", r.stderr)[-1])
    gain = a.lufs - i
    subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-i", a.music, "-i", a.sfx,
                    "-filter_complex", base + f",aresample=48000,volume={gain:.2f}dB,"
                    "alimiter=limit=0.80:attack=4:release=60:level=0[o]", "-map", "[o]", "-c:a", "pcm_s16le", a.out], check=True)
    r = subprocess.run(["ffmpeg", "-hide_banner", "-nostats", "-i", a.out, "-af", "ebur128=peak=true", "-f", "null", "-"],
                       capture_output=True, text=True)
    print(f"[mix] make-up gain {gain:+.1f} dB ->", " ".join(re.findall(r"(?:I|LRA|Peak):\s+-?[\d.]+ \w+", r.stderr)[-3:]))


if __name__ == "__main__":
    main()
