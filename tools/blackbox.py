#!/usr/bin/env python3
"""
blackbox.py — récupération et analyse de la blackbox Logolith (format v1).

Dépendances : numpy, matplotlib, pyserial (pour « dump » seulement)
    pip install numpy matplotlib pyserial

Utilisation :
    python3 tools/blackbox.py dump /dev/tty.usbserial-XXXX -o vol.bin   # puis stick droit bas-gauche + SA 2 s
    python3 tools/blackbox.py fromlog dump.txt -o vol.bin             # log de terminal enregistré
    python3 tools/blackbox.py info vol.bin
    python3 tools/blackbox.py csv vol.bin -s 0                 # session 0 -> vol_s0.csv
    python3 tools/blackbox.py spectrum vol.bin -s 0 --field raw
    python3 tools/blackbox.py spectrum vol.bin -s 0 --field pi --fmax 500

Format (voir source_code/App/Src/blackbox.c) :
    sessions à la suite ; chacune = en-tête d'une page (256 octets, magic "LGBB")
    puis trames de taille fixe (octet de synchro 0xA5) jusqu'à 0xFF (fin)
    ou "LGBB" en début de page (session suivante).
"""
import argparse
import os
import re
import struct
import sys
import time
import zlib

import numpy as np

PAGE = 256
SYNC = 0xA5

FRAME_V1 = np.dtype([
    ("sync", "u1"), ("flags", "u1"), ("seq", "<u2"), ("t_us", "<u4"),
    ("gyro_raw", "<i2", 3), ("gyro_pi", "<i2", 3), ("gyro_d", "<i2", 3),
    ("acc_raw", "<i2", 3), ("motor", "<u2", 4), ("rc", "<i2", 4),
    ("exec_01us", "<u2"),
])
assert FRAME_V1.itemsize == 50

# v2 : + tension batterie (mV, filtrée 10 Hz, 0 = absente) ; flags 0x08 batterie
# basse, 0x10 critique
FRAME_V2 = np.dtype(FRAME_V1.descr + [("vbat_mv", "<u2")])
assert FRAME_V2.itemsize == 52
FRAMES = {1: FRAME_V1, 2: FRAME_V2}

HDR_FMT = "<4s12HI24s"
HDR_FIELDS = ("magic", "version", "header_size", "frame_size", "loop_hz",
              "gyro_lsb_per_dps_x10", "acc_lsb_per_g", "motor_max", "rc_scale",
              "gyro_lpf_hz", "gyro_dlpf_hz", "boot_session", "reserved",
              "start_ms", "build")


# ── Récupération ─────────────────────────────────────────────────────────────

HEX_LINE = re.compile(r"^([0-9A-Fa-f]{6}):((?: [0-9A-Fa-f]{2}){1,16})$")


def parse_hex_dump(lines, progress=False):
    """Décode le dump texte du firmware (voir blackbox.c) à partir d'un itérable
    de lignes (str). Tout ce qui précède « BBDUMP » est ignoré (texte debug).
    Renvoie les octets, après vérification de la taille, des adresses et du CRC."""
    size = None
    data = bytearray()
    t0 = time.time()
    for raw in lines:
        line = raw.strip()
        if size is None:
            m = re.search(r"BBDUMP (\d+) HEX", line)
            if m:
                size = int(m.group(1))
                print(f"{size} octets annoncés (~{size * 58 / 16 / 92160:.0f} s à 921600 bauds)")
            continue
        if line.startswith("BBEND"):
            crc_fw = int(line.split()[1], 16)
            break
        m = HEX_LINE.match(line)
        if not m:
            continue                                    # ligne parasite : ignorée
        addr = int(m.group(1), 16)
        if addr != len(data):
            sys.exit(f"ligne manquante : adresse {addr:06X} reçue, {len(data):06X} attendue — relancer le dump")
        data += bytes.fromhex(m.group(2))
        if progress and (addr & 0x3FFF) == 0:
            print(f"\r{100 * len(data) // max(size, 1):3d} %", end="", flush=True)
    else:
        sys.exit("pas de ligne BBDUMP" if size is None else f"BBEND jamais reçu ({len(data)} octets lus)")
    if progress:
        print(f"\r100 %  ({time.time() - t0:.0f} s)")
    if len(data) != size:
        sys.exit(f"taille fausse : {len(data)} octets reçus, {size} annoncés")
    crc_pc = zlib.crc32(data) & 0xFFFFFFFF
    if crc_fw != crc_pc:
        sys.exit(f"CRC FAUX : firmware {crc_fw:08x}, reçu {crc_pc:08x} — relancer le dump")
    print(f"CRC OK ({crc_pc:08x})")
    return bytes(data)


def save_bin(data, path):
    with open(path, "wb") as f:
        f.write(data)
    print(f"{len(data)} octets écrits dans {path}")


def cmd_dump(args):
    import serial  # pyserial
    # La LithCore n'a pas de RX sur l'UART5 : le dump se déclenche à la radio.
    ser = serial.Serial(args.port, args.baud, timeout=None)
    ser.reset_input_buffer()
    print("En écoute. Sur la radio : désarmé, gaz en bas, stick droit coin bas-gauche + SA seul, 2 s.")

    def lines():
        while True:
            yield ser.readline().decode("ascii", errors="replace")

    save_bin(parse_hex_dump(lines(), progress=True), args.output)


def cmd_fromlog(args):
    # Log de terminal série enregistré (ex. dump.txt) contenant un dump hexa.
    with open(args.log, "r", encoding="ascii", errors="replace") as f:
        data = parse_hex_dump(f)
    save_bin(data, args.output or args.log.rsplit(".", 1)[0] + ".bin")


# ── Découpage des sessions ───────────────────────────────────────────────────

def parse_header(buf):
    vals = struct.unpack_from(HDR_FMT, buf)
    h = dict(zip(HDR_FIELDS, vals))
    h["build"] = h["build"].split(b"\0")[0].decode(errors="replace")
    return h


def split_sessions(data):
    """Renvoie une liste de (header, trames numpy, nb d'octets de resynchro)."""
    sessions = []
    pos = 0
    n = len(data)
    while pos + PAGE <= n:
        if data[pos:pos + 4] != b"LGBB":
            if data[pos] == 0xFF and all(b == 0xFF for b in data[pos:pos + PAGE]):
                break                                   # zone libre
            pos += PAGE                                 # page illisible : on cherche plus loin
            continue
        h = parse_header(data[pos:pos + PAGE])
        dt = FRAMES.get(h["version"])
        if dt is None or h["frame_size"] != dt.itemsize:
            print(f"session à {pos} : version {h['version']} / trame {h['frame_size']} non gérées")
            pos += PAGE
            continue
        fs = h["frame_size"]
        p = pos + h["header_size"]
        start = p
        chunks, skipped = [], 0
        while p + fs <= n:
            b = data[p]
            if b == SYNC:
                p += fs
                continue
            if b == 0xFF:
                break                                   # fin de session
            if p % PAGE == 0 and data[p:p + 4] == b"LGBB":
                break                                   # session suivante
            # octet inattendu : on garde ce qui précède et on resynchronise
            chunks.append(data[start:p])
            p += 1
            skipped += 1
            while p + fs <= n and data[p] not in (SYNC, 0xFF):
                p += 1
                skipped += 1
            start = p
        chunks.append(data[start:p - ((p - start) % fs)])
        raw = b"".join(chunks)
        frames = np.frombuffer(raw[:len(raw) - len(raw) % fs], dtype=dt)
        sessions.append((h, frames, skipped))
        pos = p if (p % PAGE == 0 and data[p:p + 4] == b"LGBB") else (p + PAGE - 1) // PAGE * PAGE
    return sessions


def load(path):
    with open(path, "rb") as f:
        data = f.read()
    return split_sessions(data)


def session_stats(h, fr):
    if len(fr) < 2:
        return dict(n=len(fr), dur=0.0, hz=0.0, lost=0)
    dt = np.diff(fr["t_us"].astype(np.int64)) % (1 << 32)
    seq_gap = (np.diff(fr["seq"].astype(np.int64)) % 65536) - 1
    return dict(n=len(fr), dur=dt.sum() * 1e-6, hz=1e6 / np.median(dt),
                lost=int(seq_gap.sum()), exec_max=fr["exec_01us"].max() / 10)


def cmd_info(args):
    for i, (h, fr, skipped) in enumerate(load(args.file)):
        s = session_stats(h, fr)
        print(f"session {i} (boot #{h['boot_session']}, build {h['build']}) : "
              f"{s['n']} trames, {s['dur']:.1f} s, boucle {s['hz']:.1f} Hz, "
              f"perdues {s['lost']}, resync {skipped} o, "
              f"LPF {h['gyro_lpf_hz']} Hz / D {h['gyro_dlpf_hz']} Hz"
              + vbat_info(fr)
              + (" [calibration ESC : manche = ESC]" if len(fr) and (fr["flags"] & 4).any() else ""))


def vbat_info(fr):
    if "vbat_mv" not in fr.dtype.names or not len(fr):
        return ""
    v = fr["vbat_mv"][fr["vbat_mv"] > 0] / 1000.0
    if not len(v):
        return ", batterie absente"
    return f", batterie {v.max():.2f} -> {v[-1]:.2f} V (min {v.min():.2f})"


def pick(args):
    sessions = load(args.file)
    if not sessions:
        sys.exit("aucune session")
    h, fr, _ = sessions[args.session]
    return h, fr


def cmd_csv(args):
    h, fr = pick(args)
    out = args.output or args.file.rsplit(".", 1)[0] + f"_s{args.session}.csv"
    dps = h["gyro_lsb_per_dps_x10"] / 10.0
    cols = ["t_s", "seq", "armed",
            "gx_raw", "gy_raw", "gz_raw", "gx_pi", "gy_pi", "gz_pi", "gx_d", "gy_d", "gz_d",
            "ax_g", "ay_g", "az_g", "m1", "m2", "m3", "m4",
            "rc_roll", "rc_pitch", "rc_yaw", "rc_thr", "exec_us", "vbat_v"]
    t = (np.cumsum(np.r_[0, np.diff(fr["t_us"].astype(np.int64)) % (1 << 32)])) * 1e-6
    m = np.column_stack([
        t, fr["seq"], fr["flags"] & 1,
        fr["gyro_raw"] / dps, fr["gyro_pi"] / dps, fr["gyro_d"] / dps,
        fr["acc_raw"] / h["acc_lsb_per_g"], fr["motor"] / h["motor_max"],
        fr["rc"] / h["rc_scale"], fr["exec_01us"] / 10.0,
        fr["vbat_mv"] / 1000.0 if "vbat_mv" in fr.dtype.names else np.full(len(fr), np.nan)])
    np.savetxt(out, m, delimiter=",", header=",".join(cols), comments="", fmt="%.5g")
    print(f"{len(fr)} lignes -> {out} (gyro en °/s, accel en g, moteurs et RC normalisés)")


# ── Spectres ─────────────────────────────────────────────────────────────────

def cmd_spectrum(args):
    import matplotlib.pyplot as plt
    h, fr = pick(args)
    st = session_stats(h, fr)
    fs = st["hz"]
    dps = h["gyro_lsb_per_dps_x10"] / 10.0
    g = fr[f"gyro_{args.field}"].astype(np.float64) / dps          # °/s
    thr = fr["motor"].mean(axis=1) / h["motor_max"]                 # gaz moteurs moyens 0..1
    nfft = args.nfft
    hop = nfft // 2
    win = np.hanning(nfft)
    nseg = (len(fr) - nfft) // hop + 1
    if nseg < 1:
        sys.exit("session trop courte pour ce nfft")
    f = np.fft.rfftfreq(nfft, 1 / fs)
    bins = np.linspace(0, 1, args.bins + 1)
    names = ("X", "Y", "Z")
    fig, axes = plt.subplots(2, 3, figsize=(16, 9), constrained_layout=True)
    fig.suptitle(f"{os.path.basename(args.file)} — session {args.session} — gyro {args.field} — "
                 f"{fs:.1f} Hz, nfft {nfft}, {st['dur']:.0f} s")
    for a in range(3):
        psd = np.empty((nseg, len(f)))
        seg_thr = np.empty(nseg)
        for k in range(nseg):
            x = g[k * hop:k * hop + nfft, a]
            x = (x - x.mean()) * win
            psd[k] = np.abs(np.fft.rfft(x)) ** 2 / (fs * (win ** 2).sum())
            seg_thr[k] = thr[k * hop:k * hop + nfft].mean()
        # spectrogramme dans le temps
        t = (np.arange(nseg) * hop + nfft / 2) / fs
        ax = axes[0, a]
        im = ax.pcolormesh(t, f, 10 * np.log10(psd.T + 1e-12), shading="auto", cmap="inferno")
        ax.set_ylim(0, args.fmax)
        ax.set_title(f"gyro {names[a]} : spectrogramme")
        ax.set_xlabel("temps (s)")
        ax.set_ylabel("fréquence (Hz)")
        ax2 = ax.twinx()
        ax2.plot(t, seg_thr * 100, color="cyan", lw=0.8)
        ax2.set_ylim(0, 100)
        ax2.set_ylabel("gaz moteurs (%)", color="cyan")
        fig.colorbar(im, ax=ax, label="dB((°/s)²/Hz)", pad=0.12)
        # carte fréquence × gaz (moyenne des segments par tranche de gaz)
        idx = np.clip(np.digitize(seg_thr, bins) - 1, 0, args.bins - 1)
        heat = np.full((args.bins, len(f)), np.nan)
        for b in range(args.bins):
            if np.any(idx == b):
                heat[b] = psd[idx == b].mean(axis=0)
        ax = axes[1, a]
        centers = (bins[:-1] + bins[1:]) * 50.0                     # % au centre des tranches
        im = ax.pcolormesh(centers, f, 10 * np.log10(heat.T + 1e-12), shading="nearest", cmap="inferno")
        ax.set_ylim(0, args.fmax)
        ax.set_title(f"gyro {names[a]} : spectre en fonction des gaz")
        ax.set_xlabel("gaz moteurs moyens (%)")
        ax.set_ylabel("fréquence (Hz)")
        fig.colorbar(im, ax=ax, label="dB((°/s)²/Hz)")
    if args.save:
        fig.savefig(args.save, dpi=120)
        print(f"figure -> {args.save}")
    else:
        plt.show()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)

    d = sub.add_parser("dump", help="récupère la blackbox sur l'UART5 (dump déclenché à la radio)")
    d.add_argument("port")
    d.add_argument("-o", "--output", default="blackbox.bin")
    d.add_argument("-b", "--baud", type=int, default=921600)
    d.set_defaults(func=cmd_dump)

    fl = sub.add_parser("fromlog", help="extrait le dump hexa d'un log de terminal enregistré")
    fl.add_argument("log")
    fl.add_argument("-o", "--output")
    fl.set_defaults(func=cmd_fromlog)

    i = sub.add_parser("info", help="liste les sessions")
    i.add_argument("file")
    i.set_defaults(func=cmd_info)

    c = sub.add_parser("csv", help="exporte une session en CSV (unités physiques)")
    c.add_argument("file")
    c.add_argument("-s", "--session", type=int, default=-1)
    c.add_argument("-o", "--output")
    c.set_defaults(func=cmd_csv)

    s = sub.add_parser("spectrum", help="spectrogramme et spectre en fonction des gaz")
    s.add_argument("file")
    s.add_argument("-s", "--session", type=int, default=-1, help="index (défaut : la dernière)")
    s.add_argument("--field", choices=("raw", "pi", "d"), default="raw")
    s.add_argument("--nfft", type=int, default=512)
    s.add_argument("--bins", type=int, default=20, help="tranches de gaz")
    s.add_argument("--fmax", type=float, default=500)
    s.add_argument("--save", help="enregistre la figure au lieu de l'afficher")
    s.set_defaults(func=cmd_spectrum)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
