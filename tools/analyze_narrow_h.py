#!/usr/bin/env python3
"""
Анализ поочерёдных узких HackRF-захватов по каналам H (narrow_H).

Каждый входной CS8-файл снят на своём центре (имя narrow_<MHz>MHz.cs8),
fs=4 MS/s по умолчанию. Для каждого файла: блочная PSD, детектор всплесков,
точные частоты пиков всплесков относительно центра захвата; сводка по каналу.
Ожидаемая проверка: пакеты повторяются с периодом ~59.1 мс, а пик носителя
лежит около центр-0.236 МГц (сдвиг, измеренный ранее на wide tx_only).

Только офлайн-анализ готовых файлов.
"""
import argparse
import csv
import glob
import json
import math
import os
import re
import statistics

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BLOCK = 1024          # 0.256 мс при fs=4 МГц
NFFT = 4096           # бин 976.6 Гц при fs=4 МГц
EXPECTED_OFFSET_MHZ = -0.236
SEARCH_MHZ = 1.5      # поиск пика: |offset| <= 1.5 МГц, кроме DC и fs/4 зоны


def parabolic(freqs, pdb, k):
    if k <= 0 or k >= len(pdb) - 1:
        return float(freqs[k])
    a, b, c = pdb[k - 1], pdb[k], pdb[k + 1]
    den = a - 2 * b + c
    if den == 0:
        return float(freqs[k])
    return float(freqs[k] + 0.5 * (a - c) / den * (freqs[1] - freqs[0]))


def search_mask(freqs_mhz):
    f = np.abs(freqs_mhz)
    return ((f <= SEARCH_MHZ) & (f >= 0.05) &
            (np.abs(freqs_mhz - 1.0) > 0.03) & (np.abs(freqs_mhz + 1.0) > 0.03))


def block_psd(path, fs):
    a = np.fromfile(path, dtype=np.int8)
    n = len(a) // 2
    a = a[: 2 * n].reshape(-1, 2)
    sig = a[:, 0].astype(np.float32) + 1j * a[:, 1].astype(np.float32)
    clip_i = int(np.sum((a[:, 0] == 127) | (a[:, 0] == -128)))
    clip_q = int(np.sum((a[:, 1] == 127) | (a[:, 1] == -128)))
    dc = (float(np.mean(sig.real)), float(np.mean(sig.imag)))
    nb = len(sig) // BLOCK
    x = sig[: nb * BLOCK].reshape(nb, BLOCK)
    win = np.hanning(BLOCK).astype(np.float32)
    psd = np.empty((nb, NFFT), dtype=np.float32)
    for s in range(0, nb, 512):
        chunk = x[s:s + 512] * win
        spec = np.fft.fft(chunk, n=NFFT, axis=1)
        psd[s:s + 512] = (spec.real ** 2 + spec.imag ** 2).astype(np.float32)
    freqs = np.fft.fftfreq(NFFT, 1.0 / fs) / 1e6  # МГц, смещение от центра
    order = np.argsort(freqs)
    return psd[:, order], freqs[order], {
        "samples": int(n), "clip_I": clip_i, "clip_Q": clip_q, "dc_I_Q": dc}


def analyze_file(path, center_mhz, fs):
    psd, freqs, meta = block_psd(path, fs)
    dt_ms = BLOCK / fs * 1000.0
    nb = psd.shape[0]
    smask = search_mask(freqs)
    sidx = np.where(smask)[0]
    peak_pow = psd[:, smask].max(axis=1)
    peak_db = 10 * np.log10(np.maximum(peak_pow, 1e-30))
    floor = float(np.median(peak_db))
    mask = peak_db > floor + 12.0

    raw = []
    i = 0
    while i < nb:
        if mask[i]:
            j = i
            while j + 1 < nb and mask[j + 1]:
                j += 1
            raw.append([i, j])
            i = j + 1
        else:
            i += 1
    merged = []
    for s, e in raw:
        if merged and s - merged[-1][1] - 1 <= 4:
            merged[-1][1] = e
        else:
            merged.append([s, e])

    bursts = []
    for s, e in merged:
        if e - s + 1 < 2:
            continue
        avg = psd[s:e + 1].mean(axis=0)
        pdb = 10 * np.log10(np.maximum(avg, 1e-30))
        k = int(sidx[int(np.argmax(avg[smask]))])
        off = parabolic(freqs, pdb, k)
        bursts.append({
            "t_onset_ms": s * dt_ms,
            "t_end_ms": (e + 1) * dt_ms,
            "dur_ms": (e - s + 1) * dt_ms,
            "peak_offset_MHz": off,
            "peak_freq_MHz": center_mhz + off,
            "peak_rel_db": float(peak_db[s:e + 1].max() - floor),
            "near_expected": bool(-0.35 <= off <= -0.12),
        })

    # средние/медианные спектры: пик в поисковой полосе
    def spec_peak(spec_lin):
        pdb = 10 * np.log10(np.maximum(spec_lin, 1e-30))
        k = int(sidx[int(np.argmax(spec_lin[smask]))])
        noise = float(np.median(pdb[smask]))
        return parabolic(freqs, pdb, k), float(pdb[k] - noise)

    mean_off, mean_db = spec_peak(psd.mean(axis=0))
    med_off, med_db = spec_peak(np.median(psd, axis=0))

    good = [b for b in bursts if b["near_expected"]]
    offs = [b["peak_offset_MHz"] for b in good]
    gaps = [b2["t_onset_ms"] - b1["t_onset_ms"] for b1, b2 in zip(good, good[1:])]
    period_fit = None
    if len(good) >= 5:
        tt = sorted(b["t_onset_ms"] for b in good)
        gg = [b - a for a, b in zip(tt, tt[1:]) if 40 < b - a < 80]
        if gg:
            p0 = statistics.median(gg)
            idx = np.round((np.asarray(tt) - tt[0]) / p0)
            slope, inter = np.polyfit(idx, tt, 1)
            resid = np.asarray(tt) - (inter + slope * idx)
            period_fit = {"P_ms": float(slope), "a_ms": float(inter),
                          "resid_sd_ms": float(np.std(resid)),
                          "n": int(len(tt)),
                          "cycles_missing": int(idx[-1] + 1 - len(tt))}
    summary = {
        "center_MHz": center_mhz,
        "filename": os.path.basename(path),
        "size_bytes": int(os.path.getsize(path)),
        "samples": meta["samples"],
        "duration_s": meta["samples"] / fs,
        "clip_I": meta["clip_I"], "clip_Q": meta["clip_Q"],
        "dc_I_Q": [round(v, 3) for v in meta["dc_I_Q"]],
        "bursts_total": len(bursts),
        "bursts_near_expected": len(good),
        "offset_median_MHz": float(statistics.median(offs)) if offs else None,
        "offset_sd_kHz": float(statistics.pstdev(offs) * 1000) if len(offs) > 1 else None,
        "gap_median_ms": float(statistics.median(gaps)) if gaps else None,
        "period_fit": period_fit,
        "mean_psd_peak_offset_MHz": mean_off, "mean_psd_peak_dB": mean_db,
        "median_psd_peak_offset_MHz": med_off, "median_psd_peak_dB": med_db,
    }
    return summary, bursts, psd, freqs, dt_ms


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--fs", type=float, default=4e6)
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    files = sorted(glob.glob(os.path.join(args.dir, "*.cs8")))
    if not files:
        raise SystemExit(f"no .cs8 in {args.dir}")

    summaries = []
    all_rows = []
    spectro = {}  # center -> (disp cropped, freqs cropped, dt)
    for path in files:
        m = re.search(r"narrow_(\d+)MHz", os.path.basename(path))
        if not m:
            continue
        center = float(m.group(1))
        summ, bursts, psd, freqs, dt_ms = analyze_file(path, center, args.fs)
        summaries.append(summ)
        for b in bursts:
            all_rows.append({"center_MHz": center, "filename": summ["filename"], **b})
        # спектрограмма для обзора: первые 600 мс, дБ над медианой по бинам
        med = np.median(psd, axis=0)
        disp = 10 * np.log10(np.maximum(psd, 1e-30) / np.maximum(med, 1e-30))
        keep_t = (np.arange(psd.shape[0]) * dt_ms) <= 600.0
        keep_f = np.abs(freqs) <= 1.5
        spectro[center] = (disp[np.ix_(keep_t, keep_f)], freqs[keep_f], dt_ms)
        del psd
        print(f"{summ['filename']}: bursts={summ['bursts_total']} "
              f"near_expected={summ['bursts_near_expected']} "
              f"offset_med={summ['offset_median_MHz']} gap_med={summ['gap_median_ms']}")

    summaries.sort(key=lambda s: s["center_MHz"])

    with open(os.path.join(args.out, "bursts_all.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["center_MHz", "filename", "t_onset_ms", "t_end_ms", "dur_ms",
                    "peak_offset_MHz", "peak_freq_MHz", "peak_rel_db", "near_expected"])
        for r in all_rows:
            w.writerow([r["center_MHz"], r["filename"], r["t_onset_ms"], r["t_end_ms"],
                        r["dur_ms"], r["peak_offset_MHz"], r["peak_freq_MHz"],
                        r["peak_rel_db"], r["near_expected"]])

    # Обзорные спектрограммы
    centers = [s["center_MHz"] for s in summaries]
    fig, axes = plt.subplots(3, 4, figsize=(15, 9), sharex=False, sharey=True)
    for ax, c in zip(axes.ravel(), centers):
        disp, fr, dt_ms = spectro[c]
        t_ms = np.arange(disp.shape[0]) * dt_ms
        ax.imshow(disp.T, origin="lower", aspect="auto",
                  extent=[0, 600, fr.min(), fr.max()], vmin=0, vmax=30, cmap="viridis")
        ax.axhline(EXPECTED_OFFSET_MHZ, color="red", lw=1.2, alpha=0.9)
        ax.axhline(0.0, color="white", lw=0.6, alpha=0.5)
        ax.set_title(f"центр {c:.0f} МГц", fontsize=10)
        ax.set_xlim(0, 600)
    for ax in axes[-1, :]:
        ax.set_xlabel("мс от начала файла")
    for ax in axes[:, 0]:
        ax.set_ylabel("смещение от центра, МГц")
    fig.suptitle("Узкие захваты по каналам H: спектрограммы 0–600 мс (красная линия — ожидаемое смещение −0.236 МГц)")
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, "01_overview_spectrograms.png"), dpi=120)
    plt.close(fig)

    # Оффсеты пиков по каналам
    fig, ax = plt.subplots(figsize=(13, 5))
    for c in centers:
        pts = [r for r in all_rows if r["center_MHz"] == c and r["near_expected"]]
        xs = [c] * len(pts)
        ys = [r["peak_offset_MHz"] * 1000 for r in pts]
        ax.plot(xs, ys, "|", ms=10, alpha=0.8)
        if ys:
            ax.plot(c, statistics.median(ys), "o", ms=5, color="red")
    ax.axhline(EXPECTED_OFFSET_MHZ * 1000, color="red", lw=1.2)
    ax.set_xlabel("центр захвата, МГц")
    ax.set_ylabel("смещение пика всплеска, кГц")
    ax.set_title("Частоты пиков пакетов относительно центра (только near_expected; красная точка — медиана канала)")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, "02_burst_peak_offsets.png"), dpi=120)
    plt.close(fig)

    with open(os.path.join(args.out, "narrow_summary.json"), "w") as fh:
        json.dump({"fs_Hz": args.fs, "expected_offset_MHz": EXPECTED_OFFSET_MHZ,
                   "files": summaries}, fh, indent=2, ensure_ascii=False)
    print("OK", args.out)


if __name__ == "__main__":
    main()
