#!/usr/bin/env python3
"""
Проверка кандидатного порядка хопов H на непрерывном IQ-захвате.

Берёт уже существующий CS8 IQ (fc=2435 МГц, fs=20 MS/s, захват 2425-2445 МГц),
строит блочную PSD (блок 8192 сэмпла = 0.4096 мс), детектирует всплески энергии,
для каждого измеряет точную частоту пика (параболическая интерполяция) и ширину
по -10 дБ. Затем:
  - подгоняет период кадра по пакетам у 2431 МГц и раскладывает все кандидатные
    пакеты по слотам 12-слотового цикла с шагом T = P/12;
  - медианно/mean-стакает PSD по слотам (блоки широких всплесков исключены) и
    измеряет пики на предсказанных алиас-частотах каждого слота;
  - считает F1 для моделей: (a) видимые истинные каналы 2431/2441 (слоты 4/6)
    при SPI-периодах 59.72 и 60.1086 мс, (b) свободный скан периода,
    (c) алиас-модель слотов 2/4/6.
Алиас: канал f при fc=2435, fs=20 МГц даёт базовое смещение off=f-fc;
наблюдаемое смещение = ((off+fs/2) mod fs) - fs/2. Например 2421 МГц:
off=-14 -> алиас +6 МГц -> 2441 МГц на экране.

Только офлайн-анализ готовых файлов; никаких захватов/передач.
"""
import argparse
import csv
import json
import math
import os

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BLOCK = 8192
FC_DEFAULT = 2435.0
FS_DEFAULT = 20e6
BAND_SHOW = (2427.0, 2444.0)
CANDIDATES = (2431.0, 2441.0)

# Кандидатная таблица H из docs/HOTRC_DS600_V3_PROTOCOL.md (раздел 8.3):
# (индекс, канал dec, условная частота МГц)
H_TABLE = [
    (0, 9, 2411.0), (1, 69, 2471.0), (2, 19, 2421.0), (3, 79, 2481.0),
    (4, 29, 2431.0), (5, 89, 2491.0), (6, 39, 2441.0), (7, 99, 2501.0),
    (8, 49, 2451.0), (9, 109, 2511.0), (10, 59, 2461.0), (11, 114, 2516.0),
]


def alias_map(f_mhz, fc_mhz, fs_mhz=20.0):
    """(кажущаяся частота на экране, смещение до алиаса в МГц)."""
    off = f_mhz - fc_mhz
    app_off = ((off + fs_mhz / 2) % fs_mhz) - fs_mhz / 2
    return fc_mhz + app_off, off


def load_iq(paths):
    parts = []
    meta = []
    for p in paths:
        a = np.fromfile(p, dtype=np.int8)
        meta.append({"filename": os.path.basename(p), "size_bytes": int(os.path.getsize(p))})
        parts.append(a)
    a = np.concatenate(parts) if len(parts) > 1 else parts[0]
    a = a[: len(a) // 2 * 2].reshape(-1, 2)
    return a, meta


def compute_psd(iq, fs):
    nb = len(iq) // BLOCK
    win = np.hanning(BLOCK).astype(np.float32)
    psd = np.empty((nb, BLOCK), dtype=np.float32)
    for b in range(nb):
        blk = iq[b * BLOCK:(b + 1) * BLOCK].astype(np.float32)
        sig = blk[:, 0] + 1j * blk[:, 1]
        sig = (sig - sig.mean()) * win
        s = np.fft.fft(sig)
        psd[b] = (s.real ** 2 + s.imag ** 2).astype(np.float32)
    freqs = np.fft.fftfreq(BLOCK, 1.0 / fs)  # Гц, baseband
    order = np.argsort(freqs)
    return psd[:, order], freqs[order]


def parabolic_peak(freqs_mhz, pdb, k):
    if k <= 0 or k >= len(pdb) - 1:
        return float(freqs_mhz[k])
    a, b, c = pdb[k - 1], pdb[k], pdb[k + 1]
    den = a - 2 * b + c
    if den == 0:
        return float(freqs_mhz[k])
    delta = 0.5 * (a - c) / den
    df = freqs_mhz[1] - freqs_mhz[0]
    return float(freqs_mhz[k] + delta * df)


def width10(freqs_mhz, lin, k_peak):
    thr = lin[k_peak] * 0.1
    lo = k_peak
    while lo > 0 and lin[lo - 1] > thr:
        lo -= 1
    hi = k_peak
    while hi < len(lin) - 1 and lin[hi + 1] > thr:
        hi += 1
    return float(freqs_mhz[hi] - freqs_mhz[lo])


def detect_bursts(psd, freqs_mhz, fc_mhz):
    band = (freqs_mhz >= BAND_SHOW[0]) & (freqs_mhz <= BAND_SHOW[1])
    bidx = np.where(band)[0]
    peak_pow = psd[:, band].max(axis=1)
    peak_db = 10 * np.log10(np.maximum(peak_pow, 1e-30))
    floor = float(np.median(peak_db))
    mask = peak_db > floor + 12.0
    # слияние разрывов <=2 блока, мин. длина 2 блока
    bursts = []
    i = 0
    n = len(mask)
    raw = []
    while i < n:
        if mask[i]:
            j = i
            while j + 1 < n and mask[j + 1]:
                j += 1
            raw.append([i, j])
            i = j + 1
        else:
            i += 1
    merged = []
    for s, e in raw:
        if merged and s - merged[-1][1] - 1 <= 2:
            merged[-1][1] = e
        else:
            merged.append([s, e])
    dt_ms = BLOCK / FS_DEFAULT * 1000.0
    for s, e in merged:
        if e - s + 1 < 2:
            continue
        avg = psd[s:e + 1].mean(axis=0)
        seg = avg[band]
        k_rel = int(np.argmax(seg))
        k = int(bidx[k_rel])
        pdb = 10 * np.log10(np.maximum(avg, 1e-30))
        f_peak = parabolic_peak(freqs_mhz, pdb, k)
        w10 = width10(freqs_mhz, avg, k)
        bursts.append({
            "start_block": int(s), "end_block": int(e),
            "t_onset_ms": s * dt_ms, "t_end_ms": (e + 1) * dt_ms,
            "dur_ms": (e - s + 1) * dt_ms,
            "peak_freq_MHz": f_peak, "width10_MHz": w10,
            "peak_rel_db": float(peak_db[s:e + 1].max() - floor),
            "label": None,
        })
    for b in bursts:
        for nom in CANDIDATES:
            if abs(b["peak_freq_MHz"] - nom) <= 0.35 and b["width10_MHz"] <= 2.5:
                b["label"] = nom
    return bursts, floor, peak_db, band


def fit_period(t_onsets):
    """Линейная регрессия t = a + n*P с индексацией циклов округлением."""
    t = np.sort(np.asarray(t_onsets, dtype=float))
    diffs = np.diff(t)
    diffs = diffs[(diffs > 5) & (diffs < 200)]
    if len(diffs) < 3:
        return None
    p0 = float(np.median(diffs))
    idx = np.round((t - t[0]) / p0)
    for _ in range(3):
        A = np.vstack([np.ones_like(idx), idx]).T
        coef, *_ = np.linalg.lstsq(A, t, rcond=None)
        a, p = float(coef[0]), float(coef[1])
        idx = np.round((t - a) / p)
    resid = t - (a + p * idx)
    return {"P_ms": p, "a_ms": a, "resid_sd_ms": float(np.std(resid)),
            "resid_max_ms": float(np.max(np.abs(resid))), "n": int(len(t)),
            "idx_min": int(idx.min()), "idx_max": int(idx.max())}


def match_score(obs_t, obs_lab, pred_t, pred_lab, tol):
    """Жадное сопоставление по меткам внутри tol; возвращает (tp, fp, fn, F1)."""
    tp = 0
    used = np.zeros(len(obs_t), dtype=bool)
    obs_t = np.asarray(obs_t); obs_lab = np.asarray(obs_lab)
    for lab in set(pred_lab) | set(obs_lab):
        po = np.where(obs_lab == lab)[0]
        pp = np.where(np.asarray(pred_lab) == lab)[0]
        if len(po) == 0 or len(pp) == 0:
            continue
        ot = obs_t[po]
        for j in pp:
            d = np.abs(ot - pred_t[j])
            k = int(np.argmin(d))
            if d[k] <= tol and not used[po[k]]:
                used[po[k]] = True
                tp += 1
    fp = len(pred_t) - tp
    fn = len(obs_t) - tp
    f1 = 2 * tp / (2 * tp + fp + fn) if (2 * tp + fp + fn) > 0 else 0.0
    return tp, fp, fn, float(f1)


def predict(obs_span_ms, T, phase, slot_labels):
    pred_t, pred_lab = [], []
    for idx, lab in slot_labels.items():
        # фаза phase: момент слота idx=0 одного цикла
        k_min = math.ceil((0 - phase - idx * T) / (12 * T))
        k_max = math.floor((obs_span_ms - phase - idx * T) / (12 * T))
        for k in range(k_min, k_max + 1):
            pred_t.append(phase + (12 * k + idx) * T)
            pred_lab.append(lab)
    return pred_t, pred_lab


def best_phase_score(obs_t, obs_lab, T, slot_labels, span_ms, tol=None):
    if tol is None:
        tol = min(2.5, 0.3 * T)
    phases = set()
    for t, lab in zip(obs_t, obs_lab):
        for idx, slab in slot_labels.items():
            if slab == lab:
                ph = (t - idx * T) % (12 * T)
                phases.add(round(ph, 1))
    best = None
    for ph in phases:
        pt, pl = predict(span_ms, T, ph, slot_labels)
        if not pt:
            continue
        tp, fp, fn, f1 = match_score(obs_t, obs_lab, pt, pl, tol)
        if best is None or f1 > best["f1"]:
            best = {"T_ms": T, "phase_ms_mod12T": ph, "tp": tp, "fp": fp,
                    "fn": fn, "f1": f1, "n_pred": len(pt), "tol_ms": tol}
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--out", required=True)
    ap.add_argument("--label", default="dataset")
    ap.add_argument("--fc", type=float, default=FC_DEFAULT)
    ap.add_argument("--fs", type=float, default=FS_DEFAULT)
    ap.add_argument("--no-scan", action="store_true")
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    iq, meta = load_iq(args.files)
    n_samples = len(iq)
    span_ms = n_samples / args.fs * 1000.0
    psd, freqs_hz = compute_psd(iq, args.fs)
    freqs_mhz = args.fc + freqs_hz / 1e6
    dt_ms = BLOCK / args.fs * 1000.0
    nb = psd.shape[0]
    t_block_ms = (np.arange(nb) + 0.5) * dt_ms

    bursts, floor_db, peak_db, band = detect_bursts(psd, freqs_mhz, args.fc)
    # fs/4 тон HackRF (fc+5 МГц) в медианной PSD — проверка точности LO/шкалы частот
    med_psd = np.median(psd, axis=0)
    tone_mask = (freqs_mhz >= args.fc + 4.9) & (freqs_mhz <= args.fc + 5.1)
    tone_bins = np.where(tone_mask)[0]
    tk = int(tone_bins[int(np.argmax(med_psd[tone_mask]))])
    tone_pdb = 10 * np.log10(np.maximum(med_psd, 1e-30))
    tone_freq = parabolic_peak(freqs_mhz, tone_pdb, tk)
    cand = [b for b in bursts if b["label"] is not None]
    wide_blocks = np.zeros(nb, dtype=bool)
    for b in bursts:
        if b["width10_MHz"] > 4.0:
            wide_blocks[b["start_block"]:b["end_block"] + 1] = True

    # --- Период кадра по СИЛЬНЫМ пакетам у 2431 МГц (якорь idx4) ---
    def strong_cluster(group, key="peak_rel_db", min_gap=5.0, min_side=4):
        """Старший кластер по мощности при зазоре > 5 дБ между кластерами."""
        vals = sorted((b[key], b) for b in group)
        if len(vals) < 4:
            return group, None
        gaps = [(vals[i + 1][0] - vals[i][0], i) for i in range(len(vals) - 1)]
        gmax, gi = max(gaps)
        if gmax > min_gap and gi + 1 >= min_side and len(vals) - gi - 1 >= min_side:
            return [b for _, b in vals[gi + 1:]], {"gap_dB": float(gmax),
                                                    "threshold_dB": float(vals[gi][0])}
        return group, None

    g2431 = [b for b in cand if b["label"] == 2431.0]
    anchor2431, anchor_split = strong_cluster(g2431)
    t2431 = [b["t_onset_ms"] for b in anchor2431]
    period = fit_period(t2431) if len(t2431) >= 5 else None
    if period:
        period["anchor_n"] = len(anchor2431)
        period["anchor_split"] = anchor_split

    carrier_offset_mhz = float(np.median([b["peak_freq_MHz"] for b in anchor2431]) - 2431.0) if anchor2431 else 0.0

    # --- Подпопуляции у 2441 МГц: кластеризация по относительной мощности ---
    subpop = {}
    c2441 = [b for b in cand if b["label"] == 2441.0]
    if c2441:
        strong44, split44 = strong_cluster(c2441, min_gap=2.0, min_side=5)
        groups = {}
        if len(strong44) < len(c2441):
            sset = {id(b) for b in strong44}
            groups["strong"] = strong44
            groups["weak"] = [b for b in c2441 if id(b) not in sset]
        else:
            groups["all"] = c2441
        for name, g in groups.items():
            subpop[name] = {
                "n": len(g),
                "peak_freq_mean_MHz": float(np.mean([b["peak_freq_MHz"] for b in g])),
                "peak_freq_sd_kHz": float(np.std([b["peak_freq_MHz"] for b in g]) * 1000),
                "peak_rel_db_median": float(np.median([b["peak_rel_db"] for b in g])),
                "dur_ms_median": float(np.median([b["dur_ms"] for b in g])),
            }
        subpop["_split_by_peak_rel_db"] = split44

    # --- Оффсеты кандидатных пакетов относительно сетки 2431 ---
    offsets = {}
    slot_of_packet = {}
    if period:
        P = period["P_ms"]; a = period["a_ms"]; Tslot = P / 12.0
        oat = {}
        for b in cand:
            rel = (b["t_onset_ms"] - a) / P
            frac = rel - math.floor(rel)
            off_ms = frac * P
            slot_rel = int(round(off_ms / Tslot)) % 12
            idx_abs = (slot_rel + 4) % 12  # 2431-ячейка закреплена за idx=4
            slot_of_packet[id(b)] = idx_abs
            key = f"{int(b['label'])}"
            oat.setdefault(key, []).append(off_ms / Tslot)
            b["slot_idx_fit"] = idx_abs
            b["offset_slots_from_2431"] = off_ms / Tslot
        for k, v in oat.items():
            offsets[k] = {"n": len(v), "median_slots": float(np.median(v)),
                          "sd_slots": float(np.std(v))}

    slot_counts = {}
    for v in slot_of_packet.values():
        slot_counts[str(v)] = slot_counts.get(str(v), 0) + 1

    per_slot_stats = {}
    if period:
        from collections import defaultdict as _dd
        by_slot = _dd(list)
        for b in cand:
            if "slot_idx_fit" in b:
                by_slot[b["slot_idx_fit"]].append(b)
        for idx_p, g in sorted(by_slot.items()):
            per_slot_stats[str(idx_p)] = {
                "n": len(g),
                "peak_freq_mean_MHz": float(np.mean([b["peak_freq_MHz"] for b in g])),
                "peak_freq_sd_kHz": float(np.std([b["peak_freq_MHz"] for b in g]) * 1000),
                "peak_rel_db_median": float(np.median([b["peak_rel_db"] for b in g])),
                "dur_ms_median": float(np.median([b["dur_ms"] for b in g])),
            }

    # --- Стакинг PSD по слотам (mean, без блоков широких всплесков) ---
    slot_stack = {}
    if period:
        P = period["P_ms"]; a = period["a_ms"]; Tslot = P / 12.0
        rel = ((t_block_ms - a) / Tslot).astype(int)
        idx_of_block = (rel + 4) % 12
        use = ~wide_blocks
        noise_mask = (((freqs_mhz >= 2427) & (freqs_mhz <= 2429.3)) |
                      ((freqs_mhz >= 2433) & (freqs_mhz <= 2434.3)) |
                      ((freqs_mhz >= 2437.7) & (freqs_mhz <= 2439.3)) |
                      ((freqs_mhz >= 2442.7) & (freqs_mhz <= 2444)))
        for idx, ch_dec, f_nom in H_TABLE:
            sel = use & (idx_of_block == idx)
            if sel.sum() < 5:
                continue
            avg = psd[sel].mean(axis=0)
            pdb = 10 * np.log10(np.maximum(avg, 1e-30))
            noise = float(np.median(pdb[noise_mask]))
            f_app, off = alias_map(f_nom, args.fc, args.fs / 1e6)
            entry = {"channel_dec": ch_dec, "f_nominal_MHz": f_nom,
                     "baseband_offset_MHz": off, "f_apparent_MHz": round(f_app, 3),
                     "n_blocks": int(sel.sum()), "noise_db": noise}
            for wname, (lo, hi) in {"app2431": (2429.8, 2432.2),
                                    "app2436": (2435.3, 2436.7),
                                    "app2441": (2439.8, 2442.2)}.items():
                m = (freqs_mhz >= lo) & (freqs_mhz <= hi)
                kk = int(np.where(m)[0][int(np.argmax(avg[m]))])
                entry[wname + "_peak_MHz"] = parabolic_peak(freqs_mhz, pdb, kk)
                entry[wname + "_above_noise_dB"] = float(pdb[kk] - noise)
            exp_carrier = f_app + carrier_offset_mhz
            cm = np.abs(freqs_mhz - exp_carrier) <= 0.03
            if cm.sum():
                entry["expected_carrier_MHz"] = float(exp_carrier)
                entry["carrier_at_expected_dB"] = float(pdb[cm].max() - noise)
            slot_stack[str(idx)] = entry

    # --- Модели и скоринг ---
    obs_t = [b["t_onset_ms"] for b in cand]
    obs_lab = [b["label"] for b in cand]
    models = {}
    slot_visible = {4: 2431.0, 6: 2441.0}
    slot_alias3 = {2: 2441.0, 4: 2431.0, 6: 2441.0}
    slot_alias4 = {2: 2441.0, 4: 2431.0, 6: 2441.0, 8: 2431.0}
    slot_even6 = {0: 2431.0, 2: 2441.0, 4: 2431.0, 6: 2441.0, 8: 2431.0, 10: 2441.0}
    if len(cand) >= 5:
        for tname, T in [("SPI_59.72", 59.72), ("SPI_MOVE_60.1086", 60.1086)]:
            models[f"visible@{tname}"] = best_phase_score(obs_t, obs_lab, T, slot_visible, span_ms)
        if period:
            Tfit = period["P_ms"] / 12.0
            models["visible@Tfit"] = best_phase_score(obs_t, obs_lab, Tfit, slot_visible, span_ms)
            models["alias3@Tfit"] = best_phase_score(obs_t, obs_lab, Tfit, slot_alias3, span_ms)
            models["alias4@Tfit"] = best_phase_score(obs_t, obs_lab, Tfit, slot_alias4, span_ms)
            models["even6@Tfit"] = best_phase_score(obs_t, obs_lab, Tfit, slot_even6, span_ms)
        if not args.no_scan:
            for mname, slots in [("visible", slot_visible), ("alias4", slot_alias4)]:
                coarse = []
                T = 3.0
                while T <= 80.0:
                    r = best_phase_score(obs_t, obs_lab, T, slots, span_ms)
                    if r:
                        coarse.append(r)
                    T += 0.05
                coarse.sort(key=lambda r: -r["f1"])
                seeds = []
                for r in coarse:
                    if all(abs(r["T_ms"] - s["T_ms"]) > 0.3 for s in seeds):
                        seeds.append(r)
                    if len(seeds) >= 4:
                        break
                best = seeds[0] if seeds else None
                for s in seeds:
                    T0 = s["T_ms"]
                    T = max(0.5, T0 - 0.06)
                    while T <= T0 + 0.06:
                        r = best_phase_score(obs_t, obs_lab, T, slots, span_ms)
                        if r and r["f1"] > best["f1"]:
                            best = r
                        T += 0.002
                models[f"{mname}@scan_best"] = best

    result = {
        "label": args.label, "fc_MHz": args.fc, "fs_Hz": args.fs,
        "input_parts": meta, "samples": n_samples, "span_ms": span_ms,
        "bursts_total": len(bursts),
        "candidate_packets": len(cand),
        "candidate_by_label": {str(k): sum(1 for b in cand if b["label"] == k) for k in CANDIDATES},
        "peak_band_floor_db": floor_db,
        "fs4_tone_MHz": tone_freq,
        "packets_by_slot_idx_fit": slot_counts,
        "carrier_offset_MHz_from_anchor2431": carrier_offset_mhz,
        "per_slot_packet_stats": per_slot_stats,
        "subpopulations_2441": subpop,
        "period_fit_2431": period,
        "offsets_slots_from_2431": offsets,
        "slot_stack": slot_stack,
        "models": models,
        "alias_table": {str(idx): {"nominal": f, "apparent": round(alias_map(f, args.fc, args.fs / 1e6)[0], 3),
                                   "offset": alias_map(f, args.fc, args.fs / 1e6)[1]}
                        for idx, _, f in H_TABLE},
    }

    # --- CSV ---
    cols = ["t_onset_ms", "t_end_ms", "dur_ms", "peak_freq_MHz", "width10_MHz",
            "peak_rel_db", "label", "slot_idx_fit", "offset_slots_from_2431"]
    with open(os.path.join(args.out, "candidate_packets.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for b in cand:
            w.writerow([b.get(c, "") for c in cols])
    with open(os.path.join(args.out, "bursts_all.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t_onset_ms", "t_end_ms", "dur_ms", "peak_freq_MHz", "width10_MHz",
                    "peak_rel_db", "label_2431_or_2441_narrow"])
        for b in bursts:
            w.writerow([b["t_onset_ms"], b["t_end_ms"], b["dur_ms"], b["peak_freq_MHz"],
                        b["width10_MHz"], b["peak_rel_db"], b["label"] if b["label"] else ""])

    # --- Графики ---
    chan_db = {}
    for nom in CANDIDATES:
        m = (freqs_mhz >= nom - 0.4) & (freqs_mhz <= nom + 0.4)
        cp = psd[:, m].sum(axis=1)
        cdb = 10 * np.log10(np.maximum(cp, 1e-30))
        chan_db[nom] = cdb - np.median(cdb)

    fig, axes = plt.subplots(2, 1, figsize=(13, 6), sharex=True)
    for ax, nom in zip(axes, CANDIDATES):
        ax.plot(t_block_ms, chan_db[nom], lw=0.5)
        xs = [b["t_onset_ms"] for b in cand if b["label"] == nom]
        if xs:
            ax.plot(xs, [chan_db[nom].max() * 0.98] * len(xs), "|", ms=10, color="red")
        ax.set_ylabel(f"полоса {int(nom)}±0.4 МГц,\nдБ над медианой")
        ax.grid(alpha=0.3)
        ax.set_title(f"Энергия в полосе {int(nom)} МГц — {args.label}", fontsize=10)
    axes[-1].set_xlabel("время от начала файла, мс")
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, "01_channel_strips.png"), dpi=120)
    plt.close(fig)

    med = np.median(psd, axis=0)
    disp = 10 * np.log10(np.maximum(psd, 1e-30) / np.maximum(med, 1e-30))
    band_idx = np.where((freqs_mhz >= BAND_SHOW[0]) & (freqs_mhz <= BAND_SHOW[1]))[0]
    t300 = t_block_ms <= 300.0
    fig, ax = plt.subplots(figsize=(13, 6))
    ax.imshow(disp[np.ix_(t300, band_idx)].T, origin="lower", aspect="auto",
              extent=[0, 300, BAND_SHOW[0], BAND_SHOW[1]], vmin=0, vmax=32, cmap="viridis")
    ax.set_xlabel("время от начала файла, мс")
    ax.set_ylabel("частота, МГц")
    ax.set_title(f"Спектрограмма 0–300 мс — {args.label} (дБ над медианой по бинам)")
    fig.colorbar(ax.images[0], ax=ax, label="дБ")
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, "02_spectrogram_0_300ms.png"), dpi=120)
    plt.close(fig)

    if period:
        P = period["P_ms"]; a = period["a_ms"]; Tslot = P / 12.0
        rel = ((t_block_ms - a) / Tslot).astype(int)
        idx_of_block = (rel + 4) % 12
        use = ~wide_blocks
        noise_mask = (((freqs_mhz >= 2427) & (freqs_mhz <= 2429.3)) |
                      ((freqs_mhz >= 2433) & (freqs_mhz <= 2434.3)) |
                      ((freqs_mhz >= 2437.7) & (freqs_mhz <= 2439.3)) |
                      ((freqs_mhz >= 2442.7) & (freqs_mhz <= 2444)))
        fig, axes = plt.subplots(3, 4, figsize=(14, 8), sharex=True, sharey=True)
        show = (freqs_mhz >= 2428) & (freqs_mhz <= 2444)
        for ax, (idx, ch_dec, f_nom) in zip(axes.ravel(), H_TABLE):
            sel = use & (idx_of_block == idx)
            avg = psd[sel].mean(axis=0) if sel.sum() >= 5 else np.ones(psd.shape[1])
            pdb = 10 * np.log10(np.maximum(avg, 1e-30))
            noise = float(np.median(pdb[noise_mask]))
            f_app, off = alias_map(f_nom, args.fc, args.fs / 1e6)
            ax.plot(freqs_mhz[show], pdb[show] - noise, lw=0.8)
            for gx, gc in [(2431.0, "red"), (2441.0, "red"), (2436.0, "gray")]:
                ax.axvline(gx, color=gc, alpha=0.4, lw=0.8)
            ax.axvline(f_app, color="orange", lw=1.6, alpha=0.8)
            st = slot_stack.get(str(idx), {})
            wname = "app2431" if abs(f_app - 2431) < 1 else ("app2441" if abs(f_app - 2441) < 1 else "app2436")
            pk = st.get(wname + "_above_noise_dB", float("nan"))
            ax.set_title(f"слот {idx}: {f_nom:.0f} МГц (off {off:+.0f}) -> {f_app:.0f}\nпик {pk:.1f} дБ", fontsize=8)
            ax.grid(alpha=0.3)
        fig.suptitle(f"Средние спектры по слотам 12-цикла (T={Tslot:.3f} мс) — {args.label}; оранжевая — предсказанный алиас")
        fig.tight_layout()
        fig.savefig(os.path.join(args.out, "03_slot_stacked_spectra.png"), dpi=120)
        plt.close(fig)

        fig, axes = plt.subplots(2, 1, figsize=(13, 6), sharex=False)
        for b in cand:
            lab = b["label"]
            y = 1 if lab == 2441.0 else 0
            axes[0].plot(b["t_onset_ms"], y, "|", ms=9, color="tab:blue" if lab == 2441.0 else "tab:orange")
        axes[0].set_yticks([0, 1]); axes[0].set_yticklabels(["2431", "2441"])
        axes[0].set_ylabel("канал-пик, МГц")
        axes[0].set_title(f"Кандидатные пакеты за весь захват — {args.label}")
        axes[0].grid(alpha=0.3)
        tzoom = [b for b in cand if b["t_onset_ms"] <= 250.0]
        for b in tzoom:
            y = 1 if b["label"] == 2441.0 else 0
            axes[1].plot(b["t_onset_ms"], y, "|", ms=12, color="tab:blue" if b["label"] == 2441.0 else "tab:orange")
        for gx in np.arange(math.floor((0 - a) / Tslot), 51) :
            pass
        gx = a
        while gx <= 250.0:
            axes[1].axvline(gx, color="gray", alpha=0.25, lw=0.7)
            gx += Tslot
        axes[1].set_xlim(0, 250); axes[1].set_ylim(-0.6, 1.6)
        axes[1].set_yticks([0, 1]); axes[1].set_yticklabels(["2431", "2441"])
        axes[1].set_xlabel("время от начала файла, мс (верх — весь захват; низ — зум, серые линии — слоты T)")
        axes[1].set_title("Зум 0–250 мс: пакеты на сетке слотов")
        axes[1].grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(args.out, "04_packet_raster.png"), dpi=120)
        plt.close(fig)

    with open(os.path.join(args.out, "hop_fit.json"), "w") as fh:
        json.dump(result, fh, indent=2, ensure_ascii=False)

    print(f"OK {args.label}: samples={n_samples} bursts={len(bursts)} candidates={len(cand)} "
          f"by_label={result['candidate_by_label']}")
    if period:
        print(f"  period P={period['P_ms']:.4f} ms  Tslot={period['P_ms']/12:.4f} ms  "
              f"resid_sd={period['resid_sd_ms']:.3f} ms")
    for k, v in models.items():
        if v:
            print(f"  {k}: F1={v['f1']:.3f} tp={v['tp']} fp={v['fp']} fn={v['fn']} tol={v['tol_ms']:.2f}ms")


if __name__ == "__main__":
    main()
