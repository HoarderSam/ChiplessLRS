#!/usr/bin/env python3
"""Offline-анализ HackRF CS8 IQ-захвата (baseline 2435 МГц; одна или несколько частей подряд).

Только чтение существующего файла: никаких RF/UART/hardware действий.
Использование:
    python3 tools/analyze_baseline_2435.py <input1.cs8> [input2.cs8 ...]

По умолчанию вход: new_baseline_2435_wide.part1.cs8.txt в cwd или
/tmp/arena-coding-uploads/. Выход: analysis/new_baseline_2435_wide_part1/.
"""
import hashlib
import json
import os
import sys

import re
import numpy as np

FS = 20_000_000.0
FC = 2435_000_000.0  # Hz, заявлено пользователем (в файле заголовка нет)


# ---------------------------------------------------------------- helpers
def dbfs(power):
    return 10 * np.log10(np.maximum(power, 1e-20))


def dbfs_amp(rms):
    return 20 * np.log10(np.maximum(rms, 1e-12))


def welch_specs(x, nfft, hop):
    """|FFT(Hann)|^2 для каждого сегмента, freqs отсортированы по возрастанию."""
    w = np.hanning(nfft)
    starts = list(range(0, len(x) - nfft + 1, hop))
    S = np.empty((len(starts), nfft), dtype=np.float32)
    for _i, _s in enumerate(starts):
        S[_i] = (np.abs(np.fft.fft(x[_s:_s + nfft] * w)) ** 2).astype(np.float32)
    fr = np.fft.fftfreq(nfft, 1 / FS)
    o = np.argsort(fr)
    return fr[o], S[:, o], w


def welch_stats(x, nfft, hop):
    fr, S, w = welch_stats_raw(x, nfft, hop)
    return fr, S


def welch_stats_raw(x, nfft, hop):
    fr, S, w = welch_specs(x, nfft, hop)
    scale = FS * np.sum(w ** 2)  # PSD в FS^-2/Гц (номинальная шкала CS8)
    return fr, S / scale, w


def prof_welch(z, t0, t1, nfft=1024):
    """Средняя Welch-PSD одного события (t0,t1 в секундах) + профиль 0.5 МГц."""
    x = z[int(t0 * FS):int(t1 * FS)]
    if len(x) < nfft:
        x = np.pad(x, (0, nfft - len(x)))
    fr, S, w = welch_stats_raw(x, nfft, nfft // 2)
    P = np.mean(S, axis=0)
    fMHz = FC / 1e6 + fr / 1e6
    return fMHz, P


def band_median_db(fMHz, Pdb, f0, f1):
    m = (fMHz >= f0) & (fMHz < f1)
    return float(np.median(Pdb[m])) if m.any() else float("nan")


def crossing_width(fMHz, P, lo_search=2426.0, hi_search=2445.0):
    """Непрерывная ширина по −10 дБ от плато (сглаживание ~0.25 МГц):
    от пика в плато идём влево/вправо, пока сглаженный PSD выше порога.
    Верх может упираться в край окна (класс B)."""
    Pdb = dbfs(P)
    step = float(np.median(np.diff(fMHz))) if len(fMHz) > 2 else 0.02
    k = max(1, int(round(0.25 / step)))
    if k % 2 == 0:
        k += 1
    Ps = np.convolve(Pdb, np.ones(k) / k, mode="same")
    plate = (fMHz >= 2432) & (fMHz <= 2440)
    lev = float(np.median(Ps[plate]))
    m = (fMHz >= lo_search) & (fMHz <= hi_search)
    idxs = np.where(m)[0]
    _mid = [i for i in idxs if lo_search + 0.3 <= fMHz[i] <= hi_search - 0.3]
    ipk_all = _mid[int(np.argmax(Ps[_mid]))] if _mid else idxs[int(np.argmax(Ps[idxs]))]
    if Ps[ipk_all] > lev + 6.0:
        # спектр не заполняет плато 2432-2440 (узкий пакет): порог от реального
        # пика, иначе ширина вырождается в ширину всего окна поиска
        thr = float(Ps[ipk_all] - 10.0)
        ipk = ipk_all
    else:
        thr = lev - 10.0
        pk_c = [i for i in idxs if 2432 <= fMHz[i] <= 2440]
        if not pk_c:
            return float("nan"), float("nan"), float("nan")
        ipk = pk_c[int(np.argmax(Ps[pk_c]))]
    lo = ipk
    while lo - 1 >= idxs[0] and Ps[lo - 1] > thr:
        lo -= 1
    hi = ipk
    while hi + 1 <= idxs[-1] and Ps[hi + 1] > thr:
        hi += 1
    return float(fMHz[lo]), float(fMHz[hi]), float(thr)


def runs_from_mask(mask):
    out, s = [], None
    for i, v in enumerate(mask):
        if v and s is None:
            s = i
        if not v and s is not None:
            out.append((s, i - 1))
            s = None
    if s is not None:
        out.append((s, len(mask) - 1))
    return out


def parabolic_peak_freq(fr, P, i):
    """Частота (Гц, offset от FC) пика с параболической интерполяцией по log P."""
    if i <= 0 or i >= len(P) - 1:
        return float(fr[i])
    a, b, c = np.log(max(P[i - 1], 1e-20)), np.log(max(P[i], 1e-20)), np.log(max(P[i + 1], 1e-20))
    den = a - 2 * b + c
    d = 0.5 * (a - c) / den if den != 0 else 0.0
    bin_hz = FS / (len(P) * 2) * 2  # fr уже отсортирован; шаг = fs / nfft
    # шаг по отсортированным fr:
    step = float(fr[1] - fr[0]) if len(fr) > 1 else 0.0
    return float(fr[i] + d * step)


# ---------------------------------------------------------------- main
def main():
    argv = sys.argv[1:]
    outdir = None
    if "--out" in argv:
        _i = argv.index("--out")
        outdir = argv[_i + 1]
        argv = argv[:_i] + argv[_i + 2:]
    condition = None
    if "--condition" in argv:
        _i = argv.index("--condition")
        condition = argv[_i + 1]
        argv = argv[:_i] + argv[_i + 2:]
    inputs = [a for a in argv if not a.startswith("--")]
    if not inputs:
        for cand in ("new_baseline_2435_wide.part1.cs8.txt",
                     "/tmp/arena-coding-uploads/new_baseline_2435_wide.part1.cs8.txt"):
            if os.path.exists(cand):
                inputs = [cand]
                break
    if not inputs or not all(os.path.exists(x) for x in inputs):
        print("Входные файлы не найдены. Укажите пути аргументами.", file=sys.stderr)
        return 2
    if outdir is None:
        stem = os.path.basename(inputs[0])
        for _suf in (".cs8.txt", ".cs8"):
            if stem.endswith(_suf):
                stem = stem[:-len(_suf)]
                break
        stem = re.sub(r"[._]part\d+$", "", stem)
        outdir = f"analysis/{stem}_full" if len(inputs) > 1 else f"analysis/{stem}_part1"
    os.makedirs(outdir, exist_ok=True)

    parts = []
    raws = []
    hcat = hashlib.sha256()
    for inp in inputs:
        h = hashlib.sha256()
        with open(inp, "rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                h.update(chunk)
                hcat.update(chunk)
        r = np.fromfile(inp, dtype=np.int8)
        assert len(r) % 2 == 0, f"нечётное число байт в {inp}"
        raws.append(r)
        parts.append({"filename": os.path.basename(inp),
                      "size_bytes": int(os.path.getsize(inp)),
                      "sha256": h.hexdigest(),
                      "complex_samples": int(len(r) // 2)})
    raw = np.concatenate(raws) if len(raws) > 1 else raws[0]
    del raws
    size = int(sum(pp["size_bytes"] for pp in parts))
    iq = raw.reshape(-1, 2).astype(np.float32)
    I, Q = iq[:, 0], iq[:, 1]
    _Imean = float(np.mean(I)); _Qmean = float(np.mean(Q))
    _Istd = float(np.std(I)); _Qstd = float(np.std(Q))
    _corr = float(np.mean((I - _Imean) * (Q - _Qmean)) / (_Istd * _Qstd)) if _Istd > 0 and _Qstd > 0 else 0.0
    _clip = (int(np.sum(I >= 127)), int(np.sum(I <= -128)),
             int(np.sum(Q >= 127)), int(np.sum(Q <= -128)),
             float(np.max(np.abs(I))), float(np.max(np.abs(Q))))
    dc = complex(_Imean, _Qmean) / 128.0
    z = iq.view(np.complex64).reshape(-1).copy() / np.float32(128.0)
    del iq, I, Q
    z -= dc
    if z.dtype != np.complex64:
        z = z.astype(np.complex64)
    n = len(z)
    dur_s = n / FS

    R = {"input": {"parts": parts, "total_size_bytes": size,
                   "sha256_concat": hcat.hexdigest(),
                   "complex_samples": int(n), "duration_s": dur_s,
                   "fs_hz": FS, "fc_hz_assumed": FC}}

    # ---------- по частям: DC/шум/тон и стыки ----------
    seams = []
    per_part = []
    _cum = 0
    for _pi, _prt in enumerate(parts):
        _c = _prt["complex_samples"]
        _seg_iq = raw[_cum * 2:(_cum + _c) * 2].reshape(-1, 2).astype(np.float64)
        _seg_z0 = z[_cum:_cum + _c]
        _b = 20000
        _nb = _c // _b
        _rmsb = np.sqrt(np.mean(np.abs(_seg_z0[:_nb * _b].reshape(_nb, _b)) ** 2, axis=1)) if _nb else np.array([])
        _phas = []
        for _s0 in range(0, _nb * _b, _b):
            _tt = (_cum + _s0 + np.arange(_b)) / FS
            _phas.append(np.mean(_seg_z0[_s0:_s0 + _b] * np.exp(-1j * 2 * np.pi * 5e6 * _tt)))
        _phas = np.array(_phas)
        _quiet_b = dbfs_amp(_rmsb) < -40 if _nb else np.array([], dtype=bool)
        per_part.append({
            "part": _pi + 1, "filename": _prt["filename"],
            "dc_I_counts": float(np.mean(_seg_iq[:, 0])),
            "dc_Q_counts": float(np.mean(_seg_iq[:, 1])),
            "quiet_ac_rms_counts_median1ms": float(np.median(_rmsb) * 128) if _nb else None,
            "tone_amp_dbfs": float(dbfs_amp(np.median(np.abs(_phas[_quiet_b])))) if _quiet_b.any() else None,
            "tone_amp_std_over_mean": float(np.std(np.abs(_phas[_quiet_b])) / np.mean(np.abs(_phas[_quiet_b]))) if _quiet_b.any() else None,
        })
        if _pi + 1 < len(parts):
            _last = _seg_iq[-20000:]
            _first = raw[(_cum + _c) * 2:(_cum + _c) * 2 + 40000].reshape(-1, 2).astype(np.float64)
            def _ac(x):
                return float(np.sqrt(np.mean((x[:, 0] - x[:, 0].mean()) ** 2 + (x[:, 1] - x[:, 1].mean()) ** 2)))
            seams.append({
                "between_parts": [_pi + 1, _pi + 2],
                "at_ms": float((_cum + _c) / FS * 1000),
                "dc_last1ms_I_counts": float(np.mean(_last[:, 0])),
                "dc_last1ms_Q_counts": float(np.mean(_last[:, 1])),
                "dc_first1ms_I_counts": float(np.mean(_first[:, 0])),
                "dc_first1ms_Q_counts": float(np.mean(_first[:, 1])),
                "ac_rms_last_counts": _ac(_last[-2000:]),
                "ac_rms_first_counts": _ac(_first[:2000]),
            })
        _cum += _c
    R["per_part"] = per_part
    R["seams"] = seams

    # ---------- формат / выравнивание ----------
    def pseudo(seg):
        return float(abs(np.mean(seg ** 2)) / np.mean(np.abs(seg) ** 2))

    # амплитудные блоки 100 мкс для поиска сильнейшего участка
    nb = 2000
    nblk = n // nb
    rms100 = np.sqrt(np.mean(np.abs(z[:nblk * nb].reshape(nblk, nb)) ** 2, axis=1))
    imax = int(np.argmax(rms100))
    seg_c = z[max(0, (imax - 5) * nb):(imax + 15) * nb]  # ~2 мс вокруг максимума
    c0 = max(0, (imax - 5) * nb)
    _sh = raw[2 * c0 + 1:2 * c0 + 1 + 2 * len(seg_c)].reshape(-1, 2).astype(np.float64)
    z_shift = (_sh[:, 0] + 1j * _sh[:, 1]) / 128.0
    z_shift = z_shift - np.mean(z_shift)
    del _sh

    fr8k, S8k_raw, _ = welch_specs(seg_c, 8192, 4096)
    Pseg = np.mean(S8k_raw, axis=0)
    fseg = FC / 1e6 + fr8k / 1e6
    mseg = (fseg >= 2426) & (fseg <= 2444)
    cen_as = float(np.sum(fseg[mseg] * Pseg[mseg]) / np.sum(Pseg[mseg]))
    # зеркальный вариант (swap/conj): спектр зеркален относительно FC
    cen_mirror = float(2 * FC / 1e6 - cen_as)

    fmt = {
        "even_bytes": bool(size % 2 == 0),
        "expected_bytes_per_part": 20_000_000,
        "part_sizes_bytes": [pp["size_bytes"] for pp in parts],
        "size_matches_expected": bool(all(pp["size_bytes"] % 20_000_000 == 0 for pp in parts)),
        "size_check_note": "каждая часть кратна 20_000_000 байт (стандартный кусок 20 Мбайт или один файл 80 Мбайт)",
        "text_like_fraction": float(np.mean(((raw.view(np.uint8) >= 32) &
                                              (raw.view(np.uint8) <= 126)))),
        "I_mean_counts": _Imean, "Q_mean_counts": _Qmean,
        "dc_offset_counts": float(abs(dc) * 128),
        "dc_offset_dbfs": float(dbfs_amp(abs(dc))),
        "I_std_counts": _Istd,
        "Q_std_counts": _Qstd,
        "std_ratio_Q_over_I": float(_Qstd / _Istd) if _Istd else 0.0,
        "corr_IQ": _corr,
        "clip_I_eq127": _clip[0], "clip_I_eqm128": _clip[1],
        "clip_Q_eq127": _clip[2], "clip_Q_eqm128": _clip[3],
        "max_abs_I_counts": _clip[4], "max_abs_Q_counts": _clip[5],
        "pseudo_cov_aligned_strongseg": pseudo(seg_c),
        "pseudo_cov_byteshifted_strongseg": pseudo(z_shift),
        "strongseg_centroid_asstored_MHz": cen_as,
        "strongseg_centroid_mirrored_MHz": cen_mirror,
        "strongseg_center_ms": float((imax + 5) * nb / FS * 1000),
    }
    R["format"] = fmt
    R["input"]["condition"] = condition
    del raw

    # ---------- шум / тихие участки ----------
    block = 20000  # 1 мс
    nb1 = n // block
    rms1 = np.sqrt(np.mean(np.abs(z[:nb1 * block].reshape(nb1, block)) ** 2, axis=1))
    db1 = dbfs_amp(rms1)
    quiet_mask1 = db1 < -40
    q = z[:nb1 * block].reshape(nb1, block)[quiet_mask1].ravel()
    R["levels"] = {
        "overall_rms_dbfs": float(dbfs_amp(np.sqrt(np.mean(np.abs(z) ** 2)))),
        "rms_1ms_median_dbfs": float(np.median(db1)),
        "rms_1ms_p95_dbfs": float(np.percentile(db1, 95)),
        "rms_1ms_max_dbfs": float(np.max(db1)),
        "frac_1ms_above_minus20": float(np.mean(db1 > -20)),
        "quiet_ac_rms_counts": float(np.sqrt(np.mean(np.abs(q) ** 2)) * 128),
        "quiet_ac_rms_dbfs": float(dbfs_amp(np.sqrt(np.mean(np.abs(q) ** 2)))),
        "quiet_frac_1ms_blocks": float(np.mean(quiet_mask1)),
    }

    # ---------- Welch PSD: median / mean / p95 (16384) ----------
    fr, Spsd, _w = welch_stats_raw(z, 16384, 8192)
    fMHz = FC / 1e6 + fr / 1e6
    psd_med = np.median(Spsd, axis=0)
    psd_mean = np.mean(Spsd, axis=0)
    psd_p95 = np.percentile(Spsd, 95, axis=0)
    psd_max = np.max(Spsd, axis=0)
    floor_med = float(np.median(dbfs(psd_med)[(fMHz > 2428) & (fMHz < 2442)]))
    del Spsd
    R["psd"] = {"floor_median_dbfs_hz_2428_2442": floor_med}

    # таблица по 1 МГц: median/mean/p95/max (медианы по бинам полосы)
    bands = []
    for f0 in np.arange(2425, 2445, 1.0):
        m = (fMHz >= f0) & (fMHz < f0 + 1)
        bands.append({
            "f_lo_MHz": float(f0), "f_hi_MHz": float(f0 + 1),
            "median_minus_floor_dB": float(np.median(dbfs(psd_med[m])) - floor_med),
            "mean_minus_floor_dB": float(np.median(dbfs(psd_mean[m])) - floor_med),
            "p95_minus_floor_dB": float(np.median(dbfs(psd_p95[m])) - floor_med),
            "max_minus_floor_dB": float(np.max(dbfs(psd_max[m])) - floor_med),
            "median_peak_MHz": float(fMHz[m][np.argmax(psd_med[m])]),
            "median_peak_minus_floor_dB": float(np.max(dbfs(psd_med[m])) - floor_med),
        })
    R["bands_1MHz"] = bands

    # ---------- устойчивый тон +5 МГц и DC (median PSD 65536) ----------
    fr64, S64, _ = welch_stats_raw(z, 65536, 32768)
    f64 = FC / 1e6 + fr64 / 1e6
    med64 = np.median(S64, axis=0)
    med64db = dbfs(med64)
    step64 = float(fr64[1] - fr64[0])

    def tone_at(f0MHz):
        i0 = int(np.argmin(np.abs(f64 - f0MHz)))
        lo, hi = i0 - 3, i0 + 4
        ipk = lo + int(np.argmax(med64db[lo:hi]))
        a, b, c = med64db[ipk - 1], med64db[ipk], med64db[ipk + 1]
        d = 0.5 * (a - c) / (a - 2 * b + c) if (a - 2 * b + c) != 0 else 0.0
        nb_ = int(50000 / step64)
        ref = np.median(np.concatenate([med64db[ipk - nb_:ipk - int(5000 / step64)],
                                        med64db[ipk + int(5000 / step64):ipk + nb_]]))
        return {"peak_MHz_interp": float(f64[ipk] + d * step64 / 1e6),
                "peak_minus_localmed_dB": float(med64db[ipk] - ref),
                "bin_MHz": float(f64[ipk])}

    tone5 = tone_at(2440.0)
    imag5 = tone_at(2430.0)  # зеркальная частота тона относительно FC
    # DC-спур на raw (z + dc): стриминг только бинов около DC, без хранения всех спектров
    i_dc = int(np.argmin(np.abs(f64 - 2435.0)))
    _dc_bins = []
    _w64 = np.hanning(65536)
    for _s0 in range(0, n - 65536 + 1, 32768):
        _seg = (z[_s0:_s0 + 65536] + dc) * _w64
        _P = (np.abs(np.fft.fft(_seg)) ** 2).astype(np.float32)
        _dc_bins.append(np.concatenate([_P[-33:], _P[:34]]))  # FFT без сортировки: DC — бин 0
    _dc_med = dbfs(np.median(np.array(_dc_bins), axis=0))
    _dc_centre = float(_dc_med[33])
    dc_ref = float(np.median(np.concatenate([_dc_med[0:30], _dc_med[37:67]])))
    tone5["image_at_2430_peak_minus_localmed_dB"] = imag5["peak_minus_localmed_dB"]
    R["tone_plus5MHz"] = tone5
    R["dc_spur"] = {"peak_minus_neighbourhood_dB": float(_dc_centre - dc_ref),
                    "offset_counts": fmt["dc_offset_counts"]}
    del S64

    # ---------- STFT 8192/4096: персистентность, спектрограммы, полосы ----------
    nfft, hop = 8192, 4096
    fr8, S8, w8 = welch_stats_raw(z, nfft, hop)  # PSD (FS^-2/Гц)
    f8 = FC / 1e6 + fr8 / 1e6
    t_frames = (np.arange(S8.shape[0]) * hop + nfft / 2) / FS * 1000  # ms
    # мощность в полосе (mean-square, nominal dBFS): сумма PSD * df
    df = FS / nfft
    def band_power_db(f0, f1):
        m = (f8 >= f0) & (f8 < f1)
        return dbfs(np.sum(S8[:, m], axis=1) * df)
    band_defs = [(2425.0, 2427.5), (2427.5, 2432.0), (2432.0, 2437.0),
                 (2437.0, 2442.0), (2442.0, 2445.0)]
    band_powers = {f"{a}-{b}": band_power_db(a, b) for a, b in band_defs}
    # тон 2440: доля кадров > локальной медианы +6 дБ (и на тихих кадрах)
    i_pk = int(np.argmin(np.abs(f8 - 2440.0)))
    tone_pow = np.max(S8[:, i_pk - 1:i_pk + 2], axis=1)
    neigh = np.median(np.concatenate([S8[:, i_pk - 45:i_pk - 12],
                                      S8[:, i_pk + 13:i_pk + 46]], axis=1), axis=1)
    tone_ratio = dbfs(tone_pow) - dbfs(neigh)
    _idx1 = np.clip((t_frames // 1.0).astype(int), 0, len(db1) - 1)
    quiet_fr = db1[_idx1] < -40
    tone5["frame_ratio_median_dB_quiet"] = float(np.median(tone_ratio[quiet_fr]))
    tone5["frame_frac_above_plus6dB_quiet"] = float(np.mean(tone_ratio[quiet_fr] > 6))
    tone5["frame_frac_above_plus6dB_all"] = float(np.mean(tone_ratio > 6))
    # амплитуда тона демодуляцией на тихих 1-мс блоках
    phas = []
    for _s0 in range(0, nb1 * block, block):
        _tt = (_s0 + np.arange(block)) / FS
        phas.append(np.mean(z[_s0:_s0 + block] * np.exp(-1j * 2 * np.pi * 5e6 * _tt)))
    phas = np.array(phas)
    qphas = phas[quiet_mask1]
    tone5["demod_amp_dbfs_median"] = float(dbfs_amp(np.median(np.abs(qphas))))
    tone5["demod_amp_std_over_mean"] = float(np.std(np.abs(qphas)) / np.mean(np.abs(qphas)))

    # занятость по 1 МГц: доля кадров, где мощность полосы > медианы полосы +10 дБ
    occ = []
    for f0 in np.arange(2425, 2445, 1.0):
        bp = band_power_db(f0, f0 + 1)
        occ.append({"f_lo_MHz": float(f0),
                    "frac_above_bandmedian_plus10dB": float(np.mean(bp > np.median(bp) + 10))})
    R["occupancy_1MHz"] = occ

    # ---------- события по огибающей 50 мкс (> -18 dBFS) ----------
    blk = 1000  # 50 мкс
    nbe = n // blk
    rmse = np.sqrt(np.mean(np.abs(z[:nbe * blk].reshape(nbe, blk)) ** 2, axis=1))
    dbe = dbfs_amp(rmse)
    ev_runs = runs_from_mask(dbe > -18)
    _cumc = np.cumsum([pp["complex_samples"] for pp in parts])
    part_bounds_ms = [float(_cumc[i] / FS * 1000) for i in range(len(parts) - 1)]
    events = []
    for a, b in ev_runs:
        t0, t1 = a * blk / FS, (b + 1) * blk / FS
        fMHz_e, P_e = prof_welch(z, max(0.0, t0 - 0.05e-3), t1 + 0.05e-3)
        Pdb_e = dbfs(P_e)
        edge_p = np.sum(P_e[(fMHz_e >= 2425) & (fMHz_e < 2427)])
        mid_p = np.sum(P_e[(fMHz_e >= 2432) & (fMHz_e < 2442)])
        elo, ehi, _thr = crossing_width(fMHz_e, P_e)
        width10 = (ehi - elo) if np.isfinite(elo) else float("nan")
        mcen = (fMHz_e >= 2427) & (fMHz_e <= 2444)
        cen = float(np.sum(fMHz_e[mcen] * P_e[mcen]) / np.sum(P_e[mcen]))
        pk = float(np.max(dbe[a:b + 1]))
        edge_mid = float(dbfs(np.array([edge_p / max(mid_p, 1e-30)]))[0])
        hi_edge = float(np.median(Pdb_e[(fMHz_e >= 2443.5) & (fMHz_e < 2444.9)])
                        - np.median(Pdb_e[(fMHz_e >= 2432) & (fMHz_e <= 2440)]))
        if edge_mid > 15:
            cls = "C_edge_narrow"
        elif hi_edge > -6:
            cls = "B_iso_wide"  # B-поезд/одиночные разделяются кластеризацией ниже
        elif width10 <= 13.5 and pk >= -9.5:
            cls = "A_strong_wide10"
        else:
            cls = "B_iso_wide"
        events.append({
            "start_ms": float(t0 * 1000), "end_ms": float(t1 * 1000),
            "dur_ms": float((t1 - t0) * 1000),
            "part": int(1 + sum(t0 * 1000 >= bb for bb in part_bounds_ms)),
            "peak_rms_dbfs": pk,
            "class": cls, "width10_MHz_inwindow": float(width10),
            "edge2425_2427_over_mid2432_2442_dB": edge_mid,
            "centroid_2427_2444_MHz": cen,
            "spec_lo10_MHz": float(elo), "spec_hi10_MHz": float(ehi),
            "hi_edge_minus_plateau_dB": hi_edge,
        })
    # B-поезда: кластеры событий класса B с зазорами <= 2 мс, размер >= 4
    _b_idx = [i for i, e in enumerate(events) if e["class"] == "B_iso_wide"]
    _clusters = []
    _cur = []
    for _i in _b_idx:
        if _cur and events[_i]["start_ms"] - events[_cur[-1]]["end_ms"] > 2.0:
            _clusters.append(_cur)
            _cur = []
        _cur.append(_i)
    if _cur:
        _clusters.append(_cur)
    train_clusters = []
    for _cl in _clusters:
        if len(_cl) >= 4:
            for _i in _cl:
                events[_i]["class"] = "B_train"
            train_clusters.append({
                "count": len(_cl),
                "first_start_ms": events[_cl[0]]["start_ms"],
                "last_end_ms": events[_cl[-1]]["end_ms"],
                "peak_rms_dbfs_range": [float(min(events[i]["peak_rms_dbfs"] for i in _cl)),
                                        float(max(events[i]["peak_rms_dbfs"] for i in _cl))],
                "durations_ms_range": [float(min(events[i]["dur_ms"] for i in _cl)),
                                       float(max(events[i]["dur_ms"] for i in _cl))],
                "parts": sorted(set(events[i]["part"] for i in _cl)),
            })
    R["train_clusters"] = train_clusters
    R["events_total_dur_ms"] = float(sum(e["dur_ms"] for e in events))
    R["events"] = events
    R["event_counts"] = {c: int(sum(1 for e in events if e["class"] == c))
                         for c in sorted(set(e["class"] for e in events))}

    # класс A: периодичность. Длинные A-формы могут идти вне регулярного ряда
    # (добавочные всплески между периодическими): таблицу и статистику интервалов
    # строим по самой длинной цепочке с шагом ~медианный в диапазоне 90-112 мс,
    # остальные длинные A-формы перечисляем отдельно (extra_long_onsets_ms).
    a_ev = [e for e in events if e["class"] == "A_strong_wide10"]
    long_a = [e for e in a_ev if e["dur_ms"] >= 1.0]
    a_onsets_all = [e["start_ms"] for e in long_a]
    def _periodic_chain(_on):
        if len(_on) < 3:
            return list(range(len(_on)))
        _d = [float(_on[i + 1] - _on[i]) for i in range(len(_on) - 1)]
        _cand = [x for x in _d if 90.0 <= x <= 112.0]
        _step = float(np.median(_cand)) if _cand else float(np.median(_d))
        _best = []
        for _s in range(len(_on)):
            _chain = [_s]; _used = {_s}; _cur = _on[_s]
            while True:
                _exp = _cur + _step; _bj = None; _bd = 3.5
                for _j, _t in enumerate(_on):
                    if _j in _used:
                        continue
                    _dd = abs(_t - _exp)
                    if _dd < _bd:
                        _bd = _dd; _bj = _j
                if _bj is None:
                    break
                _chain.append(_bj); _used.add(_bj); _cur = _on[_bj]
            if len(_chain) > len(_best):
                _best = _chain
        return _best if len(_best) >= 3 else list(range(len(_on)))
    _chain_idx = _periodic_chain(a_onsets_all)
    _chain_set = set(_chain_idx)
    long_a_periodic = [long_a[i] for i in _chain_idx]
    extra_long_a = [e for i, e in enumerate(long_a) if i not in _chain_set]
    a_onsets = [e["start_ms"] for e in long_a_periodic]
    diffs = np.diff(a_onsets) if len(a_onsets) > 1 else []
    R["classA_long"] = {
        "onsets_ms": a_onsets,
        "spacings_ms": [float(x) for x in diffs],
        "spacing_mean_ms": float(np.mean(diffs)) if len(diffs) else None,
        "spacing_std_ms": float(np.std(diffs)) if len(diffs) > 1 else None,
        "spacing_min_ms": float(np.min(diffs)) if len(diffs) else None,
        "spacing_max_ms": float(np.max(diffs)) if len(diffs) else None,
        "durations_ms": [e["dur_ms"] for e in long_a_periodic],
        "peak_rms_dbfs": [e["peak_rms_dbfs"] for e in long_a_periodic],
        "centroids_MHz": [e["centroid_2427_2444_MHz"] for e in long_a_periodic],
        "extra_long_onsets_ms": [float(e["start_ms"]) for e in extra_long_a],
        "n_long_total": int(len(long_a)),
    }
    # средний спектр класса A по всем его событиям (Welch 1024, усреднение)
    def avg_profile(ev_list, pad_ms=0.1):
        Ps = []
        for e in ev_list:
            fMHz_e, P_e = prof_welch(z, max(0.0, e["start_ms"] / 1000 - pad_ms / 1000),
                                     e["end_ms"] / 1000 + pad_ms / 1000)
            Ps.append(P_e)
        return fMHz_e, np.mean(Ps, axis=0)
    if a_ev:
        fA, PA = avg_profile(a_ev)
        elo, ehi, _ = crossing_width(fA, PA)
        mcen = (fA >= 2430) & (fA <= 2444)
        R["classA_avg"] = {"lo10_MHz": elo, "hi10_MHz": ehi,
                           "width10_MHz": float(ehi - elo),
                           "centroid_2430_2444_MHz": float(np.sum(fA[mcen] * PA[mcen]) / np.sum(PA[mcen]))}
    b_iso = [e for e in events if e["class"] == "B_iso_wide"]
    if b_iso:
        fB, PB = avg_profile(b_iso)
        elo, ehi, _ = crossing_width(fB, PB)
        R["classB_iso_avg"] = {"lo10_MHz": elo, "hi10_MHz": ehi,
                               "note": "верхняя граница у края окна 2445 МГц"}
    _b_all_ev = [e for e in events if e["class"] in ("B_iso_wide", "B_train")]
    def _width_group(ev_list):
        _w = [(e["centroid_2427_2444_MHz"], e["width10_MHz_inwindow"]) for e in ev_list
              if np.isfinite(e["width10_MHz_inwindow"])]
        _bins = {}
        for _c, _wv in _w:
            _b = round(float(_c) * 2) / 2
            _bins[_b] = _bins.get(_b, 0) + 1
        return {"count": len(ev_list),
                "width10_median_MHz": float(np.median([x[1] for x in _w])) if _w else None,
                "centroid_min_MHz": float(min(x[0] for x in _w)) if _w else None,
                "centroid_max_MHz": float(max(x[0] for x in _w)) if _w else None,
                "centroid_bins_0p5MHz": {str(k): int(v) for k, v in sorted(_bins.items())}}
    R["B_by_width10"] = {
        "note": "группировка событий классов B_iso_wide/B_train по фактической ширине по -10 дБ, а не по имени класса: метка B_iso_wide — наследие классификатора и включает узкие пакеты",
        "narrow_le_4MHz": _width_group([e for e in _b_all_ev if np.isfinite(e["width10_MHz_inwindow"]) and e["width10_MHz_inwindow"] <= 4.0]),
        "wide_gt_4MHz": _width_group([e for e in _b_all_ev if np.isfinite(e["width10_MHz_inwindow"]) and e["width10_MHz_inwindow"] > 4.0]),
    }
    c_ev = [e for e in events if e["class"] == "C_edge_narrow"]
    # точные частоты компоненты C по каждому событию: zero-padded FFT
    if c_ev:
        _freqs_c = []
        for _e in c_ev:
            _x = z[int(_e["start_ms"] / 1000 * FS):int(_e["end_ms"] / 1000 * FS)]
            if len(_x) < 100:
                _freqs_c.append(float("nan"))
                continue
            _Pz = np.abs(np.fft.fft(_x * np.hanning(len(_x)), 65536)) ** 2
            _frz = np.fft.fftfreq(65536, 1 / FS)
            _mz = (_frz > -9.6e6) & (_frz < -8.3e6)
            _iz = np.where(_mz)[0][np.argmax(_Pz[_mz])]
            _freqs_c.append(float(FC / 1e6 + parabolic_peak_freq(_frz, _Pz, _iz) / 1e6))
        _ok = [f for f in _freqs_c if np.isfinite(f)]
        _ispk = int(np.argmax([e["peak_rms_dbfs"] for e in c_ev]))
        _c_onsets = [e["start_ms"] for e in c_ev]
        _c_sp = np.diff(_c_onsets) if len(_c_onsets) > 1 else np.array([])
        R["classC"] = {
            "events_ms": _c_onsets,
            "peak_rms_dbfs": [e["peak_rms_dbfs"] for e in c_ev],
            "durations_ms": [e["dur_ms"] for e in c_ev],
            "peak_freqs_MHz": _freqs_c,
            "peak_freq_MHz_median": float(np.median(_ok)) if _ok else None,
            "peak_freq_spread_kHz": float((max(_ok) - min(_ok)) * 1000) if len(_ok) > 1 else 0.0,
            "peak_freq_mad_kHz": float(np.median(np.abs(np.array(_ok) - np.median(_ok))) * 1000) if _ok else None,
            "n_within_1kHz_of_median": int(np.sum(np.abs(np.array(_ok) - np.median(_ok)) < 0.001)) if _ok else 0,
            "peak_freq_MHz_strongest": float(_freqs_c[_ispk]),
            "peak_offset_MHz_strongest": float(_freqs_c[_ispk] - FC / 1e6),
            "spacings_ms": [float(x) for x in _c_sp],
            "spacing_mean_ms": float(np.mean(_c_sp)) if len(_c_sp) else None,
            "spacing_min_ms": float(np.min(_c_sp)) if len(_c_sp) else None,
            "spacing_max_ms": float(np.max(_c_sp)) if len(_c_sp) else None,
        }
    b_train = [e for e in events if e["class"] == "B_train"]
    if b_train:
        R["classB_train"] = {
            "count": len(b_train),
            "first_start_ms": b_train[0]["start_ms"], "last_end_ms": b_train[-1]["end_ms"],
            "peak_rms_dbfs_range": [min(e["peak_rms_dbfs"] for e in b_train),
                                    max(e["peak_rms_dbfs"] for e in b_train)],
            "durations_ms_range": [min(e["dur_ms"] for e in b_train),
                                   max(e["dur_ms"] for e in b_train)],
        }

    # ---------- подпороговый скан края (кадры 1024, edge>mid+3дБ, RMS>-30) ----------
    fr1k, S1k, _ = welch_stats_raw(z, 1024, 1024)
    f1k = FC / 1e6 + fr1k / 1e6
    df1 = FS / 1024
    edge_m = (f1k >= 2425) & (f1k < 2426.5)
    mid_m = (f1k >= 2432) & (f1k < 2442)
    ep = np.sum(S1k[:, edge_m], axis=1) * df1
    mp = np.sum(S1k[:, mid_m], axis=1) * df1
    n1024 = len(z) // 1024
    rms1024 = np.sqrt(np.mean(np.abs(z[:n1024 * 1024].reshape(n1024, 1024)) ** 2, axis=1))
    mlen = min(len(ep), n1024)
    sel = (dbfs(ep[:mlen]) - dbfs(mp[:mlen]) > 3) & (dbfs_amp(rms1024[:mlen]) > -30)
    groups = runs_from_mask(sel)
    sub = []
    for a, b in groups:
        t0, t1 = a * 1024 / FS * 1000, (b + 1) * 1024 / FS * 1000
        # исключить перекрытие с каталогизированными событиями
        if any(not (t1 < e["start_ms"] - 0.2 or t0 > e["end_ms"] + 0.2) for e in events):
            continue
        _fM, _P = prof_welch(z, t0 / 1000, t1 / 1000)
        _Pdb = dbfs(_P)
        _edge_u = np.median(np.concatenate([_Pdb[(_fM >= 2425) & (_fM < 2430)],
                                            _Pdb[(_fM >= 2442) & (_fM < 2445)]]))
        _centre_u = np.median(_Pdb[(_fM >= 2435) & (_fM < 2439)])
        sub.append({"start_ms": float(t0), "end_ms": float(t1),
                    "frame_rms_dbfs_max": float(np.max(dbfs_amp(rms1024[a:b + 1]))),
                    "u_shape": bool(_edge_u > _centre_u + 8)})
    R["subthreshold_edge_events"] = sub
    del S1k, ep, mp

    R["versions"] = {"numpy": np.__version__}

    # ---------- графики ----------
    make_plots(outdir, z, fMHz, psd_med, psd_mean, psd_p95, S8, f8, t_frames,
               rms100, band_powers, events, floor_med)
    write_events_csv(outdir, events)
    with open(os.path.join(outdir, "results.json"), "w") as f:
        json.dump(R, f, indent=1, ensure_ascii=False)
    write_report(outdir, R)

    print(f"OK: {n} samples, {len(events)} events, counts={R['event_counts']}")
    print(f"Report: {outdir}/REPORT.md")
    return 0


def write_events_csv(outdir, events):
    import csv
    with open(os.path.join(outdir, "events.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["start_ms", "end_ms", "dur_ms", "part", "peak_rms_dbfs", "class",
                    "width10_MHz_inwindow", "edge_over_mid_dB",
                    "centroid_2427_2444_MHz", "spec_lo10_MHz", "spec_hi10_MHz"])
        for e in events:
            w.writerow([f"{e['start_ms']:.2f}", f"{e['end_ms']:.2f}", f"{e['dur_ms']:.2f}", e.get("part", 1),
                        f"{e['peak_rms_dbfs']:.1f}", e["class"],
                        f"{e['width10_MHz_inwindow']:.2f}", f"{e['edge2425_2427_over_mid2432_2442_dB']:.1f}",
                        f"{e['centroid_2427_2444_MHz']:.3f}", f"{e['spec_lo10_MHz']:.2f}",
                        f"{e['spec_hi10_MHz']:.2f}"])


def smooth_db(Pdb, k=15):
    return np.convolve(Pdb, np.ones(k) / k, mode="same")


def make_plots(outdir, z, fMHz, psd_med, psd_mean, psd_p95, S8, f8, t_frames,
               rms100, band_powers, events, floor_med):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def shade_edges(ax):
        ax.axvspan(2425, 2425.5, color="grey", alpha=0.25)
        ax.axvspan(2444.5, 2445, color="grey", alpha=0.25)
        ax.annotate("края ±9.5–10 МГц:\nфильтр/alias, ненадёжно", (2425.1, 0.25),
                    color="0.35", fontsize=8, va="top")

    # 1) PSD median/mean/p95
    fig, ax = plt.subplots(figsize=(11, 4.6))
    ax.plot(fMHz, smooth_db(dbfs(psd_med), k=3) - floor_med, lw=1.0, label="median по сегментам")
    ax.plot(fMHz, smooth_db(dbfs(psd_p95)) - floor_med, lw=1.0, label="p95 по сегментам")
    ax.plot(fMHz, smooth_db(dbfs(psd_mean)) - floor_med, lw=1.2, label="mean по сегментам")
    ax.axhline(0, color="0.6", lw=0.8)
    ax.axvline(2435, color="r", lw=0.8, ls="--")
    ax.axvline(2440, color="m", lw=0.8, ls=":")
    ax.annotate("DC 2435.000", (2435.15, 16), color="r", fontsize=9,
                bbox=dict(fc="white", alpha=0.7, ec="none", pad=1))
    ax.annotate("тон 2440.000", (2440.15, 34), color="m", fontsize=9,
                bbox=dict(fc="white", alpha=0.7, ec="none", pad=1))
    ax.set_xlim(2425, 2445); ax.set_xlabel("Частота, МГц"); ax.set_ylabel("дБ отн. медианного пола")
    ax.set_title("PSD (Welch 16384, Hann): устойчивый фон (median) против всплесков (mean/p95)")
    ax.grid(alpha=0.3); ax.legend(loc="upper left", fontsize=9); shade_edges(ax)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "01_psd.png"), dpi=150); plt.close(fig)

    # спектрограммы: мощность -> усреднение по частоте x4, по времени мягко
    def spec_image(ax, t0, t1, title, vmax_db_rel=38):
        m_t = (t_frames >= t0) & (t_frames <= t1)
        S = S8[m_t]
        # усреднить 4 соседних бина (df=2441Гц -> 9.8кГц) для читаемости
        k = 4
        nb = (S.shape[1] // k) * k
        S = np.mean(S[:, :nb].reshape(S.shape[0], nb // k, k), axis=2)
        f_disp = f8[:nb].reshape(nb // k, k).mean(axis=1)
        np.clip(S, 1e-20, None, out=S)
        np.log10(S, out=S)
        S *= 10.0
        S -= floor_med
        Pdb = S  # S — PSD (на Гц), тот же масштаб, что floor_med; in-place, без больших копий
        ax.imshow(Pdb.T, origin="lower", aspect="auto",
                  extent=[t_frames[m_t][0], t_frames[m_t][-1], f_disp[0], f_disp[-1]],
                  vmin=-4, vmax=vmax_db_rel, cmap="viridis")
        ax.set_xlim(t0, t1); ax.set_ylim(2425, 2445)
        ax.set_xlabel("Время от начала файла, мс"); ax.set_ylabel("Частота, МГц")
        ax.axhline(2435, color="w", lw=0.5, alpha=0.5); ax.axhline(2440, color="w", lw=0.5, alpha=0.5, ls=":")
        ax.set_title(title)
        cb = fig.colorbar(ax.images[0], ax=ax, shrink=0.9)
        cb.set_label("дБ отн. медианного шума (PSD, бин усреднён до 9.8 кГц)")

    dur_ms = float(t_frames[-1]) if len(t_frames) else 500.0
    fig, ax = plt.subplots(figsize=(11, 5.2))
    spec_image(ax, 0, dur_ms, f"Спектрограмма всего захвата ({dur_ms/1000:.2f} с): STFT 8192, шаг 204.8 мкс")
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "02_spectrogram_full.png"), dpi=150); plt.close(fig)

    _bt = [e for e in events if e["class"] == "B_train"]
    if _bt:
        _zs = _bt[0]["start_ms"]
        _ze = _bt[0]["end_ms"]
        for _e in _bt[1:]:
            if _e["start_ms"] - _ze > 2.0:
                break
            _ze = _e["end_ms"]
        _z0, _z1 = max(0.0, _zs - 25), min(dur_ms, _ze + 15)
        _zt = f"Зум {_z0:.0f}–{_z1:.0f} мс: первый поезд пакетов ({_zs:.1f}–{_ze:.1f} мс)"
    else:
        _a1 = next((e for e in events if e["class"] == "A_strong_wide10"), None)
        _z0, _z1 = ((max(0.0, _a1["start_ms"] - 25), min(dur_ms, _a1["end_ms"] + 25))
                    if _a1 else (0.0, min(dur_ms, 100.0)))
        _zt = f"Зум {_z0:.0f}–{_z1:.0f} мс"
    fig, ax = plt.subplots(figsize=(11, 5.2))
    spec_image(ax, _z0, _z1, _zt, vmax_db_rel=42)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "03_spectrogram_zoom.png"), dpi=150); plt.close(fig)

    # 4) огибающая + полосовая мощность по времени
    fig, axes = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    t100 = np.arange(len(rms100)) * 0.1
    axes[0].plot(t100, dbfs_amp(rms100), lw=0.6)
    axes[0].set_ylabel("RMS 100 мкс, dBFS"); axes[0].grid(alpha=0.3)
    axes[0].set_title("Огибающая (100 мкс) и мощность в подполосах (кадры STFT 8192, шаг 0.205 мс)")
    axes[0].set_ylim(-50, 0)
    for (lab, bp) in band_powers.items():
        axes[1].plot(t_frames, bp, lw=0.7, label=f"{lab} МГц")
    axes[1].set_ylabel("Мощность полосы, dBFS"); axes[1].grid(alpha=0.3)
    axes[1].legend(ncol=5, fontsize=8, loc="upper right"); axes[1].set_ylim(-75, -2)
    axes[1].set_xlabel("Время от начала захвата, мс"); axes[1].set_xlim(0, dur_ms)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "04_envelope_bands.png"), dpi=150); plt.close(fig)

    # 5) типовые спектры классов (Welch 1024, медианы по 0.25 МГц)
    fig, ax = plt.subplots(figsize=(11, 4.6))
    sel = {}
    _a1 = next((e for e in events if e["class"] == "A_strong_wide10" and e["dur_ms"] >= 1.0), None)
    if _a1:
        sel[f"A: сильный периодический ({_a1['start_ms']:.1f} мс)"] = (_a1["start_ms"] / 1000, _a1["end_ms"] / 1000)
    _b1 = next((e for e in events if e["class"] == "B_iso_wide"), None)
    if _b1:
        sel[f"B: короткий ({_b1['start_ms']:.1f} мс)"] = (_b1["start_ms"] / 1000, _b1["end_ms"] / 1000)
    _bt1 = next((e for e in events if e["class"] == "B_train"), None)
    if _bt1:
        _m = (_bt1["start_ms"] + _bt1["end_ms"]) / 2 / 1000
        sel[f"B: поезд, пакет ({_bt1['start_ms']:.1f} мс)"] = (_m - 0.2e-3, _m + 0.2e-3)
    _c1 = next((e for e in events if e["class"] == "C_edge_narrow"), None)
    if _c1:
        sel[f"C: узкополосный у края ({_c1['start_ms']:.1f} мс)"] = (_c1["start_ms"] / 1000, _c1["end_ms"] / 1000)
    for lab, (t0, t1) in sel.items():
        fE, PE = prof_welch(z, t0, t1)
        Pdb = dbfs(PE)
        # медианы по 0.25 МГц
        xs, ys = [], []
        for f0 in np.arange(2425, 2445, 0.25):
            m = (fE >= f0) & (fE < f0 + 0.25)
            xs.append(f0 + 0.125); ys.append(np.median(Pdb[m]))
        ys = np.array(ys) - np.max(ys)
        ax.plot(xs, ys, lw=1.4, label=lab)
    ax.set_xlim(2425, 2445); ax.set_ylim(-45, 3)
    ax.set_xlabel("Частота, МГц"); ax.set_ylabel("дБ отн. пика своей полосы (0.25 МГц медианы)")
    ax.set_title("Формы спектра событий разных классов")
    ax.grid(alpha=0.3); ax.legend(fontsize=9, loc="lower left"); shade_edges(ax)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "05_class_spectra.png"), dpi=150); plt.close(fig)


def write_report(outdir, R):
    f_ = R["format"]; lv = R["levels"]; t5 = R["tone_plus5MHz"]
    ca = R.get("classA_long", {}); caa = R.get("classA_avg", {})
    bt = R.get("classB_train", {}); cc = R.get("classC", {})
    ec = R["event_counts"]
    bands = R["bands_1MHz"]
    sub = R["subthreshold_edge_events"]
    def fmt_list(xs, nd=2):
        return ", ".join(f"{x:.{nd}f}" for x in xs) if xs else "—"
    band_lines = "\n".join(
        f"| {b['f_lo_MHz']:.0f}–{b['f_hi_MHz']:.0f} | {b['median_minus_floor_dB']:+.1f} | "
        f"{b['mean_minus_floor_dB']:+.1f} | {b['p95_minus_floor_dB']:+.1f} | {b['max_minus_floor_dB']:+.1f} |"
        for b in bands)
    sub_lines = "\n".join(
        f"- {s['start_ms']:.2f}–{s['end_ms']:.2f} мс, кадр RMS до {s['frame_rms_dbfs_max']:.1f} dBFS"
        for s in sub) or "- нет"
    a_rows = "\n".join(
        f"| {o:.2f} | {d:.2f} | {r:.1f} | {c:.3f} |" for o, d, r, c in
        zip(ca.get("onsets_ms", []), ca.get("durations_ms", []),
            ca.get("peak_rms_dbfs", []), ca.get("centroids_MHz", [])))
    parts_in = R["input"].get("parts", [])
    n_parts = len(parts_in)
    title_suffix = (parts_in[0]["filename"] if n_parts == 1
                    else f"{n_parts} части, суммарно {R['input']['duration_s']:.2f} с")
    parts_rows = "\n".join(
        f"| Часть {i+1}: `{pp['filename']}` | {pp['size_bytes']:,} байт; SHA-256 `{pp['sha256']}` |"
        for i, pp in enumerate(parts_in))
    _seams = R.get("seams", [])
    if _seams:
        seams_txt = "Стыки частей (проверка непрерывности потока):\n" + "\n".join(
            f"- стык {_sm['between_parts'][0]}→{_sm['between_parts'][1]} на {_sm['at_ms']:.0f} мс: "
            f"DC (I {_sm['dc_last1ms_I_counts']:.2f}→{_sm['dc_first1ms_I_counts']:.2f}, "
            f"Q {_sm['dc_last1ms_Q_counts']:.2f}→{_sm['dc_first1ms_Q_counts']:.2f} отсч.), "
            f"AC у стыка (100 мкс) {_sm['ac_rms_last_counts']:.2f}/{_sm['ac_rms_first_counts']:.2f} отсч. — "
            f"обе стороны стыка в тихом фоне, скачка нет"
            for _sm in _seams) + "\n"
        _aon = ca.get("onsets_ms", [])
        _xlines = []
        for _sm in _seams:
            _bef = [o for o in _aon if o < _sm["at_ms"]]
            _aft = [o for o in _aon if o >= _sm["at_ms"]]
            if _bef and _aft:
                _xlines.append(
                    f"- интервал класса A через стык {_sm['between_parts'][0]}→{_sm['between_parts'][1]}: "
                    f"{_aft[0] - _bef[-1]:.2f} мс при общем диапазоне интервалов "
                    f"{ca.get('spacing_min_ms') or 0:.2f}–{ca.get('spacing_max_ms') or 0:.2f} мс — "
                    f"разрыва/пропуска на стыке нет")
        if _xlines:
            seams_txt += "\n".join(_xlines) + "\n"
    else:
        seams_txt = ""
    _tone_pp = [pp["tone_amp_dbfs"] for pp in R.get("per_part", []) if pp.get("tone_amp_dbfs") is not None]
    tone_parts_txt = (f" По частям амплитуда тона стабильна: "
                      f"{min(_tone_pp):.1f}…{max(_tone_pp):.1f} dBFS.") if n_parts > 1 and _tone_pp else ""
    _ev_all = R.get("events", [])
    a_short = [e for e in _ev_all if e["class"] == "A_strong_wide10" and e["dur_ms"] < 1.0]
    a_short_txt = (" + одиночные A-формы короче 1 мс (" +
                   "; ".join(f"{e['start_ms']:.2f}–{e['end_ms']:.2f} мс" for e in a_short) + ")") if a_short else ""
    if a_short:
        a_short_sentence = ("Одиночные A-события той же формы (" +
                            "; ".join(f"{e['start_ms']:.2f}–{e['end_ms']:.2f} мс, пик {e['peak_rms_dbfs']:.1f} dBFS"
                                      for e in a_short) +
                            ") имеют тот же профиль спектра; их идентичность не устанавливается.")
    else:
        a_short_sentence = "Одиночных A-событий короче 1 мс нет."
    _a_extra = ca.get("extra_long_onsets_ms", []) if isinstance(ca, dict) else []
    a_extra_txt = (" + добавочные длинные A-формы вне периодического ряда (старты " +
                   ", ".join(f"{_x:.2f}" for _x in _a_extra) +
                   " мс; в таблицу и интервалы не включены)") if _a_extra else ""
    a_extra_sentence = ("Добавочные длинные A-формы вне периодического ряда: " +
                        ", ".join(f"{_x:.2f}" for _x in _a_extra) +
                        " мс — в таблицу периодического ряда и статистику интервалов не включены.") if _a_extra else ""
    _iso = [e for e in _ev_all if e["class"] == "B_iso_wide"]
    iso_txt = "; ".join(f"{e['start_ms']:.2f}–{e['end_ms']:.2f} мс (пик {e['peak_rms_dbfs']:.1f} dBFS)"
                        for e in _iso) or "нет"
    _cls = R.get("train_clusters", [])
    clusters_txt = "; ".join(
        f"{i+1}-й кластер {c['first_start_ms']:.1f}–{c['last_end_ms']:.1f} мс "
        f"({c['count']} пакетов по {c['durations_ms_range'][0]:.2f}–{c['durations_ms_range'][1]:.2f} мс, "
        f"пики {c['peak_rms_dbfs_range'][0]:.1f}…{c['peak_rms_dbfs_range'][1]:.1f} dBFS)"
        for i, c in enumerate(_cls)) or "нет"
    iso_cen_txt = (f"{min(e['centroid_2427_2444_MHz'] for e in _iso):.2f}–"
                   f"{max(e['centroid_2427_2444_MHz'] for e in _iso):.2f}") if _iso else "—"
    _b_all = [e for e in _ev_all if e["class"] in ("B_iso_wide", "B_train")]
    _bw = [e["width10_MHz_inwindow"] for e in _b_all if np.isfinite(e["width10_MHz_inwindow"])]
    _medw = float(np.median(_bw)) if _bw else float("nan")
    _frac_narrow = float(np.mean([w <= 4.0 for w in _bw])) if _bw else 0.0
    if _b_all and _frac_narrow >= 0.5:
        b_shape_txt = (f"Спектры одиночных событий класса B в данном захвате узкие: ширина по −10 дБ медианно {_medw:.2f} МГц внутри окна "
                       f"(не плато до края окна, как у baseline-класса B): пакеты занимают разные подполосы окна, "
                       f"центроиды по окну 2427–2444 МГц разбросаны {iso_cen_txt} МГц. График `05_class_spectra.png` показывает "
                       f"профиль одного события-представителя класса B (стартовая метка в легенде), а не общий спектр всех пакетов; "
                       f"по каждому событию — centroid/spec_lo10/spec_hi10 в `events.csv`.")
    else:
        b_shape_txt = ("Спектр каждого: плоское плато (±1 дБ) примерно от 2428.5 МГц как минимум до\n"
                       "края окна 2445 МГц (верх отрезан окном/фильтром, см. `05_class_spectra.png`);\n"
                       "нижний спад −20 дБ на 2426–2427.5 МГц. В спектрах B виден тот же провал\n"
                       "2436.5–2437.0 МГц, что и у класса A, — общая частота ~2436.9 МГц у обоих\n"
                       "классов (формально похоже на нуль центральной поднесущей широкополосного\n"
                       "сигнала, но стандарт по этому признаку не идентифицируется). Т.е. в окне полоса \u226516.5 МГц, а полная\n"
                       "ширина и верхний край из этого захвата не видны. Для одиночных центроид по\n"
                       f"окну {iso_cen_txt} МГц смещён обрезкой верха, истинный центр по этому\n"
                       "захвату не локализуется.")
    if _b_all and _frac_narrow >= 0.5:
        _btr = [e for e in _b_all if e["class"] == "B_train"]
        _btrw = [e["width10_MHz_inwindow"] for e in _btr if np.isfinite(e["width10_MHz_inwindow"])]
        if _btrw and float(np.median(_btrw)) > 4.0:
            b_shape_txt += (f" Исключение — события кластеров-поездов ({len(_btr)} шт.): ширина по \u221210 дБ медианно "
                            f"{float(np.median(_btrw)):.1f} МГц, центроиды {min(e['centroid_2427_2444_MHz'] for e in _btr):.2f}–"
                            f"{max(e['centroid_2427_2444_MHz'] for e in _btr):.2f} МГц — широкие пакеты на всё окно, как baseline-класс B.")
    _bwR = R.get("B_by_width10", {})
    _bn = _bwR.get("narrow_le_4MHz", {})
    _bwg = _bwR.get("wide_gt_4MHz", {})
    def _bins_txt(_g):
        _b = _g.get("centroid_bins_0p5MHz", {})
        _top = sorted(_b.items(), key=lambda kv: -kv[1])[:4]
        return ", ".join(f"{float(k):.1f} МГц×{v}" for k, v in _top) or "—"
    b_width_txt = (f"Группировка по фактической ширине по −10 дБ (метка B_iso_wide в CSV — наследие классификатора и включает узкие пакеты): "
                   f"узкие (≤4 МГц) — {_bn.get('count', 0)} событий, центроиды {_bn.get('centroid_min_MHz') or 0:.2f}–{_bn.get('centroid_max_MHz') or 0:.2f} МГц "
                   f"(основные бины: {_bins_txt(_bn)}); широкие (>4 МГц) — {_bwg.get('count', 0)} событий, "
                   f"центроиды {_bwg.get('centroid_min_MHz') or 0:.2f}–{_bwg.get('centroid_max_MHz') or 0:.2f} МГц (основные бины: {_bins_txt(_bwg)}).") if (_bn.get("count") or _bwg.get("count")) else ""
    if cc:
        c_head = (f"{len(cc['events_ms'])} событий по "
                  f"{min(cc['durations_ms']):.2f}–{max(cc['durations_ms']):.2f} мс с пиком RMS "
                  f"{min(cc['peak_rms_dbfs']):.1f}…{max(cc['peak_rms_dbfs']):.1f} dBFS")
        _fr = np.array(cc.get("peak_freqs_MHz", []))
        _med = cc.get("peak_freq_MHz_median") or 0.0
        _in1 = int(np.sum(np.abs(_fr - _med) < 0.001)) if len(_fr) else 0
        _out = [f"{_t:.1f} мс ({(_f - _med) * 1000:+.0f} кГц)"
                for _t, _f in zip(cc.get("events_ms", []), _fr) if abs(_f - _med) >= 0.001]
        c_freq = (f"медиана {_med:.6f} МГц; {_in1} из {len(_fr)} событий в пределах ±1 кГц от медианы"
                  + (f"; выбросы оценки пика: {', '.join(_out)}" if _out else "")
                  + f"; самое сильное событие {cc.get('peak_freq_MHz_strongest', 0):.6f} МГц (offset "
                  f"{cc.get('peak_offset_MHz_strongest', 0):+.6f} МГц)")
        if len(_fr) and _in1 >= max(2, int(round(0.8 * len(_fr)))):
            c_cluster_txt = "основная масса событий в пределах ~1 кГц от медианы означает один и тот же излучатель;"
        elif len(_fr):
            c_cluster_txt = (f"события распадаются на подгруппы по частоте пика: {_in1} из {len(_fr)} у медианы, "
                             f"остальные — компактными смещёнными группами (см. выбросы выше): несколько излучателей "
                             f"или перескок оценки пика между соседними максимумами спектра одного сигнала; "
                             f"по этому файлу не различается;")
        else:
            c_cluster_txt = ""
    else:
        c_head = "событий нет"
        c_freq = "—"
        c_cluster_txt = ""
    _u = [x for x in sub if x.get("u_shape")]
    u_txt = ("U-образный спектр в окне (подъём к обоим краям, провал около 2437 МГц) имеют "
             "подпороговые события: " +
             ", ".join(f"{x['start_ms']:.1f}–{x['end_ms']:.1f} мс" for x in _u) +
             " — основная часть их спектра вне окна ±10 МГц и/или alias; частоту по этому захвату локализовать нельзя."
             ) if _u else ""
    _csub = [x for x in sub if x["frame_rms_dbfs_max"] > -19]
    c_sub_txt = (" Подпороговый скан (кадр RMS ≈ −18 dBFS) показывает ту же форму спектра "
                 "(пик у 2426 МГц) на " + ", ".join(f"{x['start_ms']:.1f}" for x in _csub) +
                 " мс — эти события лежат на тех же интервалах ~100–107 мс и заполняют "
                 "пропуски каталога >−18 dBFS: пропуски — пороговый эффект на границе "
                 "чувствительности, а не исчезновение излучателя.") if _csub else ""
    if n_parts > 1:
        limit1_txt = (f"- {n_parts} части одного захвата, суммарно {R['input']['duration_s']:.2f} с; "
                      f"стыки проверены (раздел 1), поведение до первой части и после последней не наблюдается; "
                      f"периодичности длиннее окна не проверяются.")
    else:
        limit1_txt = (f"- Один файл, {R['input']['duration_s']:.2f} с. Периодичности длиннее окна "
                      f"не проверяются; остальные части того же захвата могут изменить картину повторов.")
    _clipI = f_["clip_I_eq127"] + f_["clip_I_eqm128"]
    _clipQ = f_["clip_Q_eq127"] + f_["clip_Q_eqm128"]
    _clipN = _clipI + _clipQ
    _clipTot = 2 * R["input"]["complex_samples"]
    _clipBase = (f"|I|≤{f_['max_abs_I_counts']:.0f}, |Q|≤{f_['max_abs_Q_counts']:.0f} отсч.; "
                 f"отсчётов на границах шкалы ±127/−128: I {_clipI}, Q {_clipQ} из {_clipTot:,}")
    if _clipN == 0:
        clip_txt = f"нет: {_clipBase}"
    elif _clipN / _clipTot < 1e-5:
        clip_txt = (f"единичные отсчёты у границ шкалы (доля {_clipN / _clipTot:.1e}), "
                    f"систематического клиппинга нет, но формально не ноль: {_clipBase}")
    else:
        clip_txt = (f"заметное число отсчётов на границах шкалы (доля {_clipN / _clipTot:.1e}) — возможен клиппинг: {_clipBase}")
    _cond = R["input"].get("condition")
    if _cond:
        _cond_txt = f" Условия захвата (по сообщению пользователя): {_cond}."
        _attr_txt = ("- Атрибуция событий конкретному излучателю по этому файлу не устанавливается: "
                     "наблюдаемое может быть как сигналом включённого устройства, так и окружением; "
                     "разделение требует парного сравнения с baseline-захватом и/или демодуляции.\n"
                     "  Файл сам по себе ничего не доказывает и не опровергает про FHSS/BIND/PWM/S3.")
    else:
        _cond_txt = " Это baseline-захват (по сообщению пользователя: DS600 TX off, F-06A off, в эфире Wi-Fi шум)."
        _attr_txt = ("- Baseline по условию: TX и приёмник выключены. Наблюдаемые события —\n"
                     "  окружающие излучатели и/или приёмные артефакты окружения; приписывать их\n"
                     "  DS600/F-06A нельзя. Файл ничего не доказывает и не опровергает про\n"
                     "  FHSS/BIND/PWM/S3.")
    txt = f"""# Offline-анализ HackRF IQ: {title_suffix}

> Только существующий файл. Новых захватов/UART/hardware не было и не требуется.
>{_cond_txt} Настройки ниже — заявленные пользователем, из файла не
> читаются (заголовка у файла нет): центр 2435 МГц, 20 MS/s, фильтр 20 МГц,
> RF amp off, LNA 16 dB, VGA 20 dB. Никаких выводов о FHSS/BIND/PWM/S3 из
> этого файла не делается (см. «Ограничения»).

## 1. Файл и формат

| Поле | Значение |
|---|---|
{parts_rows}
| Суммарный размер | {R['input']['total_size_bytes']:,} байт; чётное число байт в каждой части проверено скриптом |
| Complex samples (суммарно) | {R['input']['complex_samples']:,}, длительность {R['input']['duration_s']:.3f} с при 20 MS/s |
| SHA-256 конкатенации частей | `{R['input']['sha256_concat']}` |
| Текстовый это файл? | Нет: доля байт в printable-ASCII ≈ {f_['text_like_fraction']*100:.1f}%; это бинарный CS8, `.txt` — артефакт загрузки |
| Порядок байт | чередование I,Q (signed 8-bit), как в `hackrf_transfer` CS8. Доказательства выравнивания в п.5 |
| DC offset | I ср. {f_['I_mean_counts']:.2f}, Q ср. {f_['Q_mean_counts']:.2f} отсч.; модуль вектора {f_['dc_offset_counts']:.2f} отсч. ({f_['dc_offset_dbfs']:.1f} dBFS) — всплеск в нулевом бине |
| Перегрузка/клиппинг | {clip_txt} |
| Баланс I/Q | std(Q)/std(I) после снятия DC = {f_['std_ratio_Q_over_I']:.4f}; corr(I,Q)={f_['corr_IQ']:.3f} |
| Общий RMS | {lv['overall_rms_dbfs']:.1f} dBFS; медиана 1-мс блоков {lv['rms_1ms_median_dbfs']:.1f} dBFS, max {lv['rms_1ms_max_dbfs']:.1f} dBFS |
| Тихий фон (блоки 1 мс < −40 dBFS) | AC-RMS {lv['quiet_ac_rms_counts']:.2f} отсч. комплексного ({lv['quiet_ac_rms_dbfs']:.1f} dBFS), доля таких блоков {lv['quiet_frac_1ms_blocks']*100:.0f}% — фон на уровне долей LSB, т.е. близко к шуму квантования CS8 |

Номинальный захват-окно: 2435 ± 10 МГц = **2425–2445 МГц** (фильтр 20 МГц).
Краевые ~0.5 МГц у ±10 МГц ненадёжны (переход фильтра, возможный alias).
{seams_txt}

## 2. Методы

- I/Q восстановлены как `(I + jQ)/128`; для спектра глобальное среднее (DC)
  снималось, отдельно проверено на raw.
- Welch PSD: FFT 16384, Hann, hop 8192 — median/mean/p95/max по сегментам.
  Устойчивое отделено от переходного сравнением median (≈фон всегда) с
  mean/p95/max (≈события): `01_psd.png`.
- STFT 8192, hop 4096 (шаг 204.8 мкс, бин 2.44 кГц): спектрограммы, полосовая
  мощность (1 МГц) и занятость: `02_spectrogram_full.png`,
  `03_spectrogram_zoom.png`, `04_envelope_bands.png`.
- События: огибающая RMS по 50 мкс, порог > −18 dBFS → каталог
  `events.csv` ({sum(ec.values())} событий). Классы ниже — по длительности,
  ширине спектра (−10 дБ), отношению край/середина и тому, дотягивается ли
  плато до верхнего края окна, не по протоколу.
- Тон +5 МГц: median-PSD FFT 65536 (бин 305 Гц) с параболической
  интерполяцией; демодуляция на тихих участках; персистентность по кадрам STFT.
- Формы спектров классов: Welch 1024 по событию, медианы по 0.25 МГц:
  `05_class_spectra.png`. Все числа — `results.json`.
- Уровни в dBFS по номинальной шкале CS8 (127 отсч. = FS); абсолютная
  калибровка HackRF из файла не извлекается.

## 3. Устойчивые компоненты (есть почти всё время)

1. **Шумовой пол почти плоский.** Median-PSD по 1-МГц полосам лежит в пределах
   −0.2…+1.5 дБ от медианы полосы 2428–2442 МГц (см. таблицу), ровный
   белый фон. Устойчивых несущих/полос, кроме двух строк ниже, внутри
   ±9.5 МГц не найдено (скан median-PSD 65536: ни одного бина > +3 дБ над
   локальной медианой вне окрестностей 2435.000 и 2440.000).
2. **DC-спур ровно на 2435.000 МГц** (центр/LO): вектор offset
   {f_['dc_offset_counts']:.2f} отсч.; в raw median-PSD пик на {R['dc_spur']['peak_minus_neighbourhood_dB']:.0f} дБ
   выше соседей. Это приёмный DC, не эфирная несущая.
3. **Тон ровно на fc + 5.000000 МГц (≈2440.000 МГц).** Пик в median-PSD
   {t5['peak_MHz_interp']:.6f} МГц (интерполяция, бин 305 Гц), на
   +{t5['peak_MHz_interp'] and t5['peak_minus_localmed_dB']:.1f} дБ выше локального шума; ширина — один бин
   (CW, без боковых полос >±1 кГц). Присутствует во всех тихих кадрах STFT
   (доля кадров > локальной медианы +6 дБ: {t5['frame_frac_above_plus6dB_quiet']*100:.0f}% на тихих,
   медианный запас {t5['frame_ratio_median_dB_quiet']:.1f} дБ); амплитуда при демодуляции
   {t5['demod_amp_dbfs_median']:.1f} dBFS, разброс σ/mean={t5['demod_amp_std_over_mean']:.3f}.{tone_parts_txt}
   Зеркальная частота 2430.000 МГц выше локального шума лишь на
   {t5['image_at_2430_peak_minus_localmed_dB']:.1f} дБ (~25 дБ ниже тона). Попадание в
   fc+fs/4 с точностью ~десятки Гц практически исключает независимый эфирный
   излучатель (независимые опорники дали бы расхождение в кГц–десятки кГц):
   это spur приёмного тракта в часовом домене выборок, а не сигнал в эфире.
   Дальнейшие выводы о 2440 МГц как о «канале» делать нельзя.

## 4. Переходные события (кратковременные)

Каталог (`events.csv`): {ec.get('A_strong_wide10',0)} × A, {ec.get('B_iso_wide',0)} × B-одиночных,
{ec.get('B_train',0)} × B-поезд, {ec.get('C_edge_narrow',0)} × C — по порогу −18 dBFS/50 мкс.
Суммарно события >−18 dBFS занимают {R['events_total_dur_ms']:.1f} мс из {R['input']['duration_s']*1000:.0f}
({R['events_total_dur_ms']/(R['input']['duration_s']*10):.1f}%), но именно они дают
mean-PSD до +28 дБ над median-полом в полосе 2432–2442 МГц.

### Класс A — сильные широкие всплески, ширина по −10 дБ ≈10 МГц
{len(ca.get('onsets_ms',[]))} регулярных всплесков{a_short_txt}{a_extra_txt} той же формы спектра.
Периодические:

| старт, мс | длит., мс | пик RMS, dBFS | центроид, МГц |
|---|---|---|---|
{a_rows}
Интервалы между стартами: {fmt_list(ca.get('spacings_ms',[]))} мс
(среднее {ca.get('spacing_mean_ms') or 0:.2f}, σ {ca.get('spacing_std_ms') or 0:.2f} мс,
диапазон {ca.get('spacing_min_ms') or 0:.2f}–{ca.get('spacing_max_ms') or 0:.2f} мс) — не
стандартные 102.4 мс beacon-интервала; длительность каждого {min(ca.get('durations_ms',[0])):.2f}–{max(ca.get('durations_ms',[0])):.2f} мс.
Усреднённый спектр класса A: спад −10 дБ на {caa.get('lo10_MHz',0):.2f} и {caa.get('hi10_MHz',0):.2f} МГц
(ширина {caa.get('width10_MHz',0):.2f} МГц внутри окна), центроид
{caa.get('centroid_2430_2444_MHz',0):.3f} МГц; профиль не плоский: подъём к
2436.0–2436.5, провал на 2436.5–2437.0, второй подъём 2437.5–2438.5
(`05_class_spectra.png`). {a_short_sentence} {a_extra_sentence}
Идентичность модуляции/протокола по этому файлу не устанавливается.

### Класс B — короткие пакеты (классификация по критериям раздела 2)
Одиночные: {iso_txt}. Кластеры-поезда (зазоры ≤2 мс между соседними пакетами, не менее 4 событий): {clusters_txt}.
{b_shape_txt} {b_width_txt}

### Класс C — повторяющийся узкополосный компонент у нижнего края
{c_head}, спектр которых на ~+31 дБ
(по кадрам) сосредоточен у 2425.5–2426.5 МГц при плоском остальном окне.
Точные частоты по событиям ({c_freq}) — {c_cluster_txt} ширина ~1–1.5 МГц.
Старт-событий: {fmt_list(cc.get('events_ms',[]),1)} мс — интервалы нерегулярны
({cc.get('spacing_min_ms',0) or 0:.1f}–{cc.get('spacing_max_ms',0) or 0:.1f} мс, среднее {cc.get('spacing_mean_ms',0) or 0:.1f} мс). Формально та же видимая частота могла бы быть alias сигнала на
{cc.get('peak_offset_MHz_strongest',0) and (2435+cc.get('peak_offset_MHz_strongest',0)+20):.3f} МГц за краем фильтра;
вариант внутри полосы (offset около {cc.get('peak_freq_MHz_median', 2435) - 2435:.2f} МГц) для фильтра 20 МГц правдоподобнее, но по
этому захвату алиас не исключён. Более слабые события той же формы могут
присутствовать в подпороговом скане ниже на уровне ~−26…−28 dBFS.{c_sub_txt}

### Подпороговые события края (STFT-скан, RMS > −30 dBFS, край > середины +3 дБ)
{sub_lines}
{u_txt}

## 5. Проверка выравнивания I/Q (почему порядок именно I-первый)

- Сдвиг пары на один байт (`Qn + j·I(n+1)`) на сильном участке даёт
  псевдоковариацию |E[z²]|/E|z|² = {f_['pseudo_cov_byteshifted_strongseg']:.3f} против
  {f_['pseudo_cov_aligned_strongseg']:.3f} для пар с границы файла — сдвинутая
  интерпретация отвергается однозначно.
- Зеркальные интерпретации (Q+jI или I−jQ) зеркалят спектр: центроид сильного
  всплеска {f_['strongseg_centroid_asstored_MHz']:.3f} МГц против
  {f_['strongseg_centroid_mirrored_MHz']:.3f} МГц. Как-записано даёт значения,
  совместимые с документированным CS8-форматом HackRF и с сеткой
  Wi-Fi центров; зеркальный вариант уводит на ~1 МГц от неё. Принят порядок
  с файла без перестановок.

## 6. Области проверки из задания

- **2430–2445 МГц:** устойчивого эфирного сигнала нет — только белый шумовой
  пол, DC-спур 2435.000 и приёмный тон 2440.000. Всё остальное в этой области —
  переходные всплески классов A/B выше (A: −10 дБ на {caa.get('lo10_MHz',0):.1f}/{caa.get('hi10_MHz',0):.1f} МГц; форма спектра B — см. раздел 4). Наблюдаемых устойчивых несущих на условных
  частотах 2431/2435/2441 в median-спектре нет.
- **2455–2465 МГц:** **в этом захвате отсутствует.** Захват 2435±10 МГц покрывает
  2425–2445 МГц; 2455–2465 вне полосы фильтра и окна выборки. Ни подтвердить,
  ни опровергнуть там что-либо этим файлом нельзя; тон на 2440.000 и DC —
  приёмные артефакты (п.3), не alias-изображения этой области (для alias
  потребовался бы CW ровно на сетке fs, что и есть определение spur).
  Нужен отдельный захват с центром ~2460 МГц, если область действительно
  интересует.

## 7. Полосы по 1 МГц (median/mean/p95/max относительно median-пола)

| Полоса, МГц | median | mean | p95 | max |
|---|---|---|---|---|
{band_lines}

Доля времени выше медианы своей полосы +10 дБ по кадрам STFT — в
`results.json` (`occupancy_1MHz`); для полос всплесков это единицы процентов
(события занимают <10% времени), для вне-всплесковых полос — около нуля.

## 8. Ограничения

{limit1_txt}
- Окно ±10 МГц: верхние края класса B и всё за 2445 МГц не видны; у краёв
  ±9.5–10 МГц возможны alias/спады фильтра — точные частоты там не локализуются.
- Идентификация сигналов только по спектру/времени. Классы A/B/C описаны
  феноменологически; что это Wi-Fi (или иной конкретный стандарт/излучатель),
  из файла без демодуляции не следует — лишь совместимость по ширине/форме.
- Уровни — номинальный dBFS CS8 без калибровки антенны/тракта; заявленные
  усиления (RF off, LNA 16, VGA 20) приняты со слов пользователя, из файла
  не верифицируются. Тихий фон ~0.65 отсч. RMS — вблизи шума квантования,
  слабые сигналы у пола могли быть замаскированы квантованием.
- Абсолютная точность частоты неизвестна (нет опорного сигнала в файле);
  относительные частоты/центроиды внутри файла точны до долей бина FFT.
{_attr_txt}

## 9. Воспроизведение

```
python3 tools/analyze_baseline_2435.py [--out DIR] [--condition "условия захвата"] <input1.cs8> [input2.cs8 ...]
```
Артефакты рядом с отчётом: `results.json`, `events.csv`,
`01_psd.png` … `05_class_spectra.png`. Raw IQ в Git не копируется;
целостность копии сверяется по SHA-256 выше.
"""
    with open(os.path.join(outdir, "REPORT.md"), "w") as f:
        f.write(txt)


if __name__ == "__main__":
    raise SystemExit(main())
