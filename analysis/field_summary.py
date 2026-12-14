#!/usr/bin/env python3
# Author: Eduardo S. Ferreira (ISEL), 2026
# -*- coding: utf-8 -*-
"""
Analise dos testes de campo do ISEL Asset Tracker (LoRaWAN/velocipede).

Le o tracker_log.jsonl gerado pelo "Logger JSONL v1.1" no Node-RED e produz
resumos quantitativos para os capitulos de Testes e Resultados do relatorio.

Uso:
    python3 analise_testes_campo.py [caminho/tracker_log.jsonl]
    (default: ./tracker_log.jsonl)

Saidas:
    - relatorio no terminal
    - resumo_testes.md   (texto pronto a colar no relatorio)
    - testes_limpos.csv  (uma linha por uplink, para analise propria)
    - graficos PNG (se o matplotlib estiver instalado):
        ttff_hist.png, rssi_tempo.png

Requisitos: pandas  (pip install pandas).  matplotlib e opcional.
"""

import sys
import os
import json

try:
    import pandas as pd
except ImportError:
    print("Falta o pandas. Instala com:  pip install pandas")
    sys.exit(1)


def load_jsonl(path):
    """Le o JSONL, ignora linhas vazias, invalidas e eventos non-uplink."""
    rows = []
    with open(path, "r", encoding="utf-8") as f:
        for ln, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:
                print(f"[aviso] linha {ln} invalida, ignorada")
                continue
            if rec.get("kind") == "non-uplink":
                continue
            rows.append(rec)
    return rows


def airtime_to_s(v):
    """'0.493568s' -> 0.493568 (float)."""
    if isinstance(v, (int, float)):
        return float(v)
    if isinstance(v, str):
        try:
            return float(v.rstrip("s"))
        except ValueError:
            return None
    return None


def pct(n, d):
    return f"{(100.0 * n / d):.1f}%" if d else "n/a"


def vc_lines(series, total):
    """Linhas formatadas de value_counts com percentagem."""
    out = []
    for k, c in series.value_counts(dropna=False).items():
        out.append(f"    {str(k):<12} {c:>5}  ({pct(c, total)})")
    return out


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "tracker_log.jsonl"
    if not os.path.exists(path):
        print(f"Ficheiro nao encontrado: {path}")
        print("Copia o tracker_log.jsonl para junto deste script ou passa o caminho como argumento.")
        sys.exit(1)

    rows = load_jsonl(path)
    if not rows:
        print("Sem uplinks validos no ficheiro.")
        sys.exit(0)

    df = pd.DataFrame(rows)
    df["ts"] = pd.to_datetime(df["ts"], errors="coerce", utc=True)
    df = df.sort_values("ts").reset_index(drop=True)
    if "airtime" in df.columns:
        df["airtime_s"] = df["airtime"].apply(airtime_to_s)

    n = len(df)
    R = []  # linhas do relatorio (terminal + markdown)

    def w(s=""):
        R.append(s)
        print(s)

    w("=" * 64)
    w(f"ANALISE DE TESTES DE CAMPO   ({n} uplinks)")
    w("=" * 64)

    # --- Periodo ---
    t0, t1 = df["ts"].min(), df["ts"].max()
    if pd.notna(t0) and pd.notna(t1):
        dur_h = (t1 - t0).total_seconds() / 3600.0
        w(f"Periodo : {t0}  ->  {t1}")
        w(f"Duracao : {dur_h:.1f} h")
        if dur_h > 0:
            w(f"Cadencia: {n / dur_h:.1f} uplinks/h")

    # --- Perda de uplinks (saltos no f_cnt) ---
    # O f_cnt e incrementado pelo device a CADA transmissao. Se a sequencia
    # recebida tiver buracos, esses uplinks foram transmitidos mas perdidos no
    # ar (cobertura/RF fraca). Distingue "device nao transmitiu" de "transmitiu
    # mas nao chegou".
    if "f_cnt" in df.columns and df["f_cnt"].notna().any():
        fc = df["f_cnt"].dropna().astype(int).tolist()
        recv = len(fc)
        missing = []
        for a, b in zip(fc, fc[1:]):
            if b > a + 1:
                missing.extend(range(a + 1, b))
            # b <= a: provavel rejoin/reset do contador, ignora-se
        lost = len(missing)
        expected = recv + lost
        w("\n-- Perda de uplinks (f_cnt) --")
        w(f"    recebidos: {recv}   transmitidos (est.): {expected}   "
          f"perdidos: {lost}  ({pct(lost, expected)})")
        if missing:
            preview = ", ".join(str(m) for m in missing[:20])
            w(f"    f_cnt em falta: {preview}{' ...' if lost > 20 else ''}")
            w("    (perdidos = transmitidos mas nao recebidos = cobertura/RF fraca)")

    # --- Tipo e origem da posicao ---
    w("\n-- Tipo de payload --")
    for l in vc_lines(df["type"], n):
        w(l)
    if "fix_source" in df.columns:
        w("\n-- Origem da posicao (fix_source) --")
        for l in vc_lines(df["fix_source"], n):
            w(l)
    if "gps_start" in df.columns:
        starts = df[df["gps_start"].notna()]
        if len(starts):
            w("\n-- Tipo de arranque GPS (fixes frescos) --")
            for l in vc_lines(starts["gps_start"], len(starts)):
                w(l)

    # --- Wake reason ---
    if "wake_reason" in df.columns:
        w("\n-- Motivo de wake --")
        for l in vc_lines(df["wake_reason"], n):
            w(l)

    # --- Fix em MOVIMENTO (valida GPS quente) ---
    if "wake_reason" in df.columns and "fix_source" in df.columns:
        mv = df[df["wake_reason"] == "movimento"]
        if len(mv):
            fresh = (mv["fix_source"] == "fresh").sum()
            w("\n-- Fix em MOVIMENTO (wake=movimento) --")
            w(f"    ciclos por movimento : {len(mv)}")
            w(f"    com fix fresco       : {fresh}  ({pct(fresh, len(mv))})")
            w(f"    sem posicao (alive)  : {(mv['fix_source'] == 'none').sum()}")
        # --- Fix PARADO (valida reporte parado) ---
        tm = df[df["wake_reason"] == "timer"]
        if len(tm):
            w("\n-- Heartbeat PARADO (wake=timer) --")
            for l in vc_lines(tm["fix_source"], len(tm)):
                w(l)

    # --- TTFF (fixes frescos) ---
    if "ttff_s" in df.columns:
        ttff = df.loc[df.get("fix_source", "") == "fresh", "ttff_s"].dropna()
        if len(ttff):
            w("\n-- TTFF dos fixes frescos (s) --")
            w(f"    n={len(ttff)}  min={ttff.min():.0f}  mediana={ttff.median():.0f}  "
              f"media={ttff.mean():.1f}  max={ttff.max():.0f}")
            hot = (ttff <= 10).sum()
            w(f"    hot start (<=10s): {hot} ({pct(hot, len(ttff))})  |  "
              f"cold (>10s): {len(ttff) - hot}")

    # --- RF ---
    if "rssi_ul" in df.columns:
        rssi = df["rssi_ul"].dropna()
        snr = df["snr_ul"].dropna() if "snr_ul" in df.columns else pd.Series(dtype=float)
        w("\n-- Radio (uplink, gateway de melhor sinal) --")
        if len(rssi):
            w(f"    RSSI dBm : min={rssi.min():.0f}  mediana={rssi.median():.0f}  max={rssi.max():.0f}")
        if len(snr):
            w(f"    SNR  dB  : min={snr.min():.1f}  mediana={snr.median():.1f}  max={snr.max():.1f}")
        if "n_gateways" in df.columns:
            w(f"    gateways/uplink (media): {df['n_gateways'].mean():.1f}")
        if "gateway" in df.columns:
            w("    RSSI medio por gateway:")
            g = df.dropna(subset=["gateway"]).groupby("gateway")["rssi_ul"].agg(["count", "mean"])
            for gw, r in g.iterrows():
                w(f"        {gw:<16} n={int(r['count']):>4}  RSSI medio={r['mean']:.0f} dBm")

    # --- Airtime / FUP ---
    if "airtime_s" in df.columns and df["airtime_s"].notna().any():
        by_day = df.dropna(subset=["airtime_s"]).copy()
        by_day["dia"] = by_day["ts"].dt.date
        agg = by_day.groupby("dia")["airtime_s"].agg(["count", "sum"])
        w("\n-- Airtime por dia (FUP TTN: 30 s/dia) --")
        for dia, r in agg.iterrows():
            flag = "  <-- ACIMA DO FUP" if r["sum"] > 30 else ""
            w(f"    {dia}: {int(r['count'])} uplinks, airtime {r['sum']:.1f}s{flag}")

    # --- Bateria ---
    if "battery_v" in df.columns and df["battery_v"].notna().any():
        b = df["battery_v"].dropna()
        w("\n-- Bateria (V) --")
        w(f"    primeira={b.iloc[0]:.3f}  ultima={b.iloc[-1]:.3f}  min={b.min():.3f}  max={b.max():.3f}")

    # --- Diagnostico ---
    if "had_crash" in df.columns:
        crashes = df["had_crash"].fillna(False).sum()
        w("\n-- Diagnostico --")
        w(f"    uplinks com crash reportado: {int(crashes)}")
    # contadores de reset (do payload descodificado, ultimo valor conhecido)
    if "decoded" in df.columns:
        last = None
        for d in reversed(df["decoded"].tolist()):
            if isinstance(d, dict) and "reset_cnt_brownout" in d:
                last = d
                break
        if last:
            w(f"    contadores (ultimo): brownout={last.get('reset_cnt_brownout')} "
              f"wdt={last.get('reset_cnt_wdt')} poweron={last.get('reset_cnt_poweron')} "
              f"boot_lsb={last.get('boot_cnt_lsb')}")

    # --- Guardar saidas ---
    base = os.path.dirname(os.path.abspath(path))
    md_path = os.path.join(base, "resumo_testes.md")
    with open(md_path, "w", encoding="utf-8") as f:
        f.write("# Resumo dos testes de campo\n\n```\n" + "\n".join(R) + "\n```\n")
    csv_path = os.path.join(base, "testes_limpos.csv")
    cols = [c for c in ["ts", "f_cnt", "type", "fix_source", "gps_start", "wake_reason",
                        "lat", "lon", "sats", "ttff_s", "join_s", "battery_v",
                        "rssi_ul", "snr_ul", "n_gateways", "gateway", "sf",
                        "airtime_s", "had_crash"] if c in df.columns]
    df[cols].to_csv(csv_path, index=False)

    print("\n" + "-" * 64)
    print(f"Guardado: {md_path}")
    print(f"Guardado: {csv_path}")

    # --- Graficos (opcional) ---
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        ttff = df.loc[df.get("fix_source", "") == "fresh", "ttff_s"].dropna()
        if len(ttff):
            plt.figure()
            plt.hist(ttff, bins=20)
            plt.xlabel("TTFF (s)")
            plt.ylabel("nº de fixes")
            plt.title("Distribuicao de TTFF (fixes frescos)")
            p = os.path.join(base, "ttff_hist.png")
            plt.savefig(p, dpi=120, bbox_inches="tight")
            print(f"Guardado: {p}")

        if df["ts"].notna().any() and "rssi_ul" in df.columns:
            plt.figure()
            plt.plot(df["ts"], df["rssi_ul"], ".-")
            plt.xlabel("tempo")
            plt.ylabel("RSSI (dBm)")
            plt.title("RSSI uplink ao longo do tempo")
            plt.xticks(rotation=30)
            p = os.path.join(base, "rssi_tempo.png")
            plt.savefig(p, dpi=120, bbox_inches="tight")
            print(f"Guardado: {p}")
    except ImportError:
        print("(matplotlib nao instalado; graficos saltados. pip install matplotlib para os ter.)")


if __name__ == "__main__":
    main()
