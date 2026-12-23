"""Generate publication-ready figures and exact summary statistics for Stage 5."""

from __future__ import annotations

import json
from pathlib import Path

import matplotlib as mpl
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib import font_manager
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
from scipy import stats

ROOT = Path(__file__).resolve().parent.parent
RESULTS = ROOT / "results"
FIG_DIR = RESULTS / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)

# Okabe-Ito colorblind-safe palette
OKABE = {
    "black": "#111827",
    "orange": "#E69F00",
    "sky": "#56B4E9",
    "green": "#009E73",
    "yellow": "#F0E442",
    "blue": "#0072B2",
    "vermilion": "#D55E00",
    "purple": "#CC79A7",
    "gray": "#6B7280",
}


def setup_style() -> str:
    candidates = [
        "Microsoft YaHei",
        "SimHei",
        "Noto Sans CJK SC",
        "Source Han Sans SC",
        "PingFang SC",
        "WenQuanYi Zen Hei",
    ]
    available = {f.name for f in font_manager.fontManager.ttflist}
    chosen = next((name for name in candidates if name in available), "DejaVu Sans")

    mpl.rcParams.update(
        {
            "font.family": "sans-serif",
            "font.sans-serif": [chosen, "DejaVu Sans"],
            "axes.unicode_minus": False,
            "axes.facecolor": "white",
            "figure.facecolor": "white",
            "axes.edgecolor": "#374151",
            "axes.linewidth": 0.9,
            "axes.grid": True,
            "grid.color": "#E5E7EB",
            "grid.linewidth": 0.7,
            "grid.alpha": 0.9,
            "font.size": 9.5,
            "axes.titlesize": 10.5,
            "axes.titleweight": "bold",
            "axes.labelsize": 9.5,
            "legend.frameon": True,
            "legend.facecolor": "white",
            "legend.edgecolor": "#D1D5DB",
            "legend.fontsize": 8.0,
            "savefig.facecolor": "white",
            "savefig.transparent": False,
        }
    )
    return chosen


def save_fig(fig: plt.Figure, name: str) -> Path:
    out = FIG_DIR / f"{name}.png"
    fig.savefig(out, dpi=300, facecolor="white")
    plt.close(fig)
    return out


def plot_fig1_weight_order(summary: dict) -> None:
    df_a1 = pd.read_csv(RESULTS / "exp_a_weight_order.csv", comment="#")
    df_a2 = pd.read_csv(RESULTS / "exp_a_two_cluster_switch.csv", comment="#")

    alg_order = [
        ("BitmaskDP", "状压 DP (精确最优)"),
        ("SimulatedAnnealing", "模拟退火 (SA)"),
        ("MultiGreedy + 2-opt", "多贪心 + 2-opt"),
        ("NearestNeighbor + 2-opt", "最近邻 + 2-opt"),
        ("NearestNeighbor", "最近邻 (NN)"),
        ("HeaviestLast", "最重最后 (HL)"),
        ("HeaviestLast + 2-opt", "HL + 2-opt"),
    ]
    labels = [disp for _, disp in alg_order]

    fig, axes = plt.subplots(1, 2, figsize=(12.2, 5.0), layout="constrained")

    # Panel (a): Spearman rho for skewed distribution, W_base/sum_w = 0.1 vs 1.0
    ax = axes[0]
    sub_low = df_a1[(df_a1["dist"] == "skewed") & (np.isclose(df_a1["w_base_ratio"], 0.1))]
    sub_high = df_a1[(df_a1["dist"] == "skewed") & (np.isclose(df_a1["w_base_ratio"], 1.0))]
    rng = np.random.default_rng(42)

    y_pos = np.arange(len(alg_order))
    offset = 0.17
    for ratio_df, dy, color, marker, rlabel in [
        (sub_low, -offset, OKABE["vermilion"], "o", "低自重比 $W_{base}/\\Sigma w = 0.1$"),
        (sub_high, +offset, OKABE["blue"], "s", "高自重比 $W_{base}/\\Sigma w = 1.0$"),
    ]:
        means, sds = [], []
        for idx, (key, _) in enumerate(alg_order):
            vals = ratio_df[ratio_df["algorithm"] == key]["spearman_rho"].to_numpy()
            means.append(float(np.mean(vals)))
            sds.append(float(np.std(vals, ddof=1)))
            jitter = rng.uniform(-0.07, 0.07, size=len(vals))
            ax.scatter(
                vals,
                np.full_like(vals, y_pos[idx] + dy) + jitter,
                color=color,
                alpha=0.28,
                s=16,
                marker=marker,
                edgecolors="none",
            )
        ax.errorbar(
            means,
            y_pos + dy,
            xerr=sds,
            fmt=marker,
            color=color,
            markersize=6,
            capsize=3,
            linewidth=1.4,
            label=rlabel,
            zorder=5,
        )

    ax.axvline(0.0, color="#6B7280", linestyle="--", linewidth=0.9)
    ax.set_yticks(y_pos)
    ax.set_yticklabels(labels)
    ax.invert_yaxis()
    ax.set_xlim(-0.45, 1.08)
    ax.set_xlabel("重量–拾取顺序 Spearman 相关系数 $\\rho$（+1=最重最后）")
    ax.set_title("(a) 不同算法的重–序相关性（偏态分布，N=16，每组 n=15）")
    ax.legend(loc="lower left")

    # Panel (b): Two-cluster heavy-item timing switch curve
    ax2 = axes[1]
    styles = [
        (5.0, OKABE["vermilion"], "o", "-", "$W_{base}=5$ kg"),
        (20.0, OKABE["blue"], "s", "--", "$W_{base}=20$ kg"),
        (60.0, OKABE["green"], "^", "-.", "$W_{base}=60$ kg"),
    ]
    for wb, color, marker, ls, lbl in styles:
        s = df_a2[np.isclose(df_a2["w_base"], wb)].sort_values("w_heavy")
        ax2.plot(
            s["w_heavy"],
            s["heavy_pickup_pos"],
            color=color,
            marker=marker,
            linestyle=ls,
            linewidth=1.8,
            markersize=6,
            label=lbl,
        )

    ax2.set_xscale("log")
    ax2.set_yticks(range(1, 11))
    ax2.set_ylim(0.6, 10.6)
    ax2.set_xlabel("重物重量 $w_{heavy}$（kg，对数刻度；其余 9 个轻物均为 1 kg）")
    ax2.set_ylabel("精确最优解中重物的拾取序号（1=最先，10=最后）")
    ax2.set_title("(b) 双簇几何下的最优重物拾取时机切换（精确 DP，N=10）")
    ax2.legend(loc="lower right")

    save_fig(fig, "fig1_weight_order")

    # Summary stats
    dp_stats = {}
    for d in ["uniform", "skewed", "extreme"]:
        for r in [0.1, 1.0]:
            vals = df_a1[
                (df_a1["dist"] == d)
                & (np.isclose(df_a1["w_base_ratio"], r))
                & (df_a1["algorithm"] == "BitmaskDP")
            ]["spearman_rho"]
            dp_stats[f"{d}_r{r}"] = {
                "mean": round(float(vals.mean()), 4),
                "sd": round(float(vals.std(ddof=1)), 4),
                "median": round(float(vals.median()), 4),
                "min": round(float(vals.min()), 4),
                "max": round(float(vals.max()), 4),
            }
    hl_gap = df_a1[df_a1["algorithm"] == "HeaviestLast"]["gap_vs_opt_pct"]
    nn_gap = df_a1[df_a1["algorithm"] == "NearestNeighbor"]["gap_vs_opt_pct"]
    summary["exp_a1"] = {
        "dp_spearman_rho": dp_stats,
        "heaviest_last_mean_gap_pct": round(float(hl_gap.mean()), 2),
        "heaviest_last_max_gap_pct": round(float(hl_gap.max()), 2),
        "nn_mean_gap_pct": round(float(nn_gap.mean()), 2),
    }
    summary["exp_a2_records"] = df_a2.to_dict(orient="records")


def plot_fig2_priority_penalty(summary: dict) -> None:
    df = pd.read_csv(RESULTS / "exp_b_priority_penalty.csv", comment="#")
    df16 = df[df["n"] == 16].copy()
    df100 = df[df["n"] == 100].copy()

    fig, axes = plt.subplots(1, 3, figsize=(13.6, 4.4), layout="constrained")

    # Panel (a): N=16 exact DP penalty vs priority fraction (skewed, W_base/sum_w = 0.2)
    ax = axes[0]
    sub = df16[(df16["dist"] == "skewed") & (np.isclose(df16["w_base_ratio"], 0.2))]
    pstyles = [
        ("heavy_top", "最重 Top-k 优先", OKABE["vermilion"], "o", "-"),
        ("random", "随机 k 个优先", OKABE["blue"], "s", "--"),
        ("light_bottom", "最轻 Bottom-k 优先", OKABE["green"], "^", "-."),
    ]
    for ptype, lbl, color, marker, ls in pstyles:
        s = sub[sub["prio_type"] == ptype]
        grp = s.groupby("prio_fraction")["penalty_pct"].agg(["mean", "std"]).reset_index()
        x = grp["prio_fraction"] * 100.0
        ax.errorbar(
            x,
            grp["mean"],
            yerr=grp["std"],
            color=color,
            marker=marker,
            linestyle=ls,
            linewidth=1.8,
            markersize=6,
            capsize=3,
            label=lbl,
        )
    ax.set_xlabel("优先点占比（%）")
    ax.set_ylabel("相对无约束最优解额外能耗 $\\Delta E$（%）")
    ax.set_title("(a) 不同优先点类型代价（精确 DP，N=16，偏态，比值=0.2）")
    ax.set_ylim(bottom=0.0)
    ax.legend(loc="upper left")

    # Panel (b): Heavy Top-k (P=3, 18.75%) sensitivity to W_base / sum_w across 3 weight skews
    ax2 = axes[1]
    dstyles = [
        ("extreme", "极端偏态 (80%轻+20%极重)", OKABE["vermilion"], "o", "-"),
        ("skewed", "偏态 (80%轻+20%重)", OKABE["orange"], "s", "--"),
        ("uniform", "均匀分布 [1,10]", OKABE["blue"], "^", "-."),
    ]
    for dist_key, lbl, color, marker, ls in dstyles:
        s = df16[(df16["dist"] == dist_key) & (df16["prio_count"] == 3) & (df16["prio_type"] == "heavy_top")]
        grp = s.groupby("w_base_ratio")["penalty_pct"].agg(["mean", "std"]).reset_index()
        ax2.errorbar(
            grp["w_base_ratio"],
            grp["mean"],
            yerr=grp["std"],
            color=color,
            marker=marker,
            linestyle=ls,
            linewidth=1.8,
            markersize=6,
            capsize=3,
            label=lbl,
        )
    ax2.set_xscale("log")
    ax2.set_xlabel("自重比 $W_{base} / \\Sigma w$（对数刻度）")
    ax2.set_ylabel("额外能耗 $\\Delta E$（%，均值±标准差，n=10）")
    ax2.set_title("(b) 重物优先代价随自重比与偏度变化（N=16，P=3）")
    ax2.set_ylim(bottom=0.0)
    ax2.legend(loc="upper right")

    # Panel (c): N=100 SA confirmation (skewed, W_base/sum_w = 0.1)
    ax3 = axes[2]
    sub100 = df100[np.isclose(df100["w_base_ratio"], 0.1)]
    for ptype, lbl, color, marker, ls in pstyles:
        s = sub100[sub100["prio_type"] == ptype]
        grp = s.groupby("prio_fraction")["penalty_pct"].agg(["mean", "std"]).reset_index()
        x = grp["prio_fraction"] * 100.0
        ax3.errorbar(
            x,
            grp["mean"],
            yerr=grp["std"],
            color=color,
            marker=marker,
            linestyle=ls,
            linewidth=1.8,
            markersize=6,
            capsize=3,
            label=lbl,
        )
    ax3.set_xlabel("优先点占比（%）")
    ax3.set_ylabel("相对无约束 SA 解额外能耗 $\\Delta E$（%）")
    ax3.set_title("(c) 大规模验证（SA，N=100，偏态，比值=0.1，n=5）")
    ax3.set_ylim(bottom=0.0)
    ax3.legend(loc="upper left")

    save_fig(fig, "fig2_priority_penalty")

    # Summary stats including paired Wilcoxon (heavy_top vs light_bottom at N=16, P=3, skewed)
    b_summary = {}
    for dist_key in ["uniform", "skewed", "extreme"]:
        for r in [0.05, 0.2, 1.0]:
            sub_h = df16[(df16["dist"] == dist_key) & (np.isclose(df16["w_base_ratio"], r)) & (df16["prio_count"] == 3) & (df16["prio_type"] == "heavy_top")]
            sub_r = df16[(df16["dist"] == dist_key) & (np.isclose(df16["w_base_ratio"], r)) & (df16["prio_count"] == 3) & (df16["prio_type"] == "random")]
            sub_l = df16[(df16["dist"] == dist_key) & (np.isclose(df16["w_base_ratio"], r)) & (df16["prio_count"] == 3) & (df16["prio_type"] == "light_bottom")]
            b_summary[f"n16_{dist_key}_r{r}_k3"] = {
                "heavy_mean": round(float(sub_h["penalty_pct"].mean()), 2),
                "heavy_sd": round(float(sub_h["penalty_pct"].std(ddof=1)), 2),
                "heavy_max": round(float(sub_h["penalty_pct"].max()), 2),
                "random_mean": round(float(sub_r["penalty_pct"].mean()), 2),
                "light_mean": round(float(sub_l["penalty_pct"].mean()), 2),
            }
    # Paired test heavy_top vs light_bottom across skewed r=0.2 k=3
    h_vals = df16[(df16["dist"] == "skewed") & (np.isclose(df16["w_base_ratio"], 0.2)) & (df16["prio_count"] == 3) & (df16["prio_type"] == "heavy_top")].sort_values("seed")["penalty_pct"].to_numpy()
    l_vals = df16[(df16["dist"] == "skewed") & (np.isclose(df16["w_base_ratio"], 0.2)) & (df16["prio_count"] == 3) & (df16["prio_type"] == "light_bottom")].sort_values("seed")["penalty_pct"].to_numpy()
    w_stat, p_val = stats.wilcoxon(h_vals, l_vals, alternative="greater")
    b_summary["wilcoxon_n16_skewed_r0.2_k3_heavy_gt_light"] = {
        "statistic": float(w_stat),
        "p_value": float(p_val),
    }
    # N=100 skewed r=0.1 k=20
    for k in [10, 20, 30, 50]:
        sh = df100[(np.isclose(df100["w_base_ratio"], 0.1)) & (df100["prio_count"] == k) & (df100["prio_type"] == "heavy_top")]
        sl = df100[(np.isclose(df100["w_base_ratio"], 0.1)) & (df100["prio_count"] == k) & (df100["prio_type"] == "light_bottom")]
        sr = df100[(np.isclose(df100["w_base_ratio"], 0.1)) & (df100["prio_count"] == k) & (df100["prio_type"] == "random")]
        b_summary[f"n100_skewed_r0.1_k{k}"] = {
            "heavy_mean": round(float(sh["penalty_pct"].mean()), 2),
            "heavy_sd": round(float(sh["penalty_pct"].std(ddof=1)), 2),
            "random_mean": round(float(sr["penalty_pct"].mean()), 2),
            "light_mean": round(float(sl["penalty_pct"].mean()), 2),
        }
    summary["exp_b"] = b_summary


def plot_fig3_scaling(summary: dict) -> None:
    df = pd.read_csv(RESULTS / "exp_c_scaling.csv", comment="#")
    fig, axes = plt.subplots(1, 3, figsize=(13.8, 4.5), layout="constrained")

    # Panel (a): Log-log runtime vs N
    ax = axes[0]
    time_series = [
        ("BruteForce", "穷举", OKABE["purple"], "v", ":"),
        ("Backtracking", "回溯剪枝 (冷)", OKABE["gray"], "d", ":"),
        ("Backtracking (warm)", "回溯剪枝 (热)", OKABE["black"], "P", "--"),
        ("BitmaskDP", "状压 DP", OKABE["green"], "o", "-"),
        ("MultiGreedy + 2-opt", "多贪心 + 2-opt", OKABE["sky"], "s", "-"),
        ("SimulatedAnnealing", "模拟退火 (SA)", OKABE["orange"], "^", "--"),
        ("MemeticGA", "混合遗传 (MemeticGA)", OKABE["vermilion"], "D", "-."),
    ]
    for key, lbl, color, marker, ls in time_series:
        s = df[df["algorithm"] == key]
        if s.empty:
            continue
        grp = s.groupby("n")["elapsed_ms"].mean().reset_index()
        ax.plot(grp["n"], grp["elapsed_ms"], color=color, marker=marker, linestyle=ls, linewidth=1.6, markersize=5, label=lbl)
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlabel("点数 $N$（对数刻度）")
    ax.set_ylabel("平均耗时（ms，对数刻度）")
    ax.set_title("(a) 算法运行时间随规模变化")
    ax.legend(loc="upper left", fontsize=7.2)

    # Panel (b): Optimality gap vs exact optimum (N=6..20)
    ax2 = axes[1]
    small = df[df["ref_is_exact"] == 1]
    gap_series_small = [
        ("NearestNeighbor + 2-opt", "最近邻 + 2-opt", OKABE["sky"], "s", "--"),
        ("HeaviestLast + 2-opt", "HL + 2-opt", OKABE["purple"], "v", ":"),
        ("CheapestInsertion + 2-opt", "最小插入 + 2-opt", OKABE["gray"], "P", "-."),
        ("MultiGreedy + 2-opt", "多贪心 + 2-opt", OKABE["blue"], "o", "-"),
        ("SimulatedAnnealing", "SA", OKABE["orange"], "^", "--"),
        ("MemeticGA", "MemeticGA", OKABE["vermilion"], "D", "-"),
    ]
    for key, lbl, color, marker, ls in gap_series_small:
        s = small[small["algorithm"] == key]
        grp = s.groupby("n")["gap_pct"].mean().reset_index()
        ax2.plot(grp["n"], grp["gap_pct"], color=color, marker=marker, linestyle=ls, linewidth=1.6, markersize=5, label=lbl)
    ax2.set_xlabel("点数 $N$（精确解基准：BitmaskDP）")
    ax2.set_ylabel("相对精确最优解平均误差（%）")
    ax2.set_title("(b) 中小规模（N=6~20）相对精确解误差")
    ax2.set_ylim(bottom=-0.2)
    ax2.legend(loc="upper left", fontsize=7.2)

    # Panel (c): Large-scale gap vs best known (N=50..500)
    ax3 = axes[2]
    large = df[df["ref_is_exact"] == 0]
    gap_series_large = [
        ("WeightedNearest + 2-opt", "载重贪心 + 2-opt", OKABE["purple"], "v", ":"),
        ("CheapestInsertion + 2-opt", "最小插入 + 2-opt", OKABE["gray"], "P", "-."),
        ("NearestNeighbor + 2-opt", "最近邻 + 2-opt", OKABE["sky"], "s", "--"),
        ("MultiGreedy + 2-opt", "多贪心 + 2-opt", OKABE["blue"], "o", "-"),
        ("SimulatedAnnealing", "SA", OKABE["orange"], "^", "--"),
        ("MemeticGA", "MemeticGA", OKABE["vermilion"], "D", "-"),
    ]
    for key, lbl, color, marker, ls in gap_series_large:
        s = large[large["algorithm"] == key]
        grp = s.groupby("n")["gap_pct"].mean().reset_index()
        ax3.plot(grp["n"], grp["gap_pct"], color=color, marker=marker, linestyle=ls, linewidth=1.7, markersize=5, label=lbl)
    ax3.set_xlabel("点数 $N$（基准：本组实验已知最优解，非精确最优）")
    ax3.set_ylabel("相对已知最优解平均间隙（%）")
    ax3.set_title("(c) 大规模（N=50~500）启发式 vs 元启发式")
    ax3.set_ylim(bottom=-0.2)
    ax3.legend(loc="upper left", fontsize=7.2)

    save_fig(fig, "fig3_exact_and_scaling")

    # Key summary points
    c_summary = {}
    for n_val in [10, 20, 200, 500]:
        sub_n = df[df["n"] == n_val]
        c_summary[f"N{n_val}"] = {}
        for alg in sub_n["algorithm"].unique():
            sa = sub_n[sub_n["algorithm"] == alg]
            c_summary[f"N{n_val}"][alg] = {
                "mean_gap_pct": round(float(sa["gap_pct"].mean()), 3),
                "mean_ms": round(float(sa["elapsed_ms"].mean()), 3),
            }
    summary["exp_c1"] = c_summary


def plot_fig4_convergence(summary: dict) -> None:
    df = pd.read_csv(RESULTS / "exp_c_convergence.csv", comment="#")
    fig, axes = plt.subplots(1, 2, figsize=(12.2, 4.6), layout="constrained")

    alg_styles = [
        ("GeneticAlgorithm", "普通 GA（无局部搜索）", OKABE["gray"], ":"),
        ("SimulatedAnnealing", "模拟退火 (SA)", OKABE["orange"], "--"),
        ("MemeticGA", "混合遗传 (MemeticGA)", OKABE["vermilion"], "-"),
    ]
    conv_summary = {}
    for ax, n_val in zip(axes, [200, 500]):
        sub = df[df["n"] == n_val]
        baseline = float(sub["baseline_multi_greedy_2opt"].iloc[0])
        ax.axhline(baseline, color=OKABE["blue"], linestyle="-.", linewidth=1.4, label=f"多贪心+2-opt 基线 ({baseline:,.0f})")

        conv_summary[f"N{n_val}"] = {"multi_greedy_2opt": round(baseline, 2)}
        for key, lbl, color, ls in alg_styles:
            s = sub[sub["algorithm"] == key].copy()
            if s.empty:
                continue
            # Avoid exact 0 on log time axis
            t = np.maximum(s["elapsed_ms"].to_numpy(), 0.5)
            y = s["best_energy"].to_numpy()
            ax.plot(t, y, color=color, linestyle=ls, linewidth=2.0, label=f"{lbl} (终值 {y[-1]:,.0f})")
            ax.scatter([t[-1]], [y[-1]], color=color, s=26, zorder=5)
            conv_summary[f"N{n_val}"][key] = {
                "start_energy": round(float(y[0]), 2),
                "final_energy": round(float(y[-1]), 2),
                "final_ms": round(float(s["elapsed_ms"].iloc[-1]), 2),
                "improve_vs_mg2_pct": round(float((baseline - y[-1]) / baseline * 100.0), 3),
            }

        ax.set_xscale("log")
        ax.xaxis.set_minor_formatter(mpl.ticker.NullFormatter())
        if n_val == 200:
            ticks = [20, 50, 100, 200, 500]
            y_lo, y_hi = y[-1] - 0.002 * baseline, baseline + 0.004 * baseline
            ax.set_ylim(y_lo, y_hi)
            ax.legend(loc="lower left")
        else:
            ticks = [200, 300, 500, 800, 1000]
            y_lo, y_hi = y[-1] - 0.004 * baseline, baseline + 0.008 * baseline
            ax.set_ylim(y_lo, y_hi)
            ax.legend(loc="lower left")
        ax.set_xticks(ticks)
        ax.set_xticklabels([str(t) for t in ticks])
        ax.set_xlabel("累计运行时间（ms，对数刻度，seed=42）")
        ax.set_ylabel("当前最优总能耗（kg·m）")
        ax.set_title(f"N={n_val} 收敛对比（含 MemeticGA 末尾抛光）")

    save_fig(fig, "fig4_convergence")
    summary["exp_c2"] = conv_summary


def plot_fig5_two_cluster_geometry() -> None:
    demo_path = ROOT / "data" / "priority_cases" / "heavy_mid_cluster_demo.csv"
    df_pts = pd.read_csv(demo_path, comment="#")
    df_sw = pd.read_csv(RESULTS / "exp_a_two_cluster_switch.csv", comment="#")
    row = df_sw[np.isclose(df_sw["w_base"], 20.0) & np.isclose(df_sw["w_heavy"], 10.0)].iloc[0]

    # Parse exact unconstrained route from CSV
    opt_ids = [int(x) for x in str(row["opt_route_ids"]).split(">")]
    pts_map = {int(r["id"]): (float(r["x"]), float(r["y"]), float(r["weight"])) for _, r in df_pts.iterrows()}
    w_base = 20.0

    # Solve exact DP for forced-first (5 first) and forced-last (5 last) so plots match exact titles.
    def exact_dp_subset(node_ids: list[int], start_xy: tuple[float, float], start_w: float, end_xy: tuple[float, float] | None) -> tuple[float, list[int]]:
        k = len(node_ids)
        full = (1 << k) - 1
        dp = [[float("inf")] * k for _ in range(1 << k)]
        par = [[-1] * k for _ in range(1 << k)]
        sum_w = [start_w] * (1 << k)
        for m in range(1, 1 << k):
            lsb = m & -m
            b = lsb.bit_length() - 1
            sum_w[m] = sum_w[m ^ lsb] + pts_map[node_ids[b]][2]
        for i in range(k):
            xi, yi, _ = pts_map[node_ids[i]]
            dp[1 << i][i] = float(np.hypot(xi - start_xy[0], yi - start_xy[1])) * start_w
        for m in range(1, full):
            cw = sum_w[m]
            for i in range(k):
                cur = dp[m][i]
                if not np.isfinite(cur):
                    continue
                xi, yi, _ = pts_map[node_ids[i]]
                for j in range(k):
                    if m & (1 << j):
                        continue
                    xj, yj, _ = pts_map[node_ids[j]]
                    cand = cur + float(np.hypot(xj - xi, yj - yi)) * cw
                    nm = m | (1 << j)
                    if cand < dp[nm][j]:
                        dp[nm][j] = cand
                        par[nm][j] = i
        best_cost, best_last = float("inf"), 0
        for i in range(k):
            extra = 0.0
            if end_xy is not None:
                xi, yi, _ = pts_map[node_ids[i]]
                extra = float(np.hypot(end_xy[0] - xi, end_xy[1] - yi)) * sum_w[full]
            if dp[full][i] + extra < best_cost:
                best_cost = dp[full][i] + extra
                best_last = i
        path = []
        m, cur = full, best_last
        while cur != -1:
            path.append(node_ids[cur])
            prv = par[m][cur]
            m ^= (1 << cur)
            cur = prv
        path.reverse()
        return best_cost, path

    light_ids = [i for i in opt_ids if i != 5]
    hx, hy, hw = pts_map[5]
    _, first_tail = exact_dp_subset(light_ids, (hx, hy), w_base + hw, (0.0, 0.0))
    route_first = [5] + first_tail
    _, last_head = exact_dp_subset(light_ids, (0.0, 0.0), w_base, (hx, hy))
    route_last = last_head + [5]

    def calc_route_energy(rids: list[int]) -> float:
        cx, cy = 0.0, 0.0
        cw = w_base
        tot = 0.0
        for rid in rids:
            nx, ny, nw = pts_map[rid]
            tot += float(np.hypot(nx - cx, ny - cy)) * cw
            cw += nw
            cx, cy = nx, ny
        tot += float(np.hypot(cx, cy)) * cw
        return tot

    fig, axes = plt.subplots(1, 3, figsize=(13.4, 4.1), layout="constrained")
    total_w = sum(v[2] for v in pts_map.values())
    norm = mpl.colors.Normalize(vmin=w_base, vmax=w_base + total_w)
    cmap = mpl.colormaps["viridis"]

    configs = [
        (opt_ids, f"(a) 无约束精确最优\n能耗 = {row['opt_energy']:.1f}（重物第 {int(row['heavy_pickup_pos'])} 位）"),
        (route_first, f"(b) 强制重物最先（精确 DP）\n能耗 = {calc_route_energy(route_first):.1f}（+{(calc_route_energy(route_first)/row['opt_energy']-1)*100:.1f}%）"),
        (route_last, f"(c) 强制重物最后（精确 DP）\n能耗 = {calc_route_energy(route_last):.1f}（+{(calc_route_energy(route_last)/row['opt_energy']-1)*100:.2f}%）"),
    ]

    for ax, (rids, title) in zip(axes, configs):
        cx, cy = 0.0, 0.0
        cw = w_base
        segs, cols = [], []
        for rid in rids:
            nx, ny, nw = pts_map[rid]
            segs.append([(cx, cy), (nx, ny)])
            cols.append(cmap(norm(cw)))
            cw += nw
            cx, cy = nx, ny
        segs.append([(cx, cy), (0.0, 0.0)])
        cols.append(cmap(norm(cw)))

        lc = LineCollection(segs, colors=cols, linewidths=2.2, zorder=2)
        ax.add_collection(lc)

        # Plot points
        ax.scatter([0.0], [0.0], marker="D", s=85, color=OKABE["green"], edgecolor="black", linewidth=0.9, zorder=5)
        for rid, (x, y, w) in pts_map.items():
            if rid == 5:
                ax.scatter([x], [y], s=140, color=OKABE["vermilion"], edgecolor="black", linewidth=1.2, zorder=6)
                ax.annotate(
                    "重物#5\n(10kg)",
                    (x, y),
                    xytext=(12, 0),
                    textcoords="offset points",
                    ha="left",
                    va="center",
                    fontsize=7.3,
                    color=OKABE["vermilion"],
                    fontweight="bold",
                    bbox={"boxstyle": "round,pad=0.18", "facecolor": "white", "edgecolor": "#E5E7EB", "alpha": 0.92},
                )
            else:
                ax.scatter([x], [y], s=42, color=OKABE["sky"], edgecolor="#1F2937", linewidth=0.7, zorder=4)

        ax.set_xlim(-15.5, 16.9)
        ax.set_ylim(-3.4, 3.4)
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.set_title(title)

    sm = mpl.cm.ScalarMappable(norm=norm, cmap=cmap)
    fig.colorbar(sm, ax=axes, orientation="horizontal", fraction=0.06, pad=0.08, aspect=45, label="机器人实时总载重 (kg)")
    save_fig(fig, "fig5_two_cluster_geometry")


def main() -> None:
    font_used = setup_style()
    summary: dict = {"font_used": font_used}
    plot_fig1_weight_order(summary)
    plot_fig2_priority_penalty(summary)
    plot_fig3_scaling(summary)
    plot_fig4_convergence(summary)
    plot_fig5_two_cluster_geometry()

    out_json = RESULTS / "experiment_summary.json"
    out_json.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"Generated 5 figures in {FIG_DIR} using font '{font_used}'.")
    print(f"Saved numeric summary to {out_json}.")


if __name__ == "__main__":
    main()
