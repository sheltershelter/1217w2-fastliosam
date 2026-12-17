from pathlib import Path
import json, os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

OUT = Path('/home/shelter/ros2_ws/docs/continuous_terrain_replay/20261210_fastlio_sam')
BASE = OUT.parent
FONT_DIR = Path('/home/shelter/.agy-lab-cli/gemini/agy-lab-cli/brain/4dd60e1b-490e-462b-9d52-d6c2e0866fbe/scratch/ppt_build')
os.environ['MPLCONFIGDIR'] = str(FONT_DIR / 'mpl')

for weight in ('Regular', 'Bold'):
    f = FONT_DIR / f'NotoSansSC-{weight}.otf'
    if f.is_file():
        font_manager.fontManager.addfont(str(f))

plt.rcParams.update({
    'font.sans-serif': ['Noto Sans CJK SC', 'DejaVu Sans'],
    'axes.unicode_minus': False,
    'text.color': '#18334D',
    'axes.labelcolor': '#18334D',
    'xtick.color': '#475569',
    'ytick.color': '#475569',
})

def load_pcd(p: Path) -> np.ndarray:
    with open(p, 'rb') as f:
        hdr = []
        while True:
            line = f.readline().decode('ascii', errors='ignore').strip()
            hdr.append(line)
            if line.startswith('DATA'):
                break
        data = f.read()
    meta = dict(l.split(None, 1) for l in hdr if ' ' in l and not l.startswith('#'))
    n = int(meta['POINTS'])
    fields = meta['FIELDS'].split()
    sizes = [int(x) for x in meta['SIZE'].split()]
    types = meta['TYPE'].split()
    dm = {('F', 4): '<f4', ('F', 8): '<f8', ('U', 1): 'u1', ('U', 2): '<u2', ('U', 4): '<u4', ('I', 4): '<i4'}
    dt = np.dtype([(fn, dm[(tp, sz)]) for fn, tp, sz in zip(fields, types, sizes)])
    arr = np.frombuffer(data[:n * dt.itemsize], dtype=dt)
    return np.column_stack([arr['x'], arr['y'], arr['z']])

METHODS = [
    ('LeGO-LOAM', lambda r: BASE / f'20261210_w2_pose_ab/{r}_lego_w2_static.pcd', '#285789'),
    ('FAST-LIO2', lambda r: BASE / f'20261210_w2_pose_ab/{r}_fastlio2_w2_static.pcd', '#cb623c'),
    ('FAST-LIO-SAM', lambda r: OUT / f'{r}_fastlio_sam_w2_static.pcd', '#3f7d4c'),
]
RUNS = ['1059', '1110', '1118']

# ------------------------------------------------------------------
# Figure 1: 3x3 3D PCD point cloud comparison (1059 / 1110 / 1118)
# ------------------------------------------------------------------
def plot_3d_pcds():
    fig = plt.figure(figsize=(15.0, 12.2), facecolor='white')
    fig.suptitle('三种建图方法生成的三维 PCD 点云地图宏观对比（统一视角与高程色阶）', fontsize=16, fontweight='bold', color='#0058B8', y=0.985)
    fig.text(0.5, 0.955, '注：从全局三维宏观来看，三种方法建出的道路与建筑轮廓十分接近；差异主要体现在同地面往返高程重合度与体素重影点数上',
             ha='center', fontsize=10.5, color='#50687E')

    rng = np.random.default_rng(42)
    zmin, zmax = -0.8, 3.8
    last_sc = None

    for i, run in enumerate(RUNS):
        clouds = []
        for name, fn, _ in METHODS:
            xyz = load_pcd(fn(run))
            clouds.append((name, xyz))
        # Unified crop box focused on the main L-shaped corridor & surroundings
        all_xyz = np.vstack([c[1] for c in clouds])
        xlo, xhi = np.percentile(all_xyz[:, 0], [1, 99])
        ylo, yhi = np.percentile(all_xyz[:, 1], [1, 99])

        for j, (name, xyz) in enumerate(clouds):
            ax = fig.add_subplot(3, 3, i * 3 + j + 1, projection='3d')
            ax.set_facecolor('white')
            # Crop extreme far outliers for cleaner 3D framing, subsample evenly for crisp rendering
            m = (xyz[:, 0] >= xlo - 2) & (xyz[:, 0] <= xhi + 2) & (xyz[:, 1] >= ylo - 2) & (xyz[:, 1] <= yhi + 2) & (xyz[:, 2] >= -1.5) & (xyz[:, 2] <= 6.5)
            sub = xyz[m]
            if len(sub) > 45000:
                idx = rng.choice(len(sub), 45000, replace=False)
                sub = sub[idx]
            # Sort by Z so higher structures render cleanly over ground
            order = np.argsort(sub[:, 2])
            sub = sub[order]
            sc = ax.scatter(sub[:, 0], sub[:, 1], sub[:, 2], c=np.clip(sub[:, 2], zmin, zmax),
                            cmap='turbo', vmin=zmin, vmax=zmax, s=0.45, alpha=0.85, linewidths=0, depthshade=False)
            last_sc = sc
            ax.view_init(elev=36, azim=-54)
            ax.set_xlim(xlo - 2, xhi + 2)
            ax.set_ylim(ylo - 2, yhi + 2)
            ax.set_zlim(-1.5, 6.5)
            ax.set_box_aspect((1.2, 1.2, 0.36))
            ax.xaxis.pane.set_facecolor((0.97, 0.98, 1.0, 1.0))
            ax.yaxis.pane.set_facecolor((0.97, 0.98, 1.0, 1.0))
            ax.zaxis.pane.set_facecolor((0.94, 0.96, 0.99, 1.0))
            ax.tick_params(labelsize=7.5, pad=0)
            ax.set_xlabel('X (m)', fontsize=8, labelpad=1)
            ax.set_ylabel('Y (m)', fontsize=8, labelpad=1)
            ax.set_zlabel('Z (m)', fontsize=8, labelpad=1)
            ax.set_title(f'{run} · {name}（{len(xyz):,} 点）', fontsize=10.5, fontweight='bold', color='#18334D', pad=2)

    fig.subplots_adjust(left=0.02, right=0.91, top=0.92, bottom=0.03, wspace=0.06, hspace=0.14)
    cax = fig.add_axes([0.93, 0.16, 0.016, 0.68])
    cb = fig.colorbar(last_sc, cax=cax)
    cb.set_label('点云高程 Z (m)', fontsize=10.5, fontweight='bold')
    cb.ax.tick_params(labelsize=9)
    out_p = OUT / 'pcd_3methods_3d_comparison.png'
    fig.savefig(out_p, dpi=180)
    plt.close(fig)
    print('Saved', out_p, out_p.stat().st_size)

# ------------------------------------------------------------------
# Figure 2: Clean 3-Method Bar Chart Only (1059 / 1110 / 1118 P95)
# ------------------------------------------------------------------
def plot_clean_closure_and_slice():
    report = json.loads((OUT / 'z_closure_report.json').read_text())
    by_run = {r['run']: r for r in report['runs']}

    fig, axes = plt.subplots(1, 3, figsize=(14.2, 4.6), facecolor='white')
    fig.suptitle('三种建图方法往返地面高程层间距 P95 对比（1059 / 1110 / 1118）',
                 fontsize=15, fontweight='bold', color='#0058B8', y=0.965)

    slots = np.arange(2)
    bar_w = 0.24
    handles, labels = None, None
    for i, run in enumerate(RUNS):
        ax = axes[i]
        res = by_run[run]['results']
        ymax = 0.0
        for k, (name, _, col) in enumerate(METHODS):
            ys = [res[r + '_actual_map_0.00']['metrics'][name]['abs_p95_cm'] for r in ('start_4m', 'repeat_corridor')]
            ymax = max(ymax, max(ys))
            bars = ax.bar(slots + (k - 1) * bar_w, ys, bar_w, color=col, label=name)
            ax.bar_label(bars, fmt='%.1f', fontsize=9.2, fontweight='bold', padding=2.5)
        if i == 0:
            handles, labels = ax.get_legend_handles_labels()
        ax.set_xticks(slots)
        ax.set_xticklabels(['起点周边 (4 m)', '全段重复走廊'], fontsize=10.2, fontweight='bold')
        if i == 0:
            ax.set_ylabel('往返绝对层间距 P95 (cm)', fontsize=10.2, fontweight='bold')
        ax.set_ylim(0, ymax * 1.24)
        ax.set_title(f'场景 {run}', fontsize=12.0, fontweight='bold', color='#18334D', pad=8)
        ax.grid(axis='y', color='#E2E8F0', lw=0.8)
        ax.spines['top'].set_visible(False)
        ax.spines['right'].set_visible(False)

    fig.legend(handles, labels, loc='upper center', bbox_to_anchor=(0.5, 0.895),
               ncol=3, frameon=False, fontsize=10.5)
    fig.subplots_adjust(left=0.06, right=0.98, top=0.77, bottom=0.13, wspace=0.20)
    out_p = OUT / 'z_closure_3methods_clean.png'
    fig.savefig(out_p, dpi=220)
    plt.close(fig)
    print('Saved', out_p, out_p.stat().st_size)

def plot_3d_pcds_per_run():
    rng = np.random.default_rng(42)
    zmin, zmax = -0.8, 3.8

    for run in RUNS:
        clouds = [(name, load_pcd(fn(run)), col) for name, fn, col in METHODS]
        all_xyz = np.vstack([c[1] for c in clouds])
        xlo, xhi = np.percentile(all_xyz[:, 0], [1.5, 98.5])
        ylo, yhi = np.percentile(all_xyz[:, 1], [1.5, 98.5])

        fig = plt.figure(figsize=(18.0, 6.2), facecolor='white')
        fig.suptitle(f'场景 {run} · 三种建图方法三维 PCD 点云对比（统一视角与高程色阶）',
                     fontsize=16, fontweight='bold', color='#0058B8', y=0.965)
        last_sc = None

        for j, (name, xyz, col) in enumerate(clouds):
            ax = fig.add_subplot(1, 3, j + 1, projection='3d')
            ax.set_facecolor('white')
            m = ((xyz[:, 0] >= xlo - 1.5) & (xyz[:, 0] <= xhi + 1.5) &
                 (xyz[:, 1] >= ylo - 1.5) & (xyz[:, 1] <= yhi + 1.5) &
                 (xyz[:, 2] >= -1.5) & (xyz[:, 2] <= 6.2))
            sub = xyz[m]
            if len(sub) > 90000:
                sub = sub[rng.choice(len(sub), 90000, replace=False)]
            sub = sub[np.argsort(sub[:, 2])]
            sc = ax.scatter(sub[:, 0], sub[:, 1], sub[:, 2], c=np.clip(sub[:, 2], zmin, zmax),
                            cmap='turbo', vmin=zmin, vmax=zmax, s=0.95, alpha=0.88, linewidths=0, depthshade=False)
            last_sc = sc
            ax.view_init(elev=35, azim=-54)
            ax.set_xlim(xlo - 1.5, xhi + 1.5)
            ax.set_ylim(ylo - 1.5, yhi + 1.5)
            ax.set_zlim(-1.5, 6.2)
            ax.set_zticks([0, 3, 6])
            ax.set_box_aspect((1.25, 1.25, 0.36))
            ax.xaxis.pane.set_facecolor((0.97, 0.98, 1.0, 1.0))
            ax.yaxis.pane.set_facecolor((0.97, 0.98, 1.0, 1.0))
            ax.zaxis.pane.set_facecolor((0.94, 0.96, 0.99, 1.0))
            ax.tick_params(labelsize=9, pad=2)
            ax.set_xlabel('X (m)', fontsize=10, fontweight='bold', labelpad=5)
            ax.set_ylabel('Y (m)', fontsize=10, fontweight='bold', labelpad=5)
            ax.set_zlabel('Z (m)', fontsize=10, fontweight='bold', labelpad=4)
            ax.set_title(f'{name}（{len(xyz):,} 点）', fontsize=13, fontweight='bold', color=col, pad=2)

        fig.subplots_adjust(left=0.01, right=0.885, top=0.83, bottom=0.04, wspace=0.14)
        cax = fig.add_axes([0.928, 0.14, 0.015, 0.68])
        cb = fig.colorbar(last_sc, cax=cax)
        cb.set_label('点云高程 Z (m)', fontsize=11, fontweight='bold')
        cb.ax.tick_params(labelsize=9.5)
        out_p = OUT / f'pcd_3methods_3d_{run}.png'
        fig.savefig(out_p, dpi=220)
        plt.close(fig)
        print('Saved', out_p, out_p.stat().st_size)

if __name__ == '__main__':
    plot_3d_pcds()
    plot_3d_pcds_per_run()
    plot_clean_closure_and_slice()
