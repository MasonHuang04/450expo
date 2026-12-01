"""Distance-resolved error comparison using the existing paired 20 dB trials.

Figure question: how do Hann and Kaiser windows compare within each estimator?
Three vertically stacked panels show FFT bin, log interpolation, and local CZT.
Each panel has an appropriate error scale and the same true-distance axis.
Lines are means from all 100 noise trials at each distance. Blue Hann dashes
sit above a slightly wider light-teal Kaiser solid line so coincident
curves remain identifiable. No uncertainty shading is drawn.
"""
from pathlib import Path
import sys
import json
import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt

sys.path.insert(0, 'C:/Users/admin/.codex/skills/nature-figure/scripts')
from audit_panel_alignment import require_matplotlib_panel_alignment

OUT = Path(__file__).resolve().parent / 'output'
data = np.load(OUT/'comparison_arrays.npz')
distance = data['noisy_distances'] / 1000.
errors = data['noisy_errors_mm']
assert errors.shape == (141, 100, 6)
assert np.all(np.diff(distance) > 0) and np.isfinite(errors).all()
mean = np.mean(errors, axis=1)
std = np.std(errors, axis=1, ddof=1)

mpl.rcParams.update({
    'font.family':'sans-serif', 'font.sans-serif':['Arial','DejaVu Sans'],
    'font.size':8, 'axes.labelsize':9, 'xtick.labelsize':8, 'ytick.labelsize':8,
    'legend.fontsize':8, 'pdf.fonttype':42, 'svg.fonttype':'none',
    'axes.spines.top':False, 'axes.spines.right':False, 'axes.linewidth':.7,
    'legend.frameon':False,
})
labels = ['Hann + FFT bin', 'Hann + FFT log', 'Hann + local CZT',
          'Kaiser4 + FFT bin', 'Kaiser4 + FFT log', 'Kaiser4 + local CZT']
colors = ['#3E73AF', '#83B7A9']
styles = [(0, (4, 2.4)), '-']
line_widths = [1.2, 1.65]
line_layers = [3, 2]
window_labels = ['Hann', 'Kaiser (β = 4)']
panel_titles = ['a  FFT bin peak', 'b  FFT with three-point log interpolation',
                'c  Local CZT (33-point zoom)']
method_pairs = [[0,3], [1,4], [2,5]]
fig, axes = plt.subplots(3, 1, figsize=(183/25.4, 205/25.4), sharex=True)
fig.subplots_adjust(left=.12, right=.98, bottom=.07, top=.845, hspace=.32)
for ax, methods, title in zip(axes, method_pairs, panel_titles):
    ax.axhline(0, color='#B0B0B0', linewidth=.65, zorder=0)
    for window_index, j in enumerate(methods):
        ax.plot(distance, mean[:,j], color=colors[window_index], linestyle=styles[window_index],
                linewidth=line_widths[window_index], zorder=line_layers[window_index],
                dash_capstyle='butt', label=window_labels[window_index])
    ax.set_xlim(.1, 1.5)
    ax.set_xticks(np.arange(.1,1.51,.1))
    ax.set_ylabel('Range error (mm)')
    ax.grid(axis='y', color='#E6E6E6', linewidth=.5, zorder=-1)
    ax.set_axisbelow(True)
    ax.set_title(title, loc='left', fontsize=9, fontweight='bold', pad=6)
    bound = np.max(np.abs(mean[:,methods])+std[:,methods])
    if methods[0] == 0:
        limit = 5*np.ceil(bound/5)
        ax.set_ylim(-limit, limit)
        ax.set_yticks(np.linspace(-limit, limit, 5))
    else:
        limit = .2*np.ceil(bound/.2)
        ax.set_ylim(-limit, limit)
        ax.set_yticks(np.linspace(-limit, limit, 5))

axes[2].set_xlabel('True target distance (m)')
fig.text(.12,.978,'Window comparison for three range estimators',fontsize=11,fontweight='bold',va='top')
fig.text(.12,.948,'20 dB RX AWGN; mean error over 100 trials per distance',fontsize=8.5,va='top')
handles, legend_labels = axes[0].get_legend_handles_labels()
fig.legend(handles, legend_labels,
           loc='upper center', bbox_to_anchor=(.55,.918), ncol=2,
           handlelength=3.0, columnspacing=3.0)
fig.canvas.draw()
require_matplotlib_panel_alignment(fig, json_out=OUT/'error_vs_distance.alignment.json',
    tolerance_pt=1.5, gutter_tolerance_pt=1.5, strict=True)
fig.savefig(OUT/'error_vs_distance.pdf', facecolor='white')
fig.savefig(OUT/'error_vs_distance.svg', facecolor='white')
fig.savefig(OUT/'error_vs_distance.png', dpi=600, facecolor='white')
plt.close(fig)

qa = {
    'source':'comparison_arrays.npz', 'observations_used':int(errors.shape[0]*errors.shape[1]),
    'observations_excluded':0, 'x':'True target distance, m',
    'y':'Estimated distance minus true distance, mm',
    'line':'Mean of 100 independent noise trials at each distance',
    'band':'None, as requested; per-distance standard deviations remain in the source CSV',
    'style':{'Hann':'Blue #3E73AF, dashed, 1.2 pt, foreground',
             'Kaiser beta=4':'Light teal #83B7A9, solid, 1.65 pt, background'},
    'panel_a':'FFT bin peak: Hann versus Kaiser beta=4',
    'panel_b':'FFT three-point log interpolation: Hann versus Kaiser beta=4',
    'panel_c':'33-point local CZT: Hann versus Kaiser beta=4',
    'axes':'Same true-distance axis; independent error limits per estimator',
    'y_limits_mm':[list(ax.get_ylim()) for ax in axes],
    'method_mapping':dict(zip(list('ABCDEF'), labels)),
    'note':'All boundary/invalid-flag observations remain in the statistics.'
}
(OUT/'error_vs_distance.figure_notes.json').write_text(json.dumps(qa,indent=2),encoding='utf-8')
print(OUT/'error_vs_distance.png')
