"""Plot every 20 dB simulation observation without exclusions.

Figure contract: quantify how spectral peak refinement changes range errors in
one paired simulation ensemble. One empirical CDF panel, not a confidence band.
Report-sized 183 mm wide figure; editable PDF/SVG and a 600 dpi PNG preview.
"""
from pathlib import Path
import sys
import json

import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt

SKILL_SCRIPTS = Path('C:/Users/admin/.codex/skills/nature-figure/scripts')
sys.path.insert(0, str(SKILL_SCRIPTS))
from audit_panel_alignment import require_matplotlib_panel_alignment

HERE = Path(__file__).resolve().parent
OUT = HERE / 'output'
mpl.rcParams.update({'font.family':'sans-serif', 'font.sans-serif':['Arial','DejaVu Sans'],
    'font.size':9, 'axes.labelsize':10, 'xtick.labelsize':9, 'ytick.labelsize':9,
    'legend.fontsize':8, 'pdf.fonttype':42, 'svg.fonttype':'none',
    'axes.spines.top':False, 'axes.spines.right':False, 'axes.linewidth':.7,
    'legend.frameon':False})

arrays = np.load(OUT/'comparison_arrays.npz')
errors = arrays['noisy_errors_mm'].reshape(-1, 6)
assert errors.shape == (14100, 6) and np.isfinite(errors).all()
labels = ['Hann + FFT bin','Hann + FFT log','Hann + local zoom',
          'Kaiser4 + FFT bin','Kaiser4 + FFT log','Kaiser4 + local zoom']
colors = ['#667078','#2878A0','#AA6A32']
styles = ['-', '--']
fig, ax = plt.subplots(figsize=(183/25.4, 116/25.4))
fig.subplots_adjust(left=.11, right=.98, bottom=.29, top=.87)
for j in range(6):
    absolute = np.sort(np.abs(errors[:,j]))
    assert np.all(np.diff(absolute) >= 0)
    # A logarithmic display requires positive coordinates; exact zero values
    # are drawn at the left axis limit and remain in the empirical denominator.
    x = np.maximum(absolute, 0.001)
    y = np.arange(1, len(x)+1) / len(x)
    ax.step(x, y, where='post', color=colors[j % 3], linestyle=styles[j//3],
            linewidth=1.5 if j % 3 else 1.1, label=labels[j])
ax.set_xscale('log')
ax.set_xlim(.001, 20)
ax.set_ylim(0, 1.02)
ax.set_xticks([.001,.01,.1,1,10], ['0.001','0.01','0.1','1','10'])
ax.set_yticks([0,.2,.4,.6,.8,1], ['0','20','40','60','80','100'])
ax.set_xlabel('Absolute range estimation error (mm)')
ax.set_ylabel('Cumulative proportion (%)')
ax.grid(axis='y', color='#E6E6E6', linewidth=.5)
fig.text(.11,.957,'Six estimators on the current embedded DSP chain',fontsize=11,weight='bold')
fig.text(.11,.909,'20 dB RX AWGN; 141 distances × 100 noise trials; all samples retained',fontsize=9)
ax.legend(loc='upper center',bbox_to_anchor=(.50,-.23),ncol=2,handlelength=3.0,
          columnspacing=2.0, labelspacing=.65)
fig.canvas.draw()
require_matplotlib_panel_alignment(fig,json_out=OUT/'error_cdf.alignment.json',strict=True)
fig.savefig(OUT/'error_cdf.pdf', facecolor='white')
fig.savefig(OUT/'error_cdf.svg', facecolor='white')
fig.savefig(OUT/'error_cdf.png', dpi=600, facecolor='white')
plt.close(fig)
# Quantitative paired contrasts accompany the CDF; no hypothesis test is claimed.
pairs = {}
for a,b in [(1,0),(4,3),(1,4),(2,1),(5,4)]:
    delta = np.abs(errors[:,a])-np.abs(errors[:,b])
    pairs[f'{labels[a]} minus {labels[b]}'] = {
        'mean_difference_abs_error_mm':float(delta.mean()),
        'fraction_first_has_smaller_abs_error':float(np.mean(delta < 0)),
        'n_paired_frames':int(delta.size)}
(OUT/'paired_comparisons.json').write_text(json.dumps(pairs,indent=2),encoding='utf-8')
print(OUT/'error_cdf.png')
