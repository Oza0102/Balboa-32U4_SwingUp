"""グラフの見た目の設定。どのプログラムも、matplotlib.pyplot の代わりに、ここの plt を使う。"""
from pathlib import Path
import matplotlib
matplotlib.use('Agg')                                 # 画面には出さず、PNG に保存する
import matplotlib.pyplot as plt
from matplotlib import font_manager

BLUE, ORANGE, INK, SUB, GRID, LOG = '#257de0', '#f47230', '#191919', '#666666', '#e6e6e6', '#a8a8a8'

# WSL には日本語のフォントがないことが多いので、Windows のフォントを使う
MEIRYO = Path('/mnt/c/Windows/Fonts/meiryo.ttc')
if MEIRYO.exists():
    font_manager.fontManager.addfont(str(MEIRYO))
names = {f.name for f in font_manager.fontManager.ttflist}
FONT = next((n for n in ('Meiryo', 'Hiragino Sans', 'Noto Sans CJK JP', 'IPAexGothic') if n in names), 'sans-serif')
plt.rcParams.update({
    'font.family': FONT, 'font.size': 10,
    'text.color': INK, 'axes.edgecolor': '#bbbbbb', 'xtick.color': SUB, 'ytick.color': SUB, 'axes.labelcolor': SUB,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.color': GRID, 'axes.axisbelow': True,
    'axes.titlelocation': 'left', 'axes.titlesize': 11, 'legend.frameon': False, 'legend.fontsize': 9})
