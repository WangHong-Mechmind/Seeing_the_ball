import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Polygon
import matplotlib
matplotlib.rcParams['font.sans-serif'] = ['SimHei', 'DejaVu Sans']
matplotlib.rcParams['axes.unicode_minus'] = False

fig, ax = plt.subplots(figsize=(22, 13))
ax.set_xlim(0, 28)
ax.set_ylim(0, 16.5)
ax.axis('off')
ax.set_aspect('equal')

# ============ 颜色定义 ============
C_START = '#4CAF50'  # 绿色
C_PROC  = '#2196F3'  # 蓝色
C_DEC   = '#FF9800'  # 橙色
C_IO    = '#9C27B0'  # 紫色
C_END   = '#F44336'  # 红色
C_LOOP  = '#78909C'  # 灰色
C_ARROW = '#37474F'  # 深灰

def box(ax, cx, cy, w, h, text, color, tc='white', fs=11):
    b = FancyBboxPatch((cx-w/2, cy-h/2), w, h, boxstyle="round,pad=0.2",
                       facecolor=color, edgecolor='#263238', linewidth=1.5, zorder=2)
    ax.add_patch(b)
    ax.text(cx, cy, text, ha='center', va='center', fontsize=fs,
            color=tc, fontweight='bold', zorder=3, linespacing=1.4)

def diamond(ax, cx, cy, w, h, text, color, tc='white', fs=11):
    pts = [(cx, cy+h/2), (cx+w/2, cy), (cx, cy-h/2), (cx-w/2, cy)]
    d = Polygon(pts, closed=True, facecolor=color, edgecolor='#263238',
                linewidth=1.5, zorder=2)
    ax.add_patch(d)
    ax.text(cx, cy, text, ha='center', va='center', fontsize=fs,
            color=tc, fontweight='bold', zorder=3, linespacing=1.3)

def arr(ax, x1, y1, x2, y2, color=C_ARROW, lw=2.0):
    a = FancyArrowPatch((x1, y1), (x2, y2), arrowstyle='->',
                        mutation_scale=20, color=color, linewidth=lw, zorder=1)
    ax.add_patch(a)

def multi_arr(ax, pts, color=C_ARROW, ls='-', lw=2.0):
    """绘制多段折线箭头，箭头只在最后一段"""
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    ax.plot(xs, ys, color=color, linewidth=lw, linestyle=ls, zorder=1,
            solid_capstyle='round', dash_capstyle='round')
    a = FancyArrowPatch(pts[-2], pts[-1], arrowstyle='->', mutation_scale=20,
                        color=color, linewidth=lw, zorder=1)
    ax.add_patch(a)

def label(ax, x, y, text, color=C_ARROW, fs=10):
    ax.text(x, y, text, fontsize=fs, color=color, fontweight='bold',
            ha='center', va='center', zorder=3,
            bbox=dict(boxstyle='round,pad=0.2', fc='white', ec='none', alpha=0.9))

# ============ 标题 ============
ax.text(14, 16.0, '相机标定脚本运行流程图', ha='center', va='center',
        fontsize=20, fontweight='bold', color='#1a1a2e')
ax.plot([4, 24], [15.6, 15.6], color='#3949ab', linewidth=2.5)

# ==================== 主流程 (y=13.5) ====================
box(ax, 2, 13.5, 2.2, 0.8, '开始', C_START, fs=13)
box(ax, 5.5, 13.5, 3.8, 1.2, '1. 设备初始化\n枚举U3V · 配置参数', C_PROC, fs=10.5)
box(ax, 9.5, 13.5, 3.8, 1.2, '2. 标定环境准备\n生成坐标 · 初始化检测', C_PROC, fs=10.5)
box(ax, 13.5, 13.5, 3.8, 1.2, '3. 实时采集预览\n软触发取图 · 显示状态', C_PROC, fs=10.5)
diamond(ax, 17.5, 13.5, 3.0, 1.6, '按键判断', C_DEC, fs=12)

# 主流程箭头
arr(ax, 3.1, 13.5, 3.6, 13.5)
arr(ax, 7.4, 13.5, 7.6, 13.5)
arr(ax, 11.4, 13.5, 11.6, 13.5)
arr(ax, 15.4, 13.5, 16.0, 13.5)

# ==================== 分支分发 (y=11.8) ====================
arr(ax, 17.5, 12.7, 17.5, 11.8)
# 左 -> s
ax.plot([17.5, 12], [11.8, 11.8], color=C_ARROW, linewidth=2.0, zorder=1)
arr(ax, 12, 11.8, 12, 10.85)
label(ax, 14.5, 12.1, 's', '#4A148C')
# 中 -> d
arr(ax, 17.5, 11.8, 17.5, 10.85)
label(ax, 17.9, 11.3, 'd', '#4A148C')
# 右 -> k
ax.plot([17.5, 23], [11.8, 11.8], color=C_ARROW, linewidth=2.0, zorder=1)
arr(ax, 23, 11.8, 23, 10.85)
label(ax, 20.5, 12.1, 'k', '#4A148C')

# ==================== 分支行 (y=10.2) ====================
box(ax, 12, 10.2, 3.2, 1.3, '按 s 键\n检测圆点\n保存样本', C_IO, fs=10.5)
box(ax, 17.5, 10.2, 3.2, 1.3, '按 d 键\n删除最后\n一张样本', C_IO, fs=10.5)
box(ax, 23, 10.2, 3.2, 1.3, '按 k 键\n计算标定\n保存文件', C_IO, fs=10.5)

# ==================== 子分支 (y=7.5) ====================
# s -> 检测到?
arr(ax, 12, 9.55, 12, 8.25)
diamond(ax, 12, 7.5, 3.0, 1.5, '检测到\n圆点阵?', C_DEC, fs=10.5)

# 检测到? 是 -> 样本≥12?
arr(ax, 10.5, 7.5, 8.4, 7.5)
label(ax, 9.5, 7.8, '是', '#2E7D32')
box(ax, 6.5, 7.5, 3.8, 1.3, '样本数 ≥ 12 ?\n自动临时标定\n评估收敛进度', C_PROC, fs=9.5)

# 检测到? 否 -> 循环回路（右侧上行，绕过所有矩形回到采集预览）
multi_arr(ax, [(13.5, 7.5), (14, 7.5), (14, 10.9), (25, 10.9),
               (25, 15.5), (14.5, 15.5), (14.5, 14.1)],
          color=C_LOOP, ls='--', lw=1.8)
label(ax, 14.8, 7.5, '否', '#C62828')
label(ax, 25.5, 13.0, '返回\n预览', C_LOOP, fs=9)

# k -> 保存结果
arr(ax, 23, 9.55, 23, 8.15)
box(ax, 23, 7.5, 3.8, 1.3, '保存 .yaml / .npz\n输出标定精度', C_PROC, fs=10.5)

# ==================== 汇聚 (y=4) ====================
diamond(ax, 14, 4, 3.0, 1.5, '按 q / ESC ?', C_DEC, fs=10.5)
box(ax, 18.5, 4, 3.8, 1.3, '资源释放\n关流 · 断开 · 关窗', C_PROC, fs=10.5)
box(ax, 22.5, 4, 2.2, 0.8, '结束', C_END, fs=13)

# 样本≥12? -> q/ESC (从顶部进入)
multi_arr(ax, [(6.5, 6.85), (6.5, 5.5), (14, 5.5), (14, 4.75)], color=C_ARROW, lw=2.0)

# d键 -> q/ESC (从右侧进入)
multi_arr(ax, [(17.5, 9.55), (17.5, 5.5), (15.5, 5.5), (15.5, 4)], color=C_ARROW, lw=2.0)

# 保存结果 -> q/ESC (从底部进入)
multi_arr(ax, [(23, 6.85), (23, 2.5), (14, 2.5), (14, 3.25)], color=C_ARROW, lw=2.0)

# q/ESC 是 -> 资源释放 -> 结束
arr(ax, 15.5, 4, 16.6, 4)
label(ax, 16.0, 4.4, '是', '#B71C1C')
arr(ax, 20.4, 4, 21.4, 4)

# q/ESC 否 -> 循环回路（左侧上行，绕过所有矩形回到采集预览）
multi_arr(ax, [(12.5, 4), (0.3, 4), (0.3, 15.5), (12.5, 15.5), (12.5, 14.1)],
          color=C_LOOP, ls='--', lw=1.8)
label(ax, 12.0, 4.4, '否', '#C62828')
label(ax, 0.3, 9.5, '返\n回\n预\n览', C_LOOP, fs=9)

# ==================== 图例 (y=1.2) ====================
legend_items = [
    (C_START, '开始 / 结束'),
    (C_PROC,  '执行步骤'),
    (C_DEC,   '判断分支'),
    (C_IO,    '用户交互'),
    (C_LOOP,  '循环回路'),
]
for i, (c, t) in enumerate(legend_items):
    x = 3 + i * 5
    ax.add_patch(FancyBboxPatch((x, 0.9), 0.7, 0.45, boxstyle="round,pad=0.08",
                 facecolor=c, edgecolor='#333', linewidth=1, zorder=2))
    ax.text(x + 1.0, 1.12, t, ha='left', va='center', fontsize=10.5, color='#333', zorder=3)

plt.tight_layout()
plt.savefig('calibration_flowchart_h.png', dpi=200, bbox_inches='tight', facecolor='white')
plt.show()
print("横向流程图已保存！")
