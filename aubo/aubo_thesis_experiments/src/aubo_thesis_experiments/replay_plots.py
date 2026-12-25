"""Plots from independently recomputed controller residuals."""

from .paired_joints import JOINTS, METHODS


def draw(output, metrics, example):
    import matplotlib as mpl
    mpl.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    colors = ('#14698C', '#C95624')
    labels = ('NSG-RRT-Connect', 'RRT-Connect')
    names = ('Shoulder', 'Upper arm', 'Forearm', 'Wrist 1', 'Wrist 2', 'Wrist 3')

    def finish(fig, name):
        handles = [Line2D([], [], color=c, lw=2, label=l) for c, l in zip(colors, labels)]
        fig.legend(handles=handles, loc='upper center', ncol=2, frameon=False)
        for suffix in ('png', 'pdf'):
            fig.savefig(output / f'{name}.{suffix}', dpi=300)
        plt.close(fig)

    with mpl.rc_context({'font.size': 8, 'axes.spines.top': False,
                         'axes.spines.right': False, 'pdf.fonttype': 42}):
        if example:
            fig, axes = plt.subplots(3, 2, figsize=(7.2, 5.2), sharex=True)
            for idx, (ax, joint, title) in enumerate(zip(axes.flat, JOINTS, names)):
                ax.axhline(0, lw=.65, color='#8899A5')
                for method, color in zip(METHODS, colors):
                    samples, errors = example[method]
                    ax.plot([s[0] for s in samples], errors[joint], color=color, lw=1.05)
                ax.set_title(f'({chr(97+idx)}) {title}', loc='left', fontsize=9)
                ax.set_ylabel('Error (rad)')
                ax.grid(color='#DEE4E8', linewidth=.4)
                if idx >= 4:
                    ax.set_xlabel('Controller time (s)')
            fig.tight_layout(rect=(0, 0, 1, .94))
            finish(fig, 'joint_errors')

        fig, ax = plt.subplots(figsize=(7.2, 3.4))
        ax.grid(axis='y', color='#DEE4E8', lw=.5)
        ax.set_axisbelow(True)
        for method, color, offset in zip(METHODS, colors, (-.18, .18)):
            for i, joint in enumerate(JOINTS):
                values = [m['rmse_rad'] for m in metrics if m['method'] == method and m['joint'] == joint]
                if not values:
                    continue
                x = i + offset
                if len(values) > 1:
                    ax.boxplot(values, positions=[x], widths=.28, manage_ticks=False, showfliers=False,
                               boxprops=dict(color=color), whiskerprops=dict(color=color),
                               capprops=dict(color=color), medianprops=dict(color=color, lw=1.5))
                ax.scatter([x + .15*((k*.618034) % 1 - .5) if len(values)>1 else x
                            for k in range(len(values))], values, color=color, s=9, alpha=.65)
        ax.set_xticks(range(6))
        ax.set_xticklabels(names)
        ax.set_xlim(-.55, 5.55)
        ax.set_ylim(bottom=0)
        ax.set_ylabel('Per-run RMSE (rad)')
        fig.tight_layout(rect=(0, 0, 1, .91))
        finish(fig, 'run_rmse')
