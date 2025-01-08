import os
import datetime
import warnings
import numpy as np
import matplotlib.pyplot as plt


FONT_SIZE = 23
LEGEND_SIZE = 23
TITLE_SIZE = 28
LABEL_SIZE = 20
CMAP = "Reds"
time_now = datetime.datetime.now().strftime("%Y-%m-%d-%H-%M-%S")
exp_dir = os.path.dirname(os.path.abspath(__file__)) + "/results/exp-{time}".format(time=time_now)


def get_color_kwargs(case):
    if case == 1:
        return {"vmin": 0, "vmax": 100}
    elif case == 2:
        return {"vmin": 0, "vmax": 100}
    elif case == 3:
        return {"vmin": 0, "vmax": 100}
    elif case == 4:
        return {"vmin": 0, "vmax": 100}
    else:
        warnings.warn(f"unknow env")
        return {}


def get_str_ticks(orig_tick):
    new_tick_list = []
    for i, tick in enumerate(orig_tick):
        new_tick = str(round(tick, 3)) if i % 2 == 0 else ""
        new_tick_list.append(new_tick)
    return new_tick_list


def plot_heatmap(ax, data, xticks, yticks, title, xlabel=None, ylabel=None):
    fig, axs = plt.subplots(figsize=(4.8, 3.6))
    color_kwargs = get_color_kwargs(title)
    im = ax.imshow(data, **color_kwargs, cmap=CMAP)

    xticks, yticks = get_str_ticks(xticks), get_str_ticks(yticks)
    ax.set_xticks(np.arange(len(xticks)))
    ax.set_yticks(np.arange(len(yticks)))
    ax.set_xticklabels(xticks)
    ax.set_yticklabels(yticks)

    ax.set_xlabel(xlabel, fontsize=FONT_SIZE)
    ax.set_ylabel(ylabel, fontsize=FONT_SIZE)

    cbar = ax.figure.colorbar(im, ax=ax)
    cbar.ax.set_ylabel("return", rotation=-90, va="bottom", fontsize=FONT_SIZE)

    ax.tick_params(labelsize=LABEL_SIZE)
    cbar.ax.tick_params(labelsize=LABEL_SIZE)
    for edge, spine in ax.spines.items():
        spine.set_visible(False)

    ax.set_xticks(np.arange(data.shape[1]+1)-.5, minor=True)
    ax.set_yticks(np.arange(data.shape[0]+1)-.5, minor=True)
    ax.grid(which="minor", color="w", linestyle='-', linewidth=3)
    ax.tick_params(which="minor", bottom=False, left=False)

    fig.savefig(os.path.join(exp_dir, f"case.png"))
    fig.savefig(os.path.join(exp_dir, f"case.pdf"))
    print(f"figure is saved in {exp_dir}")
    plt.show()

