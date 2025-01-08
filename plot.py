import os
import numpy as np
import matplotlib.pyplot as plt


outlier = 2e4


def plot_contour(x_space, y_space, data_x, data_y, data_z, label='', exp_dir=None):
    min_index = data_z.argmin()
    data_z[data_z > 1e3] = np.nan

    # plot contour map
    fig, ax = plt.subplots(figsize=(4.8, 3.6))
    contourf = plt.contourf(data_x, data_y, data_z, alpha=0.8, cmap='coolwarm')

    # find and label the optimal point
    opt_x = x_space[np.unravel_index(min_index, data_z.shape)[0]]
    opt_y = y_space[np.unravel_index(min_index, data_z.shape)[1]]
    plt.plot(opt_x, opt_y, 'ro', markersize=1, label=label)
    size_size_legend = 14
    font_legend = {'family': 'Times New Roman', 'size': size_size_legend, 'weight': 'normal'}
    plt.legend(loc='upper right', prop=font_legend)

    # plot color bar
    color_bar = plt.colorbar(contourf, orientation='vertical', pad=0.03, aspect=30)
    font_size_bar = 16
    color_bar.ax.tick_params(labelsize=font_size_bar)

    # the font of the coordinates
    font_size_tick = 16
    plt.tick_params(labelsize=font_size_tick)
    labels = ax.get_xticklabels() + ax.get_yticklabels()
    [label.set_fontname('Times New Roman') for label in labels]
    labels = color_bar.ax.get_yticklabels()
    [label.set_fontname('Times New Roman') for label in labels]

    # # the name of coordinates
    # font_size_label = 18
    # font_label = {'family': 'Times New Roman', 'size': font_size_label, 'weight': 'normal'}
    # xlabel = "lateral"
    # ylabel = "longitudinal"
    # plt.xlabel(xlabel, font_label)
    # plt.ylabel(ylabel, font_label)

    if exp_dir is not None:
        fig.savefig(os.path.join(exp_dir, f"case.png"))
        fig.savefig(os.path.join(exp_dir, f"case.pdf"))
        print(f"figure is saved in {exp_dir}")
    plt.show()


if __name__ == '__main__':
    def func(x, y):
        return 0.001 * ((1 - x) ** 2 + 100.0 * (y - x ** 2) ** 2)

    x_space = np.linspace(-5.0, 5.0, 101)
    y_space = np.linspace(-5.0, 5.0, 101)
    data_x, data_y = np.meshgrid(x_space, y_space)
    data_z = func(data_x, data_y)
    data_z[20:40, 20:40] = 2e3
    plot_contour(x_space, y_space, data_x, data_y, data_z, 'optimal LQR controller')
