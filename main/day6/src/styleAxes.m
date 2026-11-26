function styleAxes(ax, C)
% STYLEAXES  Applies the project's dark theme to one set of axes.
    set(ax, 'Color', C.bgAxes, 'XColor', C.axis, 'YColor', C.axis, 'GridColor', C.grid, 'GridAlpha', 0.25, 'MinorGridColor', C.grid, 'MinorGridAlpha', 0.10, 'FontSize', 9, 'Box', 'on', 'LineWidth', 0.8);
    grid(ax, 'on');
    hold(ax, 'on');
    ax.Title.Color = C.text;
    ax.XLabel.Color = C.label;
    ax.YLabel.Color = C.label;
end
