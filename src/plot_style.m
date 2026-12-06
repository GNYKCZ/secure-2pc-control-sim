function st = plot_style()
%PLOT_STYLE Centralized publication-grade typography, colorblind-safe palette,
%   and figure export helpers for MATLAB R2024b (Windows Chinese/Latin support).

st = struct();
st.font_name = 'Microsoft YaHei UI';
st.font_size_axis = 9.5;
st.font_size_label = 10.5;
st.font_size_title = 11.0;
st.font_size_legend = 8.5;
st.line_width = 1.6;
st.line_width_thin = 1.1;

% Okabe-Ito / IEEE publication colorblind-safe palette
st.c_blue   = [0.00, 0.45, 0.70]; % Proposed / Half-period / FB ON
st.c_red    = [0.84, 0.15, 0.16]; % Crash / Post-sample / FB OFF / Unstable
st.c_orange = [0.90, 0.55, 0.00]; % Full-period delay / Warning
st.c_purple = [0.58, 0.25, 0.65]; % Sync wait / Secondary
st.c_green  = [0.00, 0.62, 0.45]; % Feasible region / Reference
st.c_gray   = [0.42, 0.45, 0.50]; % Bounds / Grid / Neutral
st.c_dark   = [0.15, 0.18, 0.22]; % Dark accent

st.apply_axes = @(ax) apply_axes_fn(ax, st);
st.save_figure = @(fig, out_dir, base_name) save_figure_fn(fig, out_dir, base_name);

end

function apply_axes_fn(ax, st)
set(ax, ...
    'FontName', st.font_name, ...
    'FontSize', st.font_size_axis, ...
    'LineWidth', 0.85, ...
    'Box', 'on', ...
    'XGrid', 'on', ...
    'YGrid', 'on', ...
    'GridAlpha', 0.22, ...
    'GridLineStyle', '--', ...
    'TickDir', 'out', ...
    'Color', [1 1 1]);
end

function save_figure_fn(fig, out_dir, base_name)
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end
png_path = fullfile(out_dir, [base_name, '.png']);
pdf_path = fullfile(out_dir, [base_name, '.pdf']);
exportgraphics(fig, png_path, 'Resolution', 300, 'BackgroundColor', 'white');
w_prev = warning('off', 'MATLAB:print:ContentTypeImageSuggested');
exportgraphics(fig, pdf_path, 'ContentType', 'vector', 'BackgroundColor', 'white');
warning(w_prev);
end
