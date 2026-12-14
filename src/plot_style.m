function st = plot_style()
%PLOT_STYLE Unified journal-grade academic styling engine for MATLAB R2024b.
%   Aligned with the reference thesis typography (Noto Serif SC + italic TeX
%   math, Okabe-Ito / IEEE refined scientific palette, despined half-open axes,
%   perceptually uniform scientific colormaps, true physical print sizing in cm,
%   400 DPI PNG + vector PDF dual export).

st = struct();

%% 1. Academic Serif Typography (matches reference paper's Noto Serif SC style)
avail_fonts = listfonts;
font_candidates = { ...
    'Noto Serif SC', ...
    'Noto Serif CJK SC', ...
    'SimSun', ...
    'AR PL SungtiL GB', ...
    'AR PL UMing CN', ...
    'AR PL UMing HK', ...
    'WenQuanYi Zen Hei', ...
    'Noto Sans CJK SC', ...
    'Microsoft YaHei UI' ...
};
st.font_name = 'Microsoft YaHei UI';
for k_f = 1:numel(font_candidates)
    if any(strcmp(avail_fonts, font_candidates{k_f}))
        st.font_name = font_candidates{k_f};
        break;
    end
end

st.font_size_axis   = 8.2;
st.font_size_label  = 9.0;
st.font_size_title  = 9.2;
st.font_size_legend = 7.2;
st.font_size_annot  = 7.4;

st.lw_main = 1.65;
st.lw_sub  = 1.25;
st.lw_ref  = 1.05;

%% 2. Refined Academic Color Palette (Okabe-Ito harmonized with reference paper)
st.c_blue       = [0.000, 0.447, 0.698]; % #0072B2 Deep Academic Blue (Proposed / Half-period / FB ON)
st.c_orange     = [0.835, 0.369, 0.000]; % #D55E00 Burnt Vermilion (Full-period / Secondary)
st.c_green      = [0.000, 0.620, 0.451]; % #009E73 Emerald Teal (Feasible / Secondary axis / Reference)
st.c_red        = [0.737, 0.145, 0.216]; % #BC2537 Muted Crimson (Crash / Unstable / Deadline / FB OFF)
st.c_purple     = [0.431, 0.298, 0.616]; % #6E4C9D Royal Plum (Sync Wait / Hidden-L / Prop 1)
st.c_amber      = [0.878, 0.624, 0.094]; % #E09F18 Warm Ochre (Highlights / Markers)
st.c_dark       = [0.165, 0.184, 0.216]; % #2A2F37 Deep Slate Charcoal (Spines / Text / Hard Boundaries)
st.c_gray       = [0.510, 0.545, 0.588]; % #828B96 Cool Slate Gray (Neutral / Reference)
st.c_light_gray = [0.820, 0.839, 0.863]; % #D1D6DC Hairline Legend Borders

% Soft translucent scientific tints for regions & fault windows
st.tint_red     = [0.953, 0.863, 0.871];
st.tint_green   = [0.827, 0.933, 0.898];
st.tint_blue    = [0.855, 0.918, 0.961];
st.tint_amber   = [0.988, 0.937, 0.847];

%% 3. Helper Function Handles
st.new_fig        = @(preset) new_fig_fn(preset);
st.apply_axes     = @(ax, varargin) apply_axes_fn(ax, st, varargin{:});
st.style_legend   = @(lgd, varargin) style_legend_fn(lgd, st, varargin{:});
st.style_colorbar = @(cb, lbl) style_colorbar_fn(cb, lbl, st);
st.save_figure    = @(fig, out_dir, base_name) save_figure_fn(fig, out_dir, base_name);

%% 4. Custom Perceptually Uniform Scientific Colormaps (replace harsh parula/hot)
st.cmap_crest       = @() build_cmap_crest();
st.cmap_rocket_r    = @() build_cmap_rocket_r();
st.cmap_nw_discrete = @() build_cmap_nw_discrete();

end

%% ===================== Internal Helpers =====================

function fig = new_fig_fn(preset)
% True print-scale physical centimeter canvases matching A4 Master's thesis layout
switch lower(preset)
    case '2x2'
        sz = [20.0, 14.0];
    case '1x2'
        sz = [20.4, 8.8];
    case 'gantt_2x2'
        sz = [20.6, 14.6];
    otherwise
        sz = [20.0, 14.0];
end
fig = figure('Visible', 'off', ...
    'Units', 'centimeters', ...
    'Position', [2.0, 2.0, sz(1), sz(2)], ...
    'Color', 'w', ...
    'InvertHardcopy', 'off');
end

function apply_axes_fn(ax, st, mode)
if nargin < 3 || isempty(mode)
    mode = 'open';
end
is_boxed = strcmpi(mode, 'boxed');

set(ax, ...
    'FontName', st.font_name, ...
    'FontSize', st.font_size_axis, ...
    'LineWidth', 0.80, ...
    'XColor', st.c_dark, ...
    'TickDir', 'out', ...
    'TickLength', [0.013, 0.013], ...
    'XGrid', 'on', ...
    'YGrid', 'on', ...
    'GridColor', [0.35, 0.38, 0.42], ...
    'GridAlpha', 0.14, ...
    'GridLineStyle', '--', ...
    'MinorGridAlpha', 0.06, ...
    'Color', [1, 1, 1], ...
    'Layer', 'top', ...
    'TitleFontWeight', 'normal', ...
    'TitleFontSizeMultiplier', 1.05);

if isprop(ax, 'TitleHorizontalAlignment')
    ax.TitleHorizontalAlignment = 'left';
end

% Only override YColor on single-y axes (preserve dual-axis yyaxis colors!)
if isscalar(ax.YAxis)
    ax.YColor = st.c_dark;
end

if is_boxed || ~isscalar(ax.YAxis)
    ax.Box = 'on';
else
    ax.Box = 'off';
end
end

function style_legend_fn(lgd, st, style_type)
if nargin < 3 || isempty(style_type)
    style_type = 'clean';
end
set(lgd, ...
    'FontName', st.font_name, ...
    'FontSize', st.font_size_legend, ...
    'TextColor', st.c_dark, ...
    'ItemTokenSize', [14, 7]);

if strcmpi(style_type, 'framed')
    set(lgd, ...
        'Box', 'on', ...
        'Color', [1.0, 1.0, 1.0], ...
        'EdgeColor', st.c_light_gray, ...
        'LineWidth', 0.65);
else
    set(lgd, 'Box', 'off', 'Color', 'none');
end
end

function style_colorbar_fn(cb, lbl, st)
cb.FontName = st.font_name;
cb.FontSize = st.font_size_axis - 0.5;
cb.Color = st.c_dark;
cb.LineWidth = 0.70;
cb.TickDirection = 'out';
cb.Label.String = lbl;
cb.Label.FontName = st.font_name;
cb.Label.FontSize = st.font_size_label - 0.5;
cb.Label.Color = st.c_dark;
end

function save_figure_fn(fig, out_dir, base_name)
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end
png_path = fullfile(out_dir, [base_name, '.png']);
pdf_path = fullfile(out_dir, [base_name, '.pdf']);
exportgraphics(fig, png_path, 'Resolution', 400, 'BackgroundColor', 'white');
w_prev = warning('off', 'MATLAB:print:ContentTypeImageSuggested');
exportgraphics(fig, pdf_path, 'ContentType', 'vector', 'BackgroundColor', 'white');
warning(w_prev);
end

function cmap = build_cmap_crest()
% Perceptually smooth light-cream -> seafoam -> ocean teal -> deep navy (seaborn crest style)
anchors = [
    0.955, 0.968, 0.915;
    0.722, 0.875, 0.788;
    0.420, 0.729, 0.725;
    0.200, 0.525, 0.659;
    0.137, 0.314, 0.549;
    0.118, 0.149, 0.353
];
x = linspace(0, 1, size(anchors, 1));
xi = linspace(0, 1, 256);
cmap = interp1(x, anchors, xi, 'pchip');
cmap = max(0, min(1, cmap));
end

function cmap = build_cmap_rocket_r()
% Perceptually smooth pale-cream -> peach -> coral -> crimson -> deep plum (seaborn rocket_r style)
anchors = [
    0.980, 0.945, 0.905;
    0.965, 0.785, 0.655;
    0.922, 0.514, 0.412;
    0.765, 0.220, 0.325;
    0.478, 0.118, 0.353;
    0.165, 0.082, 0.212
];
x = linspace(0, 1, size(anchors, 1));
xi = linspace(0, 1, 256);
cmap = interp1(x, anchors, xi, 'pchip');
cmap = max(0, min(1, cmap));
end

function cmap = build_cmap_nw_discrete()
% Refined muted 5-step sequential palette for discrete 32-bit word counts n_w = 4..8
cmap = [
    0.855, 0.918, 0.961; % n_w=4 (soft sky)
    0.588, 0.780, 0.894; % n_w=5 (academic light blue)
    0.196, 0.565, 0.686; % n_w=6 (deep teal-blue - nominal!)
    0.882, 0.667, 0.322; % n_w=7 (warm muted amber - word jump!)
    0.780, 0.341, 0.353  % n_w=8 (muted crimson)
];
end
