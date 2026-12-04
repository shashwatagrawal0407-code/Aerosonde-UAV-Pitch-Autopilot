function save_fig(fig, name)
%SAVE_FIG  Save a figure as PNG in ../results (150 dpi).
here = fileparts(mfilename('fullpath'));
out  = fullfile(here, '..', 'results');
if ~exist(out, 'dir'), mkdir(out); end
set(fig, 'PaperPositionMode', 'auto');
print(fig, fullfile(out, [name '.png']), '-dpng', '-r150');
end
