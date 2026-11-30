function fig = create_thesis_figure(pos)
% CREATE_THESIS_FIGURE Creates a pure light-theme offscreen figure so
% MATLAB R2025b dark OS themes never render black canvases or dark axes.
    fig = figure('Position', pos, 'Color', [1 1 1], 'InvertHardcopy', 'off', 'Visible', 'off');
    if isprop(fig, 'Theme')
        try
            fig.Theme = 'light';
        catch
            % Fallback for older releases without Figure.Theme
        end
    end
end
