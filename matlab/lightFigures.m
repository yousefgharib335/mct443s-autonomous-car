function lightFigures()
%LIGHTFIGURES Keep figures light so saved plots stay readable.
% From R2025a, figures follow the desktop theme, and a dark theme puts pale
% text on the white background of the saved plots. The setting lasts for this
% MATLAB session only.
    if ~verLessThan('matlab', '25.1')
        appearance = settings().matlab.appearance.figure;
        appearance.GraphicsTheme.TemporaryValue = 'light';
    end
end
