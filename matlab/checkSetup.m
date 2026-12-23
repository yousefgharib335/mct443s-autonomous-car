% CHECKSETUP Show MATLAB release and installed products/toolboxes.
fprintf('MATLAB version: %s\n\n', version);
fprintf('Installed products and toolboxes:\n');
ver;
products = {'simulink','vision','images','robotics','nav','control'};
labels = {'Simulink','Computer Vision Toolbox','Image Processing Toolbox', ...
          'Robotics System Toolbox','Navigation Toolbox','Control System Toolbox'};
fprintf('\nOptional toolbox availability:\n');
for k = 1:numel(products)
    available = ~isempty(ver(products{k}));
    if available, status = 'available'; else, status = 'not installed'; end
    fprintf('  %-32s %s\n', labels{k}, status);
end
fprintf('\nThe standalone MATLAB scripts use base MATLAB functions only.\n');
