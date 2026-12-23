function p = applyParameterOverrides(p, overrides)
%APPLYPARAMETEROVERRIDES Apply selected fields to the default parameter struct.
% Unknown field names are rejected to catch spelling mistakes in test configs.
    if nargin < 2 || isempty(overrides)
        return;
    end
    if ~isstruct(overrides) || ~isscalar(overrides)
        error('applyParameterOverrides:InvalidInput', ...
              'Parameter overrides must be a scalar struct.');
    end
    names = fieldnames(overrides);
    for k = 1:numel(names)
        name = names{k};
        if ~isfield(p, name)
            error('applyParameterOverrides:UnknownParameter', ...
                  'Unknown parameter override: %s', name);
        end
        p.(name) = overrides.(name);
    end
end
