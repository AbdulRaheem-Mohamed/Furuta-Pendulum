mdl = 'hybridAssembly';
load_system(mdl);

% Find all Solid blocks in the model (including inside subsystems like Box, Motor, Arm, Pendulum)
solidBlocks = find_system(mdl, 'LookUnderMasks', 'all', ...
    'FollowLinks', 'on', 'ReferenceBlock', 'sm_lib/Body Elements/Solid');

% Struct to hold everything cleanly, plus individual base-workspace variables
cadProps = struct();

for k = 1:numel(solidBlocks)
    blk = solidBlocks{k};

    % Make a valid MATLAB variable name from the block path
    cleanName = matlab.lang.makeValidName(strrep(blk, [mdl '/'], ''));

    % Read raw parameter strings/expressions on the Solid block
    m_expr   = get_param(blk, 'Mass');
    com_expr = get_param(blk, 'CenterOfMass');
    moi_expr = get_param(blk, 'MomentsOfInertia');
    poi_expr = get_param(blk, 'ProductsOfInertia');

    % Evaluate into numeric values (requires smiData if expressions reference smiData)
    try
        m_val   = evalin('base', m_expr);
        com_val = evalin('base', com_expr);
        moi_val = evalin('base', moi_expr);
        poi_val = evalin('base', poi_expr);
    catch ME
        warning('Could not evaluate %s (%s). Keeping expressions.', blk, ME.message);
        m_val = m_expr; com_val = com_expr; moi_val = moi_expr; poi_val = poi_expr;
    end

    cadProps.(cleanName) = struct( ...
        'block', blk, ...
        'mass', m_val, ...
        'com', com_val, ...
        'moi', moi_val, ...
        'poi', poi_val ...
    );

    % Also push individual variables into the base workspace if desired
    if isnumeric(m_val)
        assignin('base', ['m_' cleanName], m_val);
        assignin('base', ['com_' cleanName], com_val);
        assignin('base', ['moi_' cleanName], moi_val);
        assignin('base', ['poi_' cleanName], poi_val);
    end
end

assignin('base', 'cadProps', cadProps);
save('hybridAssembly_cadProps.mat', 'cadProps', 'm_*', 'com_*', 'moi_*', 'poi_*');
disp(['Extracted ' num2str(numel(solidBlocks)) ' Solid blocks to workspace & hybridAssembly_cadProps.mat']);