function build_root_locus_design_model()
% Builds a simple linear Simulink cruise-control design model and saves
% a companion script that opens root-locus plots from the same parameters.
%
% Output: root_locus_design_model.slx and open_root_locus_from_model.m

model = 'root_locus_design_model';
if bdIsLoaded(model)
    close_system(model, 0);
end
if exist([model '.slx'], 'file')
    delete([model '.slx']);
end

new_system(model);
open_system(model);
set_param(model, 'Solver', 'ode45', 'StopTime', '10');

% Linear design parameters
assignin('base', 'rl_setpoint', 1.0);
assignin('base', 'rl_Kp', 1.2);
assignin('base', 'rl_Ki', 0.20);
assignin('base', 'rl_K', 1.0);
assignin('base', 'rl_tau', 0.35);

x = 30; y = 80; dx = 110;

add_block('simulink/Sources/Step', [model '/Setpoint'], ...
    'Time', '0', 'Before', '0', 'After', 'rl_setpoint', ...
    'Position', [x y x+40 y+30]);
add_block('simulink/Math Operations/Sum', [model '/Sum'], ...
    'Inputs', '+-', 'Position', [x+dx y x+dx+30 y+30]);

add_block('simulink/Math Operations/Gain', [model '/Kp'], ...
    'Gain', 'rl_Kp', 'Position', [x+2*dx y-45 x+2*dx+45 y-15]);
add_block('simulink/Continuous/Integrator', [model '/Integrator'], ...
    'Position', [x+2*dx y+20 x+2*dx+30 y+50]);
add_block('simulink/Math Operations/Gain', [model '/Ki'], ...
    'Gain', 'rl_Ki', 'Position', [x+3*dx y+15 x+3*dx+45 y+45]);
add_block('simulink/Math Operations/Sum', [model '/PI Sum'], ...
    'Inputs', '++', 'Position', [x+4*dx y x+4*dx+30 y+30]);
add_block('simulink/Continuous/Transfer Fcn', [model '/Plant'], ...
    'Numerator', '[rl_K]', 'Denominator', '[rl_tau 1]', ...
    'Position', [x+5*dx y x+5*dx+70 y+30]);
add_block('simulink/Sinks/Scope', [model '/Scope'], ...
    'Position', [x+6*dx y x+6*dx+30 y+30]);

add_line(model, 'Setpoint/1', 'Sum/1');
add_line(model, 'Sum/1', 'Kp/1');
add_line(model, 'Sum/1', 'Integrator/1');
add_line(model, 'Kp/1', 'PI Sum/1');
add_line(model, 'Integrator/1', 'Ki/1');
add_line(model, 'Ki/1', 'PI Sum/2');
add_line(model, 'PI Sum/1', 'Plant/1');
add_line(model, 'Plant/1', 'Scope/1');
add_line(model, 'Plant/1', 'Sum/2');

save_system(model, [model '.slx']);
open_system(model);
disp(['Built ' model '.slx']);

% Companion script for root-locus plots
fid = fopen('open_root_locus_from_model.m', 'w');
fprintf(fid, '%% Open root-locus views for the linear cruise-control design model\n');
fprintf(fid, 's = tf(''s'');\n');
fprintf(fid, 'K = rl_K;\n');
fprintf(fid, 'tau = rl_tau;\n');
fprintf(fid, 'G = K/(tau*s + 1);\n');
fprintf(fid, 'figure; rlocus(G); grid on; title(''Root Locus - P Only Plant'');\n');
fprintf(fid, 'figure; rlocus((s + rl_Ki/rl_Kp)*G/s); grid on; title(''Root Locus - PI Shape'');\n');
fprintf(fid, 'C = rl_Kp + rl_Ki/s;\n');
fprintf(fid, 'T = feedback(C*G, 1);\n');
fprintf(fid, 'figure; step(T); grid on; title(''Closed-Loop Step Response'');\n');
fprintf(fid, 'disp(''Closed-loop poles:''); disp(pole(T));\n');
fprintf(fid, 'disp(''Run the Simulink model separately to compare time-domain behavior.'');\n');
fclose(fid);

disp('Built open_root_locus_from_model.m');
end
