function build_modified_cruisecontrol_model()
% Builds a modified cruise-control Simulink model with
% PI control, saturation, minimum PWM logic, first-order plant,
% sampled encoder feedback, and optional feedback filtering.
%
% Output: modified_cruisecontrol.slx in the current folder.

model = 'modified_cruisecontrol';
if bdIsLoaded(model)
    close_system(model, 0);
end
if exist([model '.slx'], 'file')
    delete([model '.slx']);
end

new_system(model);
open_system(model);
set_param(model, 'Solver', 'ode45', 'StopTime', '10');

% Workspace parameters
assignin('base', 'cruise_setpoint', 1.0);      % rad/s
assignin('base', 'Kp_cc', 1.2);
assignin('base', 'Ki_cc', 0.20);
assignin('base', 'PWM_MAX_CC', 255);
assignin('base', 'PWM_MIN_CC', 30);
assignin('base', 'plant_K_cc', 1.0);
assignin('base', 'plant_tau_cc', 0.35);
assignin('base', 'encoder_Ts_cc', 0.40);
assignin('base', 'filter_tau_cc', 0.12);
assignin('base', 'dist_amp_cc', 0.0);         % set >0 to simulate load disturbance
assignin('base', 'dist_time_cc', 4.0);

% Block positions
x = 30; y = 80; dx = 110; dy = 70;

add_block('simulink/Sources/Step', [model '/Setpoint'], ...
    'Time', '0', 'Before', '0', 'After', 'cruise_setpoint', ...
    'Position', [x y x+40 y+30]);

add_block('simulink/Math Operations/Sum', [model '/Sum'], ...
    'Inputs', '+-', 'Position', [x+dx y x+dx+30 y+30]);

add_block('simulink/Math Operations/Gain', [model '/Kp'], ...
    'Gain', 'Kp_cc', 'Position', [x+2*dx y-45 x+2*dx+45 y-15]);
add_block('simulink/Continuous/Integrator', [model '/Integrator'], ...
    'Position', [x+2*dx y+20 x+2*dx+30 y+50]);
add_block('simulink/Math Operations/Gain', [model '/Ki'], ...
    'Gain', 'Ki_cc', 'Position', [x+3*dx y+15 x+3*dx+45 y+45]);
add_block('simulink/Math Operations/Sum', [model '/PI Sum'], ...
    'Inputs', '++', 'Position', [x+4*dx y x+4*dx+30 y+30]);

add_block('simulink/Discontinuities/Saturation', [model '/Saturation'], ...
    'UpperLimit', 'PWM_MAX_CC', 'LowerLimit', '0', ...
    'Position', [x+5*dx y x+5*dx+40 y+30]);

% Minimum PWM logic:
% u_floor = (u > 0) ? PWM_MIN_CC : 0
% y = (u >= PWM_MIN_CC) ? u : u_floor
add_block('simulink/Sources/Constant', [model '/PWM Min Const'], ...
    'Value', 'PWM_MIN_CC', 'Position', [x+5*dx y-70 x+5*dx+40 y-45]);
add_block('simulink/Sources/Constant', [model '/Zero Const'], ...
    'Value', '0', 'Position', [x+5*dx y+70 x+5*dx+40 y+95]);
add_block('simulink/Signal Routing/Switch', [model '/Switch Positive'], ...
    'Threshold', '0', 'Criteria', 'u2 > Threshold', ...
    'Position', [x+6*dx y+45 x+6*dx+40 y+95]);
add_block('simulink/Signal Routing/Switch', [model '/Switch Min PWM'], ...
    'Threshold', 'PWM_MIN_CC', 'Criteria', 'u2 >= Threshold', ...
    'Position', [x+7*dx y x+7*dx+40 y+50]);

add_block('simulink/Math Operations/Sum', [model '/Plant Input Sum'], ...
    'Inputs', '+-', 'Position', [x+8*dx y x+8*dx+30 y+30]);
add_block('simulink/Sources/Step', [model '/Disturbance'], ...
    'Time', 'dist_time_cc', 'Before', '0', 'After', 'dist_amp_cc', ...
    'Position', [x+7*dx y+90 x+7*dx+40 y+120]);

add_block('simulink/Continuous/Transfer Fcn', [model '/Plant'], ...
    'Numerator', '[plant_K_cc]', 'Denominator', '[plant_tau_cc 1]', ...
    'Position', [x+9*dx y x+9*dx+70 y+30]);

add_block('simulink/Discrete/Zero-Order Hold', [model '/Encoder ZOH'], ...
    'SampleTime', 'encoder_Ts_cc', 'Position', [x+10*dx y x+10*dx+50 y+30]);
add_block('simulink/Continuous/Transfer Fcn', [model '/Feedback Filter'], ...
    'Numerator', '[1]', 'Denominator', '[filter_tau_cc 1]', ...
    'Position', [x+11*dx y x+11*dx+70 y+30]);

add_block('simulink/Sinks/Scope', [model '/Scope'], ...
    'Position', [x+12*dx y-40 x+12*dx+30 y-10]);
add_block('simulink/Sinks/Scope', [model '/Measured Speed Scope'], ...
    'Position', [x+12*dx y+10 x+12*dx+30 y+40]);
add_block('simulink/Sinks/Scope', [model '/PWM Scope'], ...
    'Position', [x+8*dx y-50 x+8*dx+30 y-20]);

% To workspace for analysis
add_block('simulink/Sinks/To Workspace', [model '/ToWs_MeasuredSpeed'], ...
    'VariableName', 'cc_measured_speed', 'SaveFormat', 'StructureWithTime', ...
    'Position', [x+12*dx+60 y+10 x+12*dx+150 y+40]);
add_block('simulink/Sinks/To Workspace', [model '/ToWs_PWM'], ...
    'VariableName', 'cc_pwm_cmd', 'SaveFormat', 'StructureWithTime', ...
    'Position', [x+8*dx+60 y-50 x+8*dx+150 y-20]);

% Wiring
add_line(model, 'Setpoint/1', 'Sum/1');
add_line(model, 'Sum/1', 'Kp/1');
add_line(model, 'Sum/1', 'Integrator/1');
add_line(model, 'Kp/1', 'PI Sum/1');
add_line(model, 'Integrator/1', 'Ki/1');
add_line(model, 'Ki/1', 'PI Sum/2');
add_line(model, 'PI Sum/1', 'Saturation/1');

add_line(model, 'PWM Min Const/1', 'Switch Positive/1');
add_line(model, 'Saturation/1', 'Switch Positive/2');
add_line(model, 'Zero Const/1', 'Switch Positive/3');

add_line(model, 'Saturation/1', 'Switch Min PWM/1');
add_line(model, 'Saturation/1', 'Switch Min PWM/2');
add_line(model, 'Switch Positive/1', 'Switch Min PWM/3');

add_line(model, 'Switch Min PWM/1', 'Plant Input Sum/1');
add_line(model, 'Disturbance/1', 'Plant Input Sum/2');
add_line(model, 'Plant Input Sum/1', 'Plant/1');
add_line(model, 'Plant/1', 'Encoder ZOH/1');
add_line(model, 'Encoder ZOH/1', 'Feedback Filter/1');
add_line(model, 'Feedback Filter/1', 'Sum/2');

add_line(model, 'Switch Min PWM/1', 'PWM Scope/1');
add_line(model, 'Switch Min PWM/1', 'ToWs_PWM/1');
add_line(model, 'Feedback Filter/1', 'Scope/1');
add_line(model, 'Feedback Filter/1', 'Measured Speed Scope/1');
add_line(model, 'Feedback Filter/1', 'ToWs_MeasuredSpeed/1');

save_system(model, [model '.slx']);
open_system(model);
disp(['Built ' model '.slx']);
end
