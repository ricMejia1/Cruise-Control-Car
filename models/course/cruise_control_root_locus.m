%% Cruise Control PI Tuning + Root Locus
% Ricardo Mejia project helper script
% This script does three things:
% 1) Builds the simplified linear plant used for control design
% 2) Shows a root locus for P-only intuition
% 3) Builds a PI controller, checks closed-loop poles, and plots the step response
%
% IMPORTANT:
% Root locus is valid for the LINEAR plant only.
% Your real hardware also has:
%   - PWM saturation
%   - minimum usable PWM / deadband
%   - sampled encoder measurement
%   - friction / stiction
% So use root locus to justify the design idea, and use Simulink / hardware
% tuning for the final gain values.

clear; clc; close all;

%% -------------------- 1) Plant model --------------------
% From the report: first-order motor / drivetrain approximation
% G(s) = K / (tau*s + 1)
%
% Start with report-based values if known. Otherwise tune these so the
% open-loop response roughly matches hardware.

Kplant = 1.0;      % DC gain (adjust if needed)
tau    = 0.40;     % time constant in seconds (adjust if needed)

s = tf('s');
G = Kplant/(tau*s + 1);

fprintf('Plant G(s) = %s\n', evalc('G'));

%% -------------------- 2) Root locus idea graph --------------------
% Use P-only first so the root locus is easy to interpret.
% This gives the lecture-slide style design picture.

figure('Name','Root Locus - P Only');
rlocus(G);
grid on;
title('Root Locus of Simplified Cruise-Control Plant (P-only intuition)');

%% -------------------- 3) PI controller --------------------
% Final hardware-friendly gains from tuning direction
% You can change these and rerun.
Kp = 1.2;
Ki = 0.20;
Cpi = Kp + Ki/s;

L = Cpi*G;                % open-loop with PI
T = feedback(L,1);        % closed-loop transfer function

fprintf('PI Controller C(s) = Kp + Ki/s with Kp = %.4f, Ki = %.4f\n', Kp, Ki);
fprintf('Open-loop L(s) = C(s)G(s):\n%s\n', evalc('L'));
fprintf('Closed-loop T(s) = L/(1+L):\n%s\n', evalc('T'));

%% Closed-loop poles
poles_CL = pole(T);
disp('Closed-loop poles:');
disp(poles_CL);

stable_flag = all(real(poles_CL) < 0);
if stable_flag
    fprintf('Closed-loop linear model is STABLE (all poles in LHP).\n');
else
    fprintf('Closed-loop linear model is NOT stable. Retune gains.\n');
end

%% -------------------- 4) PI root locus / zero effect --------------------
% This root locus shows the effect of adding the PI zero.
% We parameterize the controller as C(s) = K*(s+z)/s, where z = Ki/Kp.

z = Ki/Kp;
Lshape = ((s + z)/s)*G;

figure('Name','Root Locus - PI Shape');
rlocus(Lshape);
grid on;
title(sprintf('Root Locus with PI Structure, zero at s = -%.4f', z));

%% -------------------- 5) Step response --------------------
figure('Name','Closed-Loop Step Response');
step(T, 8);
grid on;
title('Closed-Loop Step Response of Linear PI Cruise-Control Model');

info = stepinfo(T);
disp('Step response info:');
disp(info);

%% -------------------- 6) Gain sweep helper --------------------
% Optional quick sweep around your current gains.
Kp_list = [0.8 1.0 1.2 1.5 2.0];
Ki_list = [0.05 0.10 0.15 0.20 0.30];

fprintf('\nQuick stability scan:\n');
fprintf('   Kp       Ki      Stable?      Dominant Pole\n');
fprintf('-----------------------------------------------\n');
for kp = Kp_list
    for ki = Ki_list
        Ctest = kp + ki/s;
        Ttest = feedback(Ctest*G,1);
        ptest = pole(Ttest);
        is_stable = all(real(ptest) < 0);
        [~,idx] = max(real(ptest));
        domPole = ptest(idx);
        fprintf('%6.2f   %6.2f      %5d        %8.4f%+8.4fj\n', ...
            kp, ki, is_stable, real(domPole), imag(domPole));
    end
end

%% -------------------- 7) Notes for your report --------------------
% Suggested writeup idea:
% "A simplified first-order plant was used for initial controller design.
% Root locus was used to visualize pole movement and verify the closed-loop
% stability trend. A PI controller was then selected to reduce steady-state
% speed error. Final hardware tuning differed from the ideal linear model
% because the real system included actuator deadband, minimum usable PWM,
% and sampled encoder feedback."

