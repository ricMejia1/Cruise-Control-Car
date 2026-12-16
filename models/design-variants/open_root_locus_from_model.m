% Open root-locus views for the linear cruise-control design model
s = tf('s');
K = rl_K;
tau = rl_tau;
G = K/(tau*s + 1);
figure; rlocus(G); grid on; title('Root Locus - P Only Plant');
figure; rlocus((s + rl_Ki/rl_Kp)*G/s); grid on; title('Root Locus - PI Shape');
C = rl_Kp + rl_Ki/s;
T = feedback(C*G, 1);
figure; step(T); grid on; title('Closed-Loop Step Response');
disp('Closed-loop poles:'); disp(pole(T));
disp('Run the Simulink model separately to compare time-domain behavior.');
