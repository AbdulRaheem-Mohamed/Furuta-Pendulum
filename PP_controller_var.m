

%% 1. Plant State-Space Matrices (x = [theta_m; dtheta_m; theta_p; dtheta_p])
A = [0,  1.0000,    0,        0;
     0,  -10.6783,      -263.6696,   0.0019;
     0,  0,         0,      1.0000;
     0,  9.2380,       390.0538,   -0.0029];

B = 1e4 * [ 0;
            5.0370;
            0;
           -4.3575];

C = [1,  0,  0,   0;
     0,  1,  0,   0;
     0,  0,  1,   0;
     0,  0,  0,   1];

D = [0;  0;  0;  0];

sys = ss(A, B, C, D);

E = eig(A);

Wc = ctrb(A, B);
rank(Wc)        % 4 -> controllable
det(Wc)         % nonzero
cond(Wc)        % large because of the 1e4 scaling in B, so don't read much into it

p = [-7+7j, -7-7j, -25, -30];
K = place(A, B, p)

                   

%% Closed-loop simulation
K   = place(A, B, p);
Acl = A - B*K;
sys_cl = ss(Acl, zeros(4,1), C, D);
t  = 0:0.001:3;

%% Case 1: pendulum starts 0.1 rad off upright (regulation)
x0 = [0; 0; 0.1; 0];
[y, t] = initial(sys_cl, x0, t);
u  = -(y*K');                       % C = I, so y = x

th = y(:,3);                        % pendulum deviation (rad)
tm = y(:,1);                        % arm angle (rad)

% Pendulum: overshoot = swing past zero, relative to the initial offset
OS_p = -min(th)/x0(3)*100;
idx  = find(abs(th) > 0.02*abs(x0(3)), 1, 'last');
Ts_p = t(idx+1);

% Arm: peak excursion and settling to within 2% of that peak
[tm_pk, ipk] = max(abs(tm));
idx  = find(abs(tm) > 0.02*tm_pk, 1, 'last');
Ts_m = t(idx+1);

fprintf('Pendulum: OS = %.1f %%, Ts(2%%) = %.3f s\n', OS_p, Ts_p);
fprintf('Arm:      peak = %.3f rad at %.3f s, Ts(2%%) = %.3f s\n', tm_pk, t(ipk), Ts_m);
fprintf('Peak |u| = %.4f\n', max(abs(u)));

figure;
subplot(3,1,1); plot(t, th); yline(0.02*x0(3),'--'); yline(-0.02*x0(3),'--');
ylabel('\alpha (rad)'); grid on; title('Pendulum deviation from upright');
subplot(3,1,2); plot(t, tm); ylabel('\theta_m (rad)'); grid on;
subplot(3,1,3); plot(t, u);  ylabel('u'); xlabel('t (s)'); grid on;

%% Case 2: step on the arm angle (reference tracking)
r  = 0.5;                           % rad
Bcl = B*K(1);                       % reference enters through the theta_m gain
sys_r = ss(Acl, Bcl, C, zeros(4,1));
[ys, ts_] = step(sys_r*r, t);
S = stepinfo(ys(:,1), ts_, r, 'SettlingTimeThreshold', 0.02);
fprintf('Arm step: OS = %.1f %%, Ts = %.3f s\n', S.Overshoot, S.SettlingTime);

figure; plot(ts_, ys(:,[1 3])); legend('\theta_m','\alpha'); grid on

