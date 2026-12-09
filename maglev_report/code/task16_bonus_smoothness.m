%% BONUS Task 16 - smoothness comparison: PID vs observer-based state feedback
clear; clc; close all;

col_pid = [0.85 0.33 0.10];   % orange
col_sf  = [0.00 0.45 0.74];   % blue

load('maglev_model.mat');  load('controllers.mat');  load('statefeedback.mat');
plant_ss = ss(A, B, C, D);
u0 = [p.u1_0, p.u2_0];

dt = 5e-4;  t = (0:dt:0.6)';  n_t = numel(t);
ref = 0.5*ones(n_t, 1);                      % 0.5 cm step on both magnets
rng(0);  noise = 0.01*randn(n_t, 2);         % 0.01 cm sensor noise, same for both designs

%% PID loop 
ctrl_diagonal  = append(magnet1_ctrl, magnet2_ctrl);
prefilter_both = append(prefilter, prefilter);
pid_ref_to_y = feedback(plant_ss*ctrl_diagonal, eye(2)) * prefilter_both;
pid_n_to_y   = feedback(plant_ss*ctrl_diagonal, eye(2));
pid_ref_to_u = feedback(ctrl_diagonal, plant_ss) * prefilter_both;
pid_n_to_u   = feedback(ctrl_diagonal, plant_ss);

%% Observer-based state feedback on the full plant (full-order observer, poles -35/-40)
obs_poles = [-35 -40];
stiffness = [p.P, p.Q];
L_magnet  = cell(1, 2);
for i = 1:2
    Am = [0 1; -stiffness(i) 0];  Cm = [1 0];
    L_magnet{i} = acker(Am', Cm', obs_poles)';
end
L_full = blkdiag(L_magnet{1}, L_magnet{2});          % 4x2

% States [x; x_hat], inputs [r; n], outputs [y; delta_u]
Acl = [A,        -B*K_full;
       L_full*C,  A - B*K_full - L_full*C];
Bcl = [B*N_full, zeros(4,2);
       B*N_full, L_full];
Ccl = [C,          zeros(2,4);
       zeros(2,4), -K_full];
Dcl = [zeros(2,4);
       N_full, zeros(2,2)];
sf_loop = ss(Acl, Bcl, Ccl, Dcl);

%% Simulate both scenarios, plot, and collect metrics
scenarios = {'clean', 'noisy'};
designs   = {'PID', 'State feedback'};
design = strings(8,1);  scenario = strings(8,1);  magnet = zeros(8,1);
peak_du = zeros(8,1);  peak_slew = zeros(8,1);  total_variation = zeros(8,1);
rms_du  = zeros(8,1);  peak_accel_g = zeros(8,1);
row = 0;

for sc = 1:2
    n_in = noise * (sc == 2);                        % zero noise in the clean case

    % PID: noise enters at the measurement, so it acts like a reference with the sign flipped
    y_pid  = lsim(pid_ref_to_y, [ref ref], t) - lsim(pid_n_to_y, n_in, t);
    du_pid = lsim(pid_ref_to_u, [ref ref], t) - lsim(pid_n_to_u, n_in, t);

    out_sf = lsim(sf_loop, [ref ref n_in], t);
    y_sf = out_sf(:, 1:2);  du_sf = out_sf(:, 3:4);

    acc_pid = accel_g(y_pid, du_pid, A, B);
    acc_sf  = accel_g(y_sf,  du_sf,  A, B);

    % Figure: position, acceleration, effort (one column per magnet)
    fig = figure;  tl = tiledlayout(3, 2, 'TileSpacing', 'compact');
    for i = 1:2
        nexttile(i);
        plot(t, ref, 'k--');  hold on;
        plot(t, y_pid(:,i), 'Color', col_pid);
        plot(t, y_sf(:,i),  'Color', col_sf);  hold off;  grid on;
        title(sprintf('Magnet %d position [cm]', i));
        if i == 1, legend('Reference', 'PID', 'State feedback', 'Location', 'best'); end

        nexttile(i + 2);
        plot(t, acc_pid(:,i), 'Color', [col_pid 0.45], 'LineWidth', 0.5);  hold on;   % 4th value = transparency
        plot(t, acc_sf(:,i),  'Color', col_sf, 'LineWidth', 2);              hold off;
        title(sprintf('Magnet %d acceleration [g]', i));

        nexttile(i + 4);
        plot(t, du_pid(:,i)/u0(i), 'Color', col_pid);  hold on;
        plot(t, du_sf(:,i)/u0(i),  'Color', col_sf);   hold off;  grid on;
        title(sprintf('Coil %d effort, \\delta u / u_0', i));  xlabel('Time [s]');
    end
    title(tl, ['PID vs state feedback: ' scenarios{sc} ' step']);
    exportgraphics(fig, ['fig_t16_smoothness_' scenarios{sc} '.pdf'], 'ContentType', 'vector');

    % Metrics (effort normalized by u0)
    du_all = {du_pid, du_sf};  acc_all = {acc_pid, acc_sf};
    for d = 1:2
        for i = 1:2
            row = row + 1;
            du = du_all{d}(:, i) / u0(i);
            design(row) = designs{d};  scenario(row) = scenarios{sc};  magnet(row) = i;
            peak_du(row)         = max(abs(du));
            peak_slew(row)       = max(abs(diff(du))) / dt;    % [u0 per second]
            total_variation(row) = sum(abs(diff(du)));
            rms_du(row)          = sqrt(mean(du.^2));
            peak_accel_g(row)    = max(abs(acc_all{d}(:, i)));
        end
    end
end

smoothness = table(design, scenario, magnet, peak_du, peak_slew, ...
                   total_variation, rms_du, peak_accel_g);
disp(smoothness)

%% Summary bar chart (mean of both magnets, log scale)
metrics = {'peak_du', 'rms_du', 'peak_accel_g'};
labels  = {'Peak effort (\times u_0)', 'RMS effort (\times u_0)', 'Peak accel. (g)'};
fig = figure;  tiledlayout(1, 2, 'TileSpacing', 'compact');
for sc = ["clean", "noisy"]
    nexttile;
    vals = zeros(numel(metrics), 2);
    for m = 1:numel(metrics)
        vals(m,1) = mean(smoothness.(metrics{m})(smoothness.design == "PID"            & smoothness.scenario == sc));
        vals(m,2) = mean(smoothness.(metrics{m})(smoothness.design == "State feedback" & smoothness.scenario == sc));
    end
    b = bar(vals);  b(1).FaceColor = col_pid;  b(2).FaceColor = col_sf;
    set(gca, 'YScale', 'log', 'XTickLabel', labels);  grid on;
    title(sc + " step");
end
legend('PID', 'State feedback', 'Location', 'northwest');
exportgraphics(fig, 'fig_t16_smoothness_summary.pdf', 'ContentType', 'vector');

% local function (DONT MOVE) 
function acc_g = accel_g(y, du, A, B)
    % Rows 2 and 4 of the plant: y1dd = -P*y1 + R*y2 + b2*u1, y2dd = R*y1 - Q*y2 + b4*u2
    acc_g = [A(2,1)*y(:,1) + A(2,3)*y(:,2) + B(2,1)*du(:,1), ...
             A(4,1)*y(:,1) + A(4,3)*y(:,2) + B(4,2)*du(:,2)] / 981;   % cm/s^2 -> g
end