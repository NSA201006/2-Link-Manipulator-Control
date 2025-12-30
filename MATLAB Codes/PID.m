clear;

m1 = 5;     
m2 = 3;     
l1 = 0.25;  
l2 = 0.15;  
g = 9.81;   

kp_val = 100;   %% 100
ki_val = 50;   %% 18
kd_val = 20;   %% 22
Kp = kp_val * eye(2);
Ki = ki_val * eye(2);
Kd = kd_val * eye(2);

q_desired = [0; 0];     
q0 = [0.2; 0.15];       
q_dot0 = [0; 0];      
e_int0 = [0; 0];      
x0 = [q0; q_dot0; e_int0]; 
t_span = [0 15];      

[t, x] = ode15s(@(t,x) manipulator_pid(t, x, q_desired, Kp, Ki, Kd, m1, m2, l1, l2, g), t_span, x0);

q_hist = x(:, 1:2);
q_dot_hist = x(:, 3:4);
e_int_hist = x(:, 5:6);

tau_hist = zeros(length(t), 2);
for i = 1:length(t)
    e = q_desired - q_hist(i, :)';
    e_dot = -q_dot_hist(i, :)';
    q1 = q_hist(i, 1);
    q2 = q_hist(i, 2);
    G1 = (m1 + m2) * g * l1 * cos(q1) + m2 * g * l2 * cos(q1 + q2);
    G2 = m2 * g * l2 * cos(q1 + q2);
    G = [G1; G2];
    tau_vec = Kp * e + Ki * e_int_hist(i, :)' + Kd * e_dot + G;
    tau_hist(i, :) = tau_vec';
end

figure('Name', 'Joint Trajectories');
plot(t, q_hist(:, 1), 'b-', 'LineWidth', 2); hold on;
plot(t, q_hist(:, 2), 'r--', 'LineWidth', 2);
title('Joint Angle Trajectories vs. Time'); xlabel('Time (s)'); ylabel('Joint Angle (rad)');
legend('q_1(t)', 'q_2(t)'); grid on; set(gca, 'FontSize', 12);

figure('Name', 'Control Torques');
plot(t, tau_hist(:, 1), 'b-', 'LineWidth', 2); hold on;
plot(t, tau_hist(:, 2), 'r--', 'LineWidth', 2);
title('Control Torques vs. Time'); xlabel('Time (s)'); ylabel('Torque (N·m)');
legend('\tau_1(t)', '\tau_2(t)'); grid on; set(gca, 'FontSize', 12);

fprintf('\n==================== Performance Metrics (Manual) ====================\n');

resp1 = q_hist(:,1);
step_mag1 = abs(q_desired(1) - q0(1));
ss_error1 = q_desired(1) - resp1(end);
peak_val1 = min(resp1); 
overshoot_mag1 = abs(peak_val1 - q_desired(1));
percent_overshoot1 = (overshoot_mag1 / step_mag1) * 100;
peak_idx1 = find(resp1 == peak_val1, 1);
peak_time1 = t(peak_idx1);
tolerance1 = 0.02 * step_mag1;
outside_band_idx1 = find(abs(resp1 - q_desired(1)) > tolerance1, 1, 'last');
if isempty(outside_band_idx1), settling_time1 = t(1); else, settling_time1 = t(outside_band_idx1); end
level_10_1 = q0(1) - 0.1 * step_mag1;
level_90_1 = q0(1) - 0.9 * step_mag1;
t10_idx1 = find(resp1 <= level_10_1, 1, 'first');
t90_idx1 = find(resp1 <= level_90_1, 1, 'first');
if isempty(t10_idx1) || isempty(t90_idx1), rise_time1 = NaN; else, rise_time1 = t(t90_idx1) - t(t10_idx1); end

resp2 = q_hist(:,2);
step_mag2 = abs(q_desired(2) - q0(2));
ss_error2 = q_desired(2) - resp2(end);
peak_val2 = min(resp2); 
overshoot_mag2 = abs(peak_val2 - q_desired(2));
percent_overshoot2 = (overshoot_mag2 / step_mag2) * 100;
peak_idx2 = find(resp2 == peak_val2, 1);
peak_time2 = t(peak_idx2);
tolerance2 = 0.02 * step_mag2;
outside_band_idx2 = find(abs(resp2 - q_desired(2)) > tolerance2, 1, 'last');
if isempty(outside_band_idx2), settling_time2 = t(1); else, settling_time2 = t(outside_band_idx2); end
level_10_2 = q0(2) - 0.1 * step_mag2;
level_90_2 = q0(2) - 0.9 * step_mag2;
t10_idx2 = find(resp2 <= level_10_2, 1, 'first');
t90_idx2 = find(resp2 <= level_90_2, 1, 'first');
if isempty(t10_idx2) || isempty(t90_idx2), rise_time2 = NaN; else, rise_time2 = t(t90_idx2) - t(t10_idx2); end

fprintf('| Metric                 | Joint 1 (q1)    | Joint 2 (q2)    |\n');
fprintf('-------------------------------------------------------------\n');
fprintf('| Rise Time (s)          | %-15.4f | %-15.4f |\n', rise_time1, rise_time2);
fprintf('| Settling Time (s) (2%%)  | %-15.4f | %-15.4f |\n', settling_time1, settling_time2);
fprintf('| Peak Time (s)          | %-15.4f | %-15.4f |\n', peak_time1, peak_time2);
fprintf('| Overshoot (%%)          | %-15.4f | %-15.4f |\n', percent_overshoot1, percent_overshoot2);
fprintf('| Steady-State Error (rad) | %-15.4e | %-15.4e |\n', ss_error1, ss_error2);
fprintf('========================================================================\n');

function dxdt = manipulator_pid(t, x, q_desired, Kp, Ki, Kd, m1, m2, l1, l2, g)
    q = x(1:2); q_dot = x(3:4); e_int = x(5:6);
    e = q_desired - q; e_dot = -q_dot; 
    q1 = q(1); q2 = q(2);
    M11 = (m1 + m2) * l1^2 + m2 * l2^2 + 2 * m2 * l1 * l2 * cos(q2);
    M12 = m2 * l2^2 + m2 * l1 * l2 * cos(q2); M21 = M12; M22 = m2 * l2^2;
    M = [M11, M12; M21, M22];
    C1 = -m2 * l1 * l2 * sin(q2) * (2 * q_dot(1) * q_dot(2) + q_dot(2)^2);
    C2 = m2 * l1 * l2 * sin(q2) * q_dot(1)^2; C = [C1; C2];
    G1 = (m1 + m2) * g * l1 * cos(q1) + m2 * g * l2 * cos(q1 + q2);
    G2 = m2 * g * l2 * cos(q1 + q2); G = [G1; G2];
    tau = Kp * e + Ki * e_int + Kd * e_dot + G;
    q_ddot = M \ (tau - C - G);
    dxdt = [q_dot; q_ddot; e];
end