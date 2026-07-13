% check_velocities.m
load('parametros_proyecto_2R_v3.mat');
t_trans = 10.0;
dt = 0.02;
N_trans = round(t_trans / dt);

% We load from setup_proyecto_2R_v2.m results (which is in waypoints and timePoints)
q1 = waypoints(:, 1);
q2 = waypoints(:, 2);

% Calculate numerical derivatives
t = timePoints;
dt_vec = gradient(t);
q1_dot = gradient(q1) ./ dt_vec;
q2_dot = gradient(q2) ./ dt_vec;

fprintf('Max q1_dot during transition: %.4f rad/s (%.2f deg/s)\n', max(abs(q1_dot(1:N_trans))), max(abs(q1_dot(1:N_trans)))*180/pi);
fprintf('Max q2_dot during transition: %.4f rad/s (%.2f deg/s)\n', max(abs(q2_dot(1:N_trans))), max(abs(q2_dot(1:N_trans)))*180/pi);

% Print the first 10 values
for i = 1:10
    fprintf('i=%d: q1=%.2f deg, q2=%.2f deg, q1_dot=%.2f deg/s, q2_dot=%.2f deg/s\n', ...
        i, q1(i)*180/pi, q2(i)*180/pi, q1_dot(i)*180/pi, q2_dot(i)*180/pi);
end
