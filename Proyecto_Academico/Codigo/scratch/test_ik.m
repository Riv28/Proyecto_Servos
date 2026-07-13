% test_ik.m
load('parametros_proyecto_2R_v3.mat');
l1 = robot_params.l1;
l2 = robot_params.l2;

x_ref = l1*cos(waypoints(:,1)) + l2*cos(waypoints(:,1)+waypoints(:,2));
y_ref = l1*sin(waypoints(:,1)) + l2*sin(waypoints(:,1)+waypoints(:,2));

fprintf('Min x_ref: %.4f\n', min(x_ref));
fprintf('Min y_ref: %.4f\n', min(y_ref));
fprintf('Any y_ref < 0? %d\n', any(y_ref < -1e-5));
