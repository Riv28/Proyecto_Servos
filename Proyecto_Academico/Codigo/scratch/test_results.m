% test_results.m
load('resultados_simulacion_v5.mat');
fprintf('Min y_ee in simulation: %.4f\n', min(y_ee));
fprintf('Any y_ee < 0? %d\n', any(y_ee < -1e-5));
