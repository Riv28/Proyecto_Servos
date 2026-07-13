% test_real_data.m
fid = fopen('datos_reales.txt', 'r');
if fid == -1
    error('Could not open datos_reales.txt');
end
content = fread(fid, '*char')';
fclose(fid);

pattern = 'WP:\s*(\d+)/(\d+)\s*\|\s*Err1:\s*([-\d.]+)\s*\|\s*Err2:\s*([-\d.]+)\s*\|\s*PWM1:\s*([-\d.]+)\s*\|\s*PWM2:\s*([-\d.]+)\s*\|\s*ANG1\s*:\s*([-\d.]+)\s*\|\s*ANG2\s*:\s*([-\d.]+)';
tokens = regexp(content, pattern, 'tokens');

if isempty(tokens)
    fprintf('Could not parse any tokens from datos_reales.txt\n');
else
    n_samples = length(tokens);
    ang1 = zeros(n_samples, 1);
    ang2 = zeros(n_samples, 1);
    for idx = 1:n_samples
        val = str2double(tokens{idx});
        ang1(idx) = val(7);
        ang2(idx) = val(8);
    end
    
    l1 = 0.195;
    l2 = 0.26;
    x = l1 * cos(ang1 * pi/180) + l2 * cos((ang1 + ang2) * pi/180);
    y = l1 * sin(ang1 * pi/180) + l2 * sin((ang1 + ang2) * pi/180);
    
    fprintf('Loaded %d real samples.\n', n_samples);
    fprintf('Min real x: %.4f\n', min(x));
    fprintf('Min real y: %.4f\n', min(y));
    fprintf('Any real y < 0? %d\n', any(y < -1e-5));
end
