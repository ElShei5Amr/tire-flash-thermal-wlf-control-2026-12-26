function run_study()
% RUN_STUDY  Does limiting slip by tyre surface temperature beat a well-chosen fixed slip target?
%
% Uses the tuned settings in data/tuned.csv (made by tune_study.m) and writes data/results.csv,
% data/slip_sweep.csv and data/checks.csv. About 2 minutes in Octave.
    data = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
    names = study_cases();
    lines = strsplit(strtrim(fileread(fullfile(data, 'tuned.csv'))), sprintf('\n'));
    s = zeros(8, 4);
    for i = 1:8, p = strsplit(strtrim(lines{i + 1}), ','); s(i, :) = str2double(p(4:7)); end

    % all cases and the sweep of fixed slip targets go into one run per controller
    slip = (0.02:0.005:0.14)'; m = numel(slip);
    cliff = [1 0 1 0]'; wear = [1 1 0 0]';                            % the order of study_cases.m
    fixed = [s(1:2:7, 1:2); slip, 20000 + 0 * slip]; heat = s(2:2:8, :);
    of = struct('cliff', [cliff; ones(m, 1)], 'wear', [wear; ones(m, 1)]); oh = struct('cliff', cliff, 'wear', wear);
    f = tyre_model('fixed', fixed, 0.001, of);           h = tyre_model('heat', heat, 0.001, oh);
    f2 = tyre_model('fixed', fixed(1:4, :), 0.002, oh);  h2 = tyre_model('heat', heat, 0.002, oh);
    gain = 100 * (h.dist ./ f.dist(1:4) - 1); gain2 = 100 * (h2.dist ./ f2.dist - 1);

    out = fopen(fullfile(data, 'results.csv'), 'w');
    fprintf(out, ['case,fixed_m,heat_m,gain_pct,fixed_slip_target_pct,fixed_mean_slip_pct,heat_mean_slip_pct,' ...
                  'fixed_surface_C,heat_surface_C,fixed_damage_pct,heat_damage_pct,fixed_end_kmh,heat_end_kmh\n']);
    chk = fopen(fullfile(data, 'checks.csv'), 'w');
    fprintf(chk, 'case,fixed_2ms_m,fixed_1ms_m,heat_2ms_m,heat_1ms_m,gain_2ms_pct,gain_1ms_pct\n');
    fprintf('%-42s %10s %12s %8s\n', 'eight corner exits', 'fixed', 'heat-aware', 'gain');
    for i = 1:4
        fprintf(out, '%s,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n', names{i}, f.dist(i), ...
            h.dist(i), gain(i), 100 * fixed(i, 1), 100 * f.slip(i), 100 * h.slip(i), f.t_surface(i), h.t_surface(i), ...
            100 * f.damage(i), 100 * h.damage(i), f.end_speed(i), h.end_speed(i));
        fprintf(chk, '%s,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f\n', names{i}, f2.dist(i), f.dist(i), h2.dist(i), h.dist(i), gain2(i), gain(i));
        fprintf('%-42s %8.1f m %10.1f m %6.2f %%\n', names{i}, f.dist(i), h.dist(i), gain(i));
    end
    fclose(out); fclose(chk);

    j = 4 + (1:m);
    fid = fopen(fullfile(data, 'slip_sweep.csv'), 'w');
    fprintf(fid, 'slip_target_pct,distance_m,surface_C,damage_pct\n');
    fprintf(fid, '%.1f,%.1f,%.1f,%.1f\n', [100 * slip, f.dist(j), f.t_surface(j), 100 * f.damage(j)]');
    fclose(fid);
end
