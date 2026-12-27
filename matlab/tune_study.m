function tune_study(cases)
% TUNE_STUDY  Tune both controllers for each case and save data/tuned.csv.
%
% Both use the same routine and the same number of tries (1,200 each). A case takes about 25 minutes in
% Octave, so data/tuned.csv is kept with the study. tune_study(1) redoes one case.
    [names, o] = study_cases();
    if nargin < 1, cases = 1:numel(names); end
    path = fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'tuned.csv');
    header = 'case_number,controller,distance_m,setting_1,setting_2,setting_3,setting_4';
    lines = cell(1, 2 * numel(names));
    if exist(path, 'file')
        old = strsplit(strtrim(fileread(path)), sprintf('\n')); lines = old(2:end);
    end
    for i = cases
        [f, h] = tune_case(i);
        lines{2*i - 1} = sprintf('%d,fixed,%.3f,%.6g,%.6g,0,0', i, tyre_model('fixed', f, 0.002, o{i}).dist, f);
        lines{2*i} = sprintf('%d,heat,%.3f,%.6g,%.6g,%.6g,%.6g', i, tyre_model('heat', h, 0.002, o{i}).dist, h);
        fprintf('%s\n%s\n', lines{2*i - 1}, lines{2*i});
    end
    fid = fopen(path, 'w'); fprintf(fid, '%s\n', header, lines{:}); fclose(fid);
end
