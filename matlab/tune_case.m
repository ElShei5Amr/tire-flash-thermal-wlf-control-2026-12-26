function [fixed_best, heat_best] = tune_case(i)
% TUNE_CASE  Tune both controllers for one case, with the same routine and the same number of tries.
% The heat-aware controller may also ask for a slip target as high as the ordinary one can.
    [~, o] = study_cases(); o = o{i};
    fixed_best = tune(@(d) -tyre_model('fixed', d, 0.002, o).dist, [0.01 1000], [0.20 20000], 40, 30);
    heat_best = tune(@(d) -tyre_model('heat', d, 0.002, o).dist, ...
        [0.005 0.2 0.5 1000], [0.10 3.0 2.0 20000], 40, 30);
end
