function [names, o] = study_cases()
% STUDY_CASES  The tyre as assumed, and the same tyre without the two curves that have no source.
    names = {'as assumed'; 'without the grip loss above 142 C'; 'without the surface damage above 132 C'; 'without either'};
    o = {struct(); struct('cliff', 0); struct('wear', 0); struct('cliff', 0, 'wear', 0)};
end
