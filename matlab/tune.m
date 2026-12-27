function [best, best_cost] = tune(cost, lo, hi, n_designs, n_rounds)
% TUNE  Find the design with the lowest cost (differential evolution).
%
%   best = tune(cost, lo, hi, n_designs, n_rounds)
%
% cost     function handle: takes an n-by-k matrix, one design per row, returns n costs
% lo, hi   1-by-k limits of the k settings
%
% Every controller in the study is tuned with this same routine and the same number of tries,
% so none of them wins by being tuned harder. The random numbers come from a fixed generator
% written out below, so MATLAB and Octave find the same answer every time.
    k = numel(lo);
    state = 20261227;
    [u, state] = uniform(n_designs, k, state);
    pop = lo + u .* (hi - lo);
    c = cost(pop);
    for round_no = 1:n_rounds
        [~, i_best] = min(c);
        [u, state] = uniform(n_designs, 2, state);
        a = pop(1 + floor(u(:, 1) * n_designs), :);
        b = pop(1 + floor(u(:, 2) * n_designs), :);
        trial = pop + 0.6 * (pop(i_best, :) - pop) + 0.6 * (a - b);
        [u, state] = uniform(n_designs, k, state);
        keep = u > 0.85;
        trial(keep) = pop(keep);
        trial = min(hi, max(lo, trial));
        c_trial = cost(trial);
        better = c_trial < c;
        pop(better, :) = trial(better, :);
        c(better) = c_trial(better);
    end
    [best_cost, i_best] = min(c);
    best = pop(i_best, :);
end

function [u, state] = uniform(n, k, state)
    u = zeros(n, k);
    for i = 1:n * k
        state = mod(48271 * state, 2147483647);
        u(i) = state / 2147483647;
    end
end
