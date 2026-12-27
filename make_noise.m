function dW = make_noise(seed, K, M, Ts)
% MAKE_NOISE  Generate reproducible Wiener increments dW ~ N(0, Ts).
%   dW = make_noise(seed, K, M, Ts) returns K x M matrix.
%   Uses Threefry with Substream = run_index so results are parfor-invariant.

dW = zeros(K, M);
sqrt_Ts = sqrt(Ts);
for run_idx = 1:M
    s = RandStream('Threefry', 'Seed', seed);
    s.Substream = run_idx;
    dW(:, run_idx) = sqrt_Ts * randn(s, K, 1);
end
end
