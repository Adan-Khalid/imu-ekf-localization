function e2 = nees(err, P)
%NEES Normalised estimation error squared, one value per sample.
%   E2 = fuse.eval.nees(ERR, P) for errors ERR (N-by-n, truth minus
%   estimate) and covariances P (n-by-n-by-N): e2(k) = err(k,:) P(:,:,k)^-1
%   err(k,:)'. For a consistent filter, e2(k) is chi-square with n degrees
%   of freedom, so its mean is n.
m = size(err, 1);
e2 = zeros(m, 1);
for k = 1:m
    e = err(k, :)';
    e2(k) = e' * (P(:, :, k) \ e);
end
end
