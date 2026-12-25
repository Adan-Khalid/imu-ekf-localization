function r = rmse(e)
%RMSE Root mean square of each column, ignoring NaN.
r = sqrt(mean(e.^2, 1, 'omitnan'));
end
