function q = unit(q)
%UNIT Scale each quaternion row to unit length.
q = q ./ sqrt(sum(q.^2, 2));
end
