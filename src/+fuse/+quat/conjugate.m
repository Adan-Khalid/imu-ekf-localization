function q = conjugate(q)
%CONJUGATE Conjugate (inverse of a unit quaternion), scalar first.
q(:, 2:4) = -q(:, 2:4);
end
