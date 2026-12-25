function a = angle(q)
%ANGLE Total rotation angle of unit quaternions (rad, 0 to pi).
a = 2 * acos(min(abs(q(:, 1)), 1));
end
