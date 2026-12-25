function q = from_acc_mag(acc, mag)
%FROM_ACC_MAG Orientation from one gravity and one magnetic field sample.
%   Q = fuse.quat.from_acc_mag(ACC, MAG) returns the sensor-to-earth
%   quaternion in the east-north-up frame. ACC is the specific force at rest
%   (points up), MAG the magnetic field, both 1-by-3 in the sensor frame.
up = acc(:)' / norm(acc);
east = cross(mag(:)', up);
east = east / norm(east);
north = cross(up, east);
q = fuse.quat.from_rotm([east; north; up]);
end
