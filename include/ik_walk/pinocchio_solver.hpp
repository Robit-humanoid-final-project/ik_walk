#pragma once

namespace ik_walk_pinocchio {
// Right then left, mm and degrees. Output is left then right in radians.
bool solve(double xr, double yr, double zr, double yaw_r,
           double xl, double yl, double zl, double yaw_l,
           double roll_r, double roll_l, double (&angles)[12]);
}
