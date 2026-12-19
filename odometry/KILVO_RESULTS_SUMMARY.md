# RSN KILVO Experimental Results

## LiDAR + IMU noise comparison — first 20 seconds
Clean: 3D ATE 0.2031 m
White noise without bias: 3D ATE 0.0741 m
White noise plus fixed IMU bias: 3D ATE 0.1240 m

## Clean 140-second sensor-fusion experiments
LiDAR + IMU: 3D ATE 0.169797 m (report: 0.1698 m)
LiDAR + IMU + RGB: 3D ATE 0.231879 m (report: 0.2319 m)
LiDAR + IMU + legs: 3D ATE 0.514877 m (report: 0.5149 m)
Full KILVO: 3D ATE 43.8764 m (diverged)

The 140-second values above were recomputed from the archived result bags with rigid SE(3) alignment to `/ground_truth/g1_lidar`.

All-sensor fusion instability remains unresolved.
The noise comparison is preliminary and limited to 20 seconds.
