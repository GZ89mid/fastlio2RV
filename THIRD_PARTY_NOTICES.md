# Sources and third-party notices

fastlio2RV extracts the ROS 2 LiDAR and IMU odometry front end from a modified
working copy of [FASTLIO2_SAM_LC](https://github.com/liangheming/FASTLIO2_SAM_LC)
based on commit `b0dd063`. The ROS 2 port, sensor profiles and K3 changes are
subsequent modifications. The source project's [MIT notice](LICENSE) is retained.

- Files under `include/IKFoM_toolkit` retain their own copyright, redistribution
  conditions and disclaimers. Keep the notices with redistributed copies.
- The incremental tree in `include/ikd-Tree` was carried over from that working
  copy and modified for K3. The upstream implementation is associated with
  [ikd-Tree](https://github.com/hku-mars/ikd-Tree). The imported files contain no
  separate license grant from this project. Check the applicable upstream terms
  when redistributing or integrating these components.
- ROS 2, Eigen, PCL, OpenMP, optional Livox messages and the SpacemiT SpeRT
  runtime are external dependencies. Install them separately under their own terms.

The K3 scheduler is included for local odometry. No graph optimizer, loop closure
implementation, ROS recordings, vendor runtime binaries or generated point maps
are distributed in this repository.
