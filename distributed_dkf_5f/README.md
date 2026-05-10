# distributed_dkf_5f

ROS1 package for distributed cooperative localization with one Leader and five Followers.

- Source node: `src/distributed_dkf_node.cpp`
- Full-neighbor launch: `launch/distributed_dkf_5f_full.launch`
- Chain-topology launch: `launch/distributed_dkf_5f_chain.launch`
- Usage notes: `config/README_usage.md`

This package is designed for VRPN/motion-capture based testing. Each follower runs an independent EKF/DKF-style node and publishes only its own pose estimate.


## Per-follower launch files

Use these files when each follower runs its own localization node:

```bash
roslaunch distributed_dkf_5f follower1_dkf.launch
roslaunch distributed_dkf_5f follower2_dkf.launch
roslaunch distributed_dkf_5f follower3_dkf.launch
roslaunch distributed_dkf_5f follower4_dkf.launch
roslaunch distributed_dkf_5f follower5_dkf.launch
```

`distributed_dkf_5f_full.launch` and `all_followers_by_include.launch` are intended for launching all five nodes from one computer. For distributed deployment, launch only the corresponding `followerN_dkf.launch` on each follower.
