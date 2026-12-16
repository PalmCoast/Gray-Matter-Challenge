"""Put one scan into the hangar coordinate system.

The robot only roughly knows where it stopped, so the scan lands a few cm off.
Most of a scan is walls, floor and roof, which we already know. ICP (Iterative
Closest Point) nudges the scan until those hangar parts line up with the known
empty hangar. The correction it finds is then applied to the whole scan.
"""
import numpy as np
import open3d as o3d


def pose_matrix(position, yaw_deg):
    """4x4 transform: rotate by yaw around Z, then move to position."""
    yaw = np.deg2rad(yaw_deg)
    T = np.eye(4)
    T[:3, :3] = [[np.cos(yaw), -np.sin(yaw), 0],
                 [np.sin(yaw), np.cos(yaw), 0],
                 [0, 0, 1]]
    T[:3, 3] = position
    return T


def to_world(points_local, believed_position, believed_yaw_deg):
    """Place scanner-frame points into the hangar using the pose the robot BELIEVES."""
    T = pose_matrix(believed_position, believed_yaw_deg)
    return np.asarray(points_local) @ T[:3, :3].T + T[:3, 3]


def align_to_hangar(points_world, hangar_map, hangar_band_m=0.15):
    """Return (correction transform, ICP fitness)."""
    dist = hangar_map.distance_to_hangar(points_world)
    # Only points close to a hangar surface are used for lining up. Points on the
    # object are NOT on the hangar, and would drag the fit the wrong way.
    on_hangar = points_world[dist < hangar_band_m]

    source = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(on_hangar))
    source = source.voxel_down_sample(0.05)

    result = o3d.pipelines.registration.registration_icp(
        source, hangar_map.reference,
        max_correspondence_distance=0.30,
        init=np.eye(4),
        estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(),
        criteria=o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=60),
    )
    T = result.transformation
    return T, result.fitness
