"""Small open3d helper.

We hand triangles to open3d's ray-casting scene as plain float32 / uint32
tensors instead of converting a legacy mesh with TriangleMesh.from_legacy:
that conversion failed inside the Hugging Face ZeroGPU container
(IndexError _Map_base::at), while plain tensors work everywhere.
"""
import numpy as np
import open3d as o3d


def add_mesh(scene, vertices, faces):
    """Add one triangle mesh (N x 3 vertices, M x 3 faces) to a RaycastingScene."""
    v = o3d.core.Tensor(np.ascontiguousarray(vertices, dtype=np.float32))
    f = o3d.core.Tensor(np.ascontiguousarray(faces, dtype=np.uint32))
    return scene.add_triangles(v, f)
