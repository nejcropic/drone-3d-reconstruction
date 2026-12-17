"""Export a static scene in metric world coordinates and probe its convex collision mesh."""

import numpy as np


def world_vertices(model, data, geom):
    mesh = model.geom_dataid[geom]
    start = model.mesh_vertadr[mesh]
    vertices = model.mesh_vert[start : start + model.mesh_vertnum[mesh]]
    return vertices @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom]


def export(path, alignment, out, bounds):
    import trimesh

    mesh = trimesh.load_mesh(path, process=False)
    if not len(mesh.faces) or not np.isfinite(mesh.vertices).all():
        raise ValueError("Expected a finite triangle mesh in COLMAP coordinates.")
    transform = np.eye(4)
    transform[:3, :3] = alignment["scale_m"] * np.asarray(alignment["rotation"])
    transform[:3, 3] = alignment["translation_m"]
    transform[:3] = np.asarray(alignment["mujoco_from_optitrack"]) @ transform[:3]
    mesh.apply_transform(transform)
    if bounds is not None:
        low, high = np.reshape(bounds, (2, 3))
        if not np.isfinite(bounds).all() or np.any(low >= high):
            raise ValueError("Invalid metric crop.")
        inside = ((mesh.vertices >= low) & (mesh.vertices <= high)).all(axis=1)
        mesh.update_faces(inside[mesh.faces].all(axis=1))
    mesh.remove_unreferenced_vertices()
    if not len(mesh.faces) or np.linalg.matrix_rank(mesh.vertices - mesh.centroid) < 3:
        raise ValueError("Empty or flat mesh after cropping.")
    hull = mesh.convex_hull
    if not hull.is_volume:
        raise ValueError("Invalid convex collision volume.")
    center = mesh.bounds.mean(axis=0)
    for name, geometry in (("visual", mesh), ("collision", hull)):
        geometry.apply_translation(-center)
        geometry.export(out / (name + ".obj"), include_texture=False)
    position = " ".join(map(str, center))
    (out / "model.xml").write_text(
        f"""<mujoco model="reconstruction">
  <asset>
    <mesh name="surface" file="visual.obj"/>
    <mesh name="hull" file="collision.obj"/>
  </asset>
  <worldbody>
    <body name="object" pos="{position}">
      <geom name="visual" type="mesh" mesh="surface" contype="0" conaffinity="0" density="0"/>
      <geom name="collision" type="mesh" mesh="hull" rgba="0 0 0 0"/>
    </body>
  </worldbody>
</mujoco>
""",
        encoding="utf-8",
    )
    return {
        "source": str(path.resolve()),
        "bounds": bounds,
        "size_m": mesh.extents.tolist(),
        "center_m": center.tolist(),
        "visual_faces": len(mesh.faces),
        "collision_faces": len(hull.faces),
        "collision_volume_m3": float(hull.volume),
    }


def validate(path, info, size, tolerance):
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    if not np.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("Invalid size tolerance.")
    measured = {}
    for name in ("visual", "collision"):
        geom = model.geom(name)
        if geom.type[0] != mujoco.mjtGeom.mjGEOM_MESH:
            raise ValueError("Expected mesh geometry.")
        vertices = world_vertices(model, data, geom.id)
        extent = np.ptp(vertices, axis=0)
        center = (vertices.min(axis=0) + vertices.max(axis=0)) / 2
        if not (
            np.allclose(extent, info["size_m"], atol=1e-5, rtol=0)
            and np.allclose(center, info["center_m"], atol=1e-5, rtol=0)
        ):
            raise ValueError(f"Incorrect compiled {name} dimensions or location.")
        if size is not None and (
            np.any(np.asarray(size) <= 0) or not np.allclose(extent, size, atol=tolerance, rtol=0)
        ):
            raise ValueError(f"Measured dimensions {extent} disagree with reference {size}.")
        measured[name] = extent.tolist()
    visual = model.geom("visual")
    if visual.contype[0] or visual.conaffinity[0]:
        raise ValueError("Visual mesh participates in collisions.")

    # Add a free sphere to a copy of the scene and probe the highest hull vertex.
    spec = mujoco.MjSpec.from_file(str(path))
    probe = spec.worldbody.add_body(name="probe")
    probe.add_freejoint()
    probe.add_geom(name="sphere", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.01, 0, 0])
    model = spec.compile()
    data = mujoco.MjData(model)
    top = vertices[vertices[:, 2].argmax()]
    expected = frozenset([model.geom("collision").id, model.geom("sphere").id])
    for height, pairs in ((0.02, set()), (0.008, {expected})):
        data.qpos[:3] = top + [0, 0, height]
        mujoco.mj_forward(model, data)
        if {frozenset(c.geom) for c in data.contact} != pairs:
            raise ValueError("Unexpected MuJoCo collision probe result.")
    return {
        "size_m": measured,
        "reference_m": size,
        "tolerance_m": tolerance,
        "collision_probe": True,
        "mujoco": mujoco.__version__,
    }
