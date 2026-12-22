"""Isolate, repair and texture the object, decompose its collision shape and probe it in MuJoCo.

Everything is exported in the metric Z-up world frame. No mass, inertia or friction is invented:
the object is static.
"""

from pathlib import Path

import numpy as np

CONVEXITY_THRESHOLD = 0.05  # CoACD concavity; lower values follow the surface with more parts
MAX_PARTS = 32
COLLISION_FACES = 2000  # CoACD needed minutes for 20000 faces and found the same parts
DROP_HEIGHT_M = 0.01


def world_vertices(model, data, geom):
    mesh = model.geom_dataid[geom]
    start = model.mesh_vertadr[mesh]
    vertices = model.mesh_vert[start : start + model.mesh_vertnum[mesh]]
    return vertices @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom]


def isolate(mesh, bounds):
    """Crop to the metric box and keep the largest connected component."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    if bounds is not None:
        low, high = np.reshape(bounds, (2, 3))
        if not np.isfinite(bounds).all() or np.any(low >= high):
            raise ValueError("Invalid metric crop.")
        inside = ((mesh.vertices >= low) & (mesh.vertices <= high)).all(axis=1)
        mesh.update_faces(inside[mesh.faces].all(axis=1))
    mesh.remove_unreferenced_vertices()
    if not len(mesh.faces) or np.linalg.matrix_rank(mesh.vertices - mesh.centroid) < 3:
        raise ValueError("Empty or flat mesh after cropping.")
    # mesh.split() copies every component; a noisy surface with thousands of them exhausted 14 GB.
    edges = mesh.edges_unique
    graph = coo_matrix((np.ones(len(edges), bool), edges.T), shape=(len(mesh.vertices),) * 2)
    components, label = connected_components(graph, directed=False)
    if components == 1:
        return mesh, {"components": 1, "dropped_face_fraction": 0.0}
    face_label = label[mesh.faces[:, 0]]
    keep = face_label == np.bincount(face_label, mesh.area_faces).argmax()
    mesh.update_faces(keep)
    mesh.remove_unreferenced_vertices()
    return mesh, {"components": int(components), "dropped_face_fraction": float(1 - keep.mean())}


def close_holes(mesh):
    """Close boundary loops, including the flat cut where the object stood on its support."""
    import trimesh

    mesh.merge_vertices()
    mesh.update_faces(mesh.nondegenerate_faces())
    mesh.update_faces(mesh.unique_faces())
    directed = mesh.edges
    keys = {(int(a), int(b)) for a, b in directed}
    following = {}
    for a, b in keys:
        if (b, a) not in keys:
            following.setdefault(b, []).append(a)  # Reverse direction gives outward winding.
    vertices, faces = [mesh.vertices], [mesh.faces]
    count = len(mesh.vertices)
    closed = 0
    while following:
        start = next(iter(following))
        loop, node = [start], start
        while node in following:
            targets = following[node]
            node = targets.pop()
            if not targets:
                del following[loop[-1]]
            if node == start:
                break
            loop.append(node)
        if node != start or len(loop) < 3:
            continue
        vertices.append(mesh.vertices[loop].mean(axis=0)[None])
        faces.append(np.array([(count, a, b) for a, b in zip(loop, [*loop[1:], loop[0]])]))
        count += 1
        closed += 1
    result = trimesh.Trimesh(np.vstack(vertices), np.vstack(faces), process=False)
    trimesh.repair.fix_normals(result)
    return result, closed


def convex_parts(mesh):
    """Approximate convex decomposition. A single hull would fill every concavity of the object."""
    import coacd
    import trimesh

    coacd.set_log_level("error")
    if len(mesh.faces) > COLLISION_FACES:
        mesh = mesh.simplify_quadric_decimation(face_count=COLLISION_FACES, aggression=3)
    parts = coacd.run_coacd(coacd.Mesh(mesh.vertices, mesh.faces), threshold=CONVEXITY_THRESHOLD, max_convex_hull=MAX_PARTS,
                            preprocess_resolution=30, mcts_nodes=10, mcts_iterations=60, seed=0)
    hulls = [trimesh.Trimesh(v, f).convex_hull for v, f in parts]
    hulls = [h for h in hulls if h.is_volume and h.volume > 0]
    if not hulls:
        raise ValueError("Convex decomposition produced no volume.")
    return hulls


def export(path, alignment, out, bounds, *, faces=20000, known_height=None, photos=None):
    """photos=(image folder, COLMAP model) adds a baked texture to the visual mesh."""
    import trimesh

    mesh = trimesh.load_mesh(path, process=False)
    if not len(mesh.faces) or not np.isfinite(mesh.vertices).all():
        raise ValueError("Expected a finite triangle mesh in COLMAP coordinates.")
    transform = np.eye(4)
    transform[:3, :3] = alignment["scale_m"] * np.asarray(alignment["rotation"])
    transform[:3, 3] = alignment["translation_m"]
    transform[:3] = np.asarray(alignment["mujoco_from_optitrack"]) @ transform[:3]
    mesh.apply_transform(transform)
    source_faces = len(mesh.faces)
    mesh, cleaning = isolate(mesh, bounds)
    mesh, holes = close_holes(mesh)
    if len(mesh.faces) > faces:
        mesh = mesh.simplify_quadric_decimation(face_count=faces, aggression=3)
    # Simplification may join two sheets along an edge; an even face count per edge is still closed.
    closed = bool((np.unique(mesh.edges_sorted, axis=0, return_counts=True)[1] % 2 == 0).all())
    textured = None
    if photos is not None:
        from scripts.reconstruction.texture import bake

        # Bake before any rescaling: the photographs belong to the aligned geometry.
        textured = bake(mesh, *photos, alignment, out / "texture.png")
    correction = 1.0
    if known_height is not None:
        if not np.isfinite(known_height) or known_height <= 0:
            raise ValueError("Invalid known object height.")
        correction = float(known_height / mesh.extents[2])
    pivot = np.array([*mesh.bounds.mean(axis=0)[:2], mesh.bounds[0, 2]])  # Rescale about the support.
    mesh.apply_translation(-pivot)
    mesh.apply_scale(correction)
    mesh.apply_translation(pivot)
    center = mesh.bounds.mean(axis=0)
    mesh.apply_translation(-center)
    hulls = convex_parts(mesh)
    if textured is None:
        mesh.export(out / "visual.obj", include_texture=False)
    else:
        vertices, triangles, uv, _ = textured
        write_obj(out / "visual.obj", (vertices - pivot) * correction + pivot - center, triangles, uv)
    for index, hull in enumerate(hulls):
        hull.export(out / f"collision_{index:02}.obj", include_texture=False)
    material = ('\n    <texture name="photo" type="2d" file="texture.png"/>\n    <material name="photo" texture="photo"/>'
                if textured else "")
    meshes = "\n".join(f'    <mesh name="part_{i:02}" file="collision_{i:02}.obj"/>' for i in range(len(hulls)))
    geoms = "\n".join(f'      <geom name="collision_{i:02}" type="mesh" mesh="part_{i:02}" group="3" rgba="0 0 0 0"/>'
                      for i in range(len(hulls)))
    (out / "model.xml").write_text(
        f"""<mujoco model="reconstruction">
  <asset>{material}
    <mesh name="surface" file="visual.obj" inertia="shell"/>
{meshes}
  </asset>
  <worldbody>
    <body name="object" pos="{" ".join(map(str, center))}">
      <geom name="visual" type="mesh" mesh="surface" contype="0" conaffinity="0" density="0" group="2"{' material="photo"' if textured else ""}/>
{geoms}
    </body>
  </worldbody>
</mujoco>
""",
        encoding="utf-8",
    )
    return {
        "source": str(Path(path).resolve()),
        "bounds": bounds,
        "size_m": mesh.extents.tolist(),
        "center_m": center.tolist(),
        "source_faces": source_faces,
        "visual_faces": len(mesh.faces),
        "closed": closed,
        "closed_holes": holes,
        **cleaning,
        "texture": textured[3] if textured else None,
        "scale_correction": correction,
        "collision_parts": len(hulls),
        "collision_faces": sum(len(h.faces) for h in hulls),
        "collision_volume_m3": float(sum(h.volume for h in hulls)),
        "visual_volume_m3": float(mesh.volume) if closed else None,
    }


def write_obj(path, vertices, faces, uv):
    lines = [f"v {x:.7g} {y:.7g} {z:.7g}" for x, y, z in vertices]
    lines += [f"vt {u:.6f} {v:.6f}" for u, v in uv]
    lines += [f"f {a}/{a} {b}/{b} {c}/{c}" for a, b, c in faces + 1]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def validate(path, info, size, tolerance):
    """Compiled size and position, contact of a test sphere, and a short drop onto the object."""
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    if not np.isfinite(tolerance) or tolerance <= 0:
        raise ValueError("Invalid size tolerance.")
    names = [model.geom(i).name for i in range(model.ngeom)]
    parts = [n for n in names if n.startswith("collision_")]
    visual = model.geom("visual")
    if visual.contype[0] or visual.conaffinity[0]:
        raise ValueError("Visual mesh participates in collisions.")
    if any(model.geom(n).type[0] != mujoco.mjtGeom.mjGEOM_MESH for n in names) or not parts:
        raise ValueError("Expected mesh geometry.")
    shapes = {"visual": world_vertices(model, data, visual.id),
              "collision": np.vstack([world_vertices(model, data, model.geom(n).id) for n in parts])}
    measured = {}
    for name, vertices in shapes.items():
        low, high = vertices.min(axis=0), vertices.max(axis=0)
        # Convex parts approximate the surface; the visual mesh must match exactly.
        slack = 1e-5 if name == "visual" else 0.03 * max(info["size_m"])
        if not (np.allclose(high - low, info["size_m"], atol=2 * slack, rtol=0)
                and np.allclose((low + high) / 2, info["center_m"], atol=slack, rtol=0)):
            raise ValueError(f"Incorrect compiled {name} dimensions or location.")
        measured[name] = (high - low).tolist()
    if size is not None and (np.any(np.asarray(size) <= 0)
                             or not np.allclose(measured["visual"], size, atol=tolerance, rtol=0)):
        raise ValueError(f"Measured dimensions {np.round(measured['visual'], 4)} disagree with reference {size}.")

    # Probe a copy of the scene with a free sphere: apart, touching, and after a drop.
    spec = mujoco.MjSpec.from_file(str(path))
    probe = spec.worldbody.add_body(name="probe")
    probe.add_freejoint()
    probe.add_geom(name="sphere", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.01, 0, 0])
    model = spec.compile()
    data = mujoco.MjData(model)
    vertices = shapes["collision"]
    top = vertices[vertices[:, 2].argmax()]
    sphere = model.geom("sphere").id
    allowed = {model.geom(n).id for n in parts}
    for height, touching in ((0.02, False), (0.008, True)):
        data.qpos[:3] = top + [0, 0, height]
        mujoco.mj_forward(model, data)
        partners = {g for c in data.contact for g in c.geom} - {sphere}
        if bool(partners) != touching or not partners <= allowed:
            raise ValueError("Unexpected MuJoCo collision probe result.")
    mujoco.mj_resetData(model, data)
    data.qpos[:3] = top + [0, 0, 0.01 + DROP_HEIGHT_M]
    touched, deepest = False, 0.0
    while data.time < 0.5:
        mujoco.mj_step(model, data)
        for contact in data.contact:
            touched = True
            deepest = min(deepest, float(contact.dist))
    if not touched or deepest < -0.005 or not np.isfinite(data.qpos).all():
        raise ValueError(f"Test body did not rest on the collision geometry (deepest contact {deepest:.4f} m).")
    return {
        "size_m": measured,
        "reference_m": size,
        "tolerance_m": tolerance,
        "collision_probe": True,
        "collision_parts": len(parts),
        "drop_deepest_contact_m": deepest,
        "mujoco": mujoco.__version__,
    }
