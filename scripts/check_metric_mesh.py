"""Check world-space mesh dimensions, source up direction and floor contact."""

import json
from pathlib import Path

import mujoco
import numpy as np


model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("metric_mesh.xml")))
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
body = model.body("sample").id
collision = model.geom("collision").id
floor = model.geom("floor").id
site = model.site("source_up").id
mesh = model.mesh("box_mm").id
start = model.mesh_vertadr[mesh]
vertices = model.mesh_vert[start:start + model.mesh_vertnum[mesh]]


def world_vertices():
    orientation = data.geom_xmat[collision].reshape(3, 3)
    return vertices @ orientation.T + data.geom_xpos[collision]


size = np.ptp(world_vertices(), axis=0)
up = data.site_xpos[site] - data.xpos[body]
np.testing.assert_allclose(size, [0.120, 0.070, 0.040], atol=1e-7)
np.testing.assert_allclose(up, [0, 0, 0.020], atol=1e-7)
np.testing.assert_allclose(data.xmat[body].reshape(3, 3), [[1, 0, 0], [0, 0, -1], [0, 1, 0]], atol=1e-7)
assert data.ncon == 0

radius = float(np.max(np.linalg.norm(world_vertices() - data.xpos[body], axis=1)))
contacts = set()
first_contact_s = None
max_vertex_speed_bound = 0.0
for step in range(round(2.0 / model.opt.timestep)):
    mujoco.mj_step(model, data)
    for contact in data.contact:
        contacts.add(frozenset((contact.geom1, contact.geom2)))
        if first_contact_s is None:
            first_contact_s = float(data.time - model.opt.timestep)
    if step * model.opt.timestep >= 1.5:
        # Bound the speed of any vertex using separate linear and angular velocity terms.
        speed_bound = np.linalg.norm(data.qvel[:3]) + radius * np.linalg.norm(data.qvel[3:])
        max_vertex_speed_bound = max(max_vertex_speed_bound, float(speed_bound))
mujoco.mj_forward(model, data)

assert contacts == {frozenset((collision, floor))}
assert data.ncon > 0
bottom_z = float(world_vertices()[:, 2].min())
assert abs(bottom_z) < 0.001
assert max_vertex_speed_bound < 0.001
print(json.dumps({
    "mujoco_version": mujoco.__version__,
    "world_size_m": size.tolist(),
    "source_up_offset_world_m": up.tolist(),
    "first_contact_s": first_contact_s,
    "contact_pair": ["floor", "collision"],
    "final_contact_count": data.ncon,
    "max_vertex_speed_bound_m_s_last_0_5_s": max_vertex_speed_bound,
    "final_bottom_z_m": bottom_z,
    "final_body_z_m": float(data.xpos[body, 2]),
}, indent=2))
