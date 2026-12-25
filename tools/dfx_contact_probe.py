"""Instrument a sphere drop against a known control or the mounted DFX follower."""
from itertools import product
import math


class DfxContactProbe:
    def __init__(self, stage, sim_utils, record, mode):
        import torch
        from isaaclab.assets import RigidObject, RigidObjectCfg
        from isaaclab.sensors import ContactSensor, ContactSensorCfg
        from omni.physx import get_physx_scene_query_interface, get_physx_simulation_interface
        from pxr import PhysicsSchemaTools, Sdf, Usd, UsdGeom, UsdPhysics

        self.mode, self.record, self.torch = mode, record, torch
        self.step = 0
        self.contacts = []
        self.sensor_hits = []
        self.sphere = "/World/DfxContactProbe"
        self.radius = 0.008
        self.link = "/World/ContactControl"
        root = stage.GetPrimAtPath("/World/Robot")
        if mode == "control":
            box = sim_utils.CuboidCfg(size=(0.25, 0.25, 0.04),
                                       collision_props=sim_utils.CollisionPropertiesCfg())
            box.func(self.link, box, translation=(1.25, 0.0, 0.5))
            start = (1.25, 0.0, 0.55)
        else:
            link = next(p for p in Usd.PrimRange(root) if p.GetName() == "L_middle_intermediate"
                        and p.HasAPI(UsdPhysics.RigidBodyAPI))
            self.link = str(link.GetPath())
            mesh = next(p for p in Usd.PrimRange(link, Usd.TraverseInstanceProxies())
                        if p.IsA(UsdGeom.Mesh) and p.HasAPI(UsdPhysics.CollisionAPI))
            cache = UsdGeom.XformCache()
            mesh_world = cache.GetLocalToWorldTransform(mesh)
            relative = mesh_world * cache.GetLocalToWorldTransform(link).GetInverse()
            points = UsdGeom.Mesh(mesh).GetPointsAttr().Get()
            self.points = [tuple(relative.Transform(p)) for p in points]
            highest = max((mesh_world.Transform(p) for p in points), key=lambda p: p[2])
            self.original = (highest[0], highest[1], highest[2] + self.radius + 0.002)
            start = self.original if mode == "legacy" else (1.25, 0.0, 0.7)
            related = [mesh, *(stage.GetPrimAtPath(path) for path in link.GetPath().GetPrefixes())]
            record(type="collider_inspection", collider=str(mesh.GetPath()),
                   collision_enabled=UsdPhysics.CollisionAPI(mesh).GetCollisionEnabledAttr().Get(),
                   mesh_approximation=UsdPhysics.MeshCollisionAPI(mesh).GetApproximationAttr().Get(),
                   filtered_pairs={str(p.GetPath()): list(map(str, p.GetRelationship("physics:filteredPairs").GetTargets()))
                                   for p in related if p.GetRelationship("physics:filteredPairs")},
                   group_filters={str(p.GetPath()): list(map(str, UsdPhysics.CollisionGroup(p).GetFilteredGroupsRel().GetTargets()))
                                  for p in stage.Traverse() if p.IsA(UsdPhysics.CollisionGroup)})
        spawn = sim_utils.SphereCfg(radius=self.radius, rigid_props=sim_utils.RigidBodyPropertiesCfg(),
                                    collision_props=sim_utils.CollisionPropertiesCfg(),
                                    mass_props=sim_utils.MassPropertiesCfg(mass=0.002),
                                    activate_contact_sensors=True,
                                    visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(1.0, 0.12, 0.03)))
        self.object = RigidObject(RigidObjectCfg(prim_path=self.sphere, spawn=spawn,
                                                init_state=RigidObjectCfg.InitialStateCfg(pos=start)))
        self.sensor = ContactSensor(ContactSensorCfg(prim_path=self.sphere,
                                                    filter_prim_paths_expr=[] if mode == "control" else [self.link]))
        sphere_prim = stage.GetPrimAtPath(Sdf.Path(self.sphere))
        sphere_prim.GetAttribute("physxContactReport:threshold").Set(0.0)
        self.query = get_physx_scene_query_interface()
        self.decode = PhysicsSchemaTools.intToSdfPath
        self.subscription = get_physx_simulation_interface().subscribe_contact_report_events(self.on_contact)
        record(type="contact_setup", mode=mode, follower_body=self.link,
               sphere_start_m=start, sphere_radius_m=self.radius, mass_kg=0.002)

    def on_contact(self, headers, data):
        for header in headers:
            actors = {str(self.decode(header.actor0)), str(self.decode(header.actor1))}
            if self.sphere not in actors or not header.num_contact_data:
                continue
            other = (actors - {self.sphere}).pop()
            for i in range(header.contact_data_offset, header.contact_data_offset + header.num_contact_data):
                impulse = math.sqrt(sum(float(component)**2 for component in data[i].impulse))
                event = {"step": self.step, "body": other, "impulse_N_s": impulse}
                self.contacts.append(event)
                self.record(type="contact", **event)

    def aim(self, robot):
        from isaaclab.utils.math import quat_apply

        index = robot.data.body_names.index("L_middle_intermediate")
        pos = robot.data.body_link_pos_w.torch[0, index]
        quat = robot.data.body_link_quat_w.torch[0, index]
        points = self.torch.tensor(self.points, device=pos.device, dtype=pos.dtype)
        points = quat_apply(quat.expand(len(points), -1), points) + pos
        lower, upper = points.amin(0).tolist(), points.amax(0).tolist()
        top = upper[2] + 0.08

        def cast(x, y):
            result = self.query.raycast_closest((x, y, top), (0.0, 0.0, -1.0), 1.0)
            return {key: list(result[key]) if key == "position" else str(result[key])
                    for key in ("rigidBody", "collision", "position") if result.get("hit") and key in result}

        legacy_ray = cast(*self.original[:2])
        self.record(type="original_ray", step=self.step, ray=legacy_ray, live_mesh_bounds_m=[lower, upper])
        if self.mode != "aimed" or self.step != 50:
            return
        center = [(a + b) / 2 for a, b in zip(lower, upper)]
        # The palm occludes the follower from above. Query a full-size sphere
        # from the sides so the selected path clears the surrounding colliders.
        for axis, sign in ((1, -1), (0, 1), (1, 1), (0, -1)):
            direction = [0.0, 0.0, 0.0]
            direction[axis] = -float(sign)
            other_axes = [i for i in range(3) if i != axis]
            for fractions in product((0.5, 0.25, 0.75), repeat=2):
                origin = center.copy()
                origin[axis] = (upper[axis] if sign > 0 else lower[axis]) + sign * 0.04
                for i, fraction in zip(other_axes, fractions):
                    origin[i] = lower[i] + (upper[i] - lower[i]) * fraction
                hit = self.query.sweep_sphere_closest(self.radius, tuple(origin), tuple(direction), 0.12)
                if not hit.get("hit") or str(hit.get("rigidBody")) != self.link:
                    continue
                gap, speed = 0.0005, 0.08
                start = [o + d * (hit["distance"] - gap) for o, d in zip(origin, direction)]
                pose = pos.new_tensor([[*start, 0, 0, 0, 1]])
                velocity = pos.new_tensor([[*(d * speed for d in direction), 0, 0, 0]])
                self.object.write_root_pose_to_sim_index(root_pose=pose)
                self.object.write_root_velocity_to_sim_index(root_velocity=velocity)
                self.record(type="probe_aim", step=self.step, body=self.link, origin_m=origin,
                            direction=direction, sweep_distance_m=hit["distance"],
                            collision=str(hit["collision"]), start_m=start, velocity_m_s=velocity[0, :3].tolist())
                return
        raise RuntimeError("No unobstructed lateral sphere sweep intersects the intended follower")

    def update(self, robot, dt):
        self.object.update(dt)
        self.sensor.update(dt, force_recompute=True)
        pos = self.object.data.root_link_pos_w.torch[0]
        net = self.sensor.data.net_forces_w.torch[0, 0]
        pair = net if self.mode == "control" else self.sensor.data.force_matrix_w.torch[0, 0, 0]
        impulse = float(pair.norm()) * dt
        if impulse > 0:
            self.sensor_hits.append((self.step, impulse))
        if self.step <= 120 or impulse > 0:
            self.record(type="probe_state", step=self.step, position_m=pos.tolist(),
                        net_force_N=net.tolist(), target_force_N=pair.tolist())
        if self.step in (1, 50) and self.mode != "control":
            self.aim(robot)

    def evaluate(self):
        hits = [event for event in self.contacts if event["body"] == self.link
                and event["impulse_N_s"] > 0]
        self.record(type="contact_gate", mode=self.mode, callback_samples=len(hits),
                    sensor_samples=len(self.sensor_hits),
                    sensor_first_step=self.sensor_hits[0][0] if self.sensor_hits else None,
                    peak_impulse_N_s=max((v for _, v in self.sensor_hits), default=0.0))
        if not self.sensor_hits and not hits:
            raise RuntimeError("No positive measured impulse on the intended contact body")
