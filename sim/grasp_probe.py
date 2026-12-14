"""Record actual USD pad transforms and PhysX contact pairs during the grasp."""
import csv
from pxr import PhysxSchema, PhysicsSchemaTools, Usd, UsdGeom, UsdPhysics
from omni.physx import get_physx_simulation_interface


class GraspProbe:
    def __init__(self, stage, arm_root, cube_path, folder):
        self.seconds = 0.0
        self.pads = [p for p in Usd.PrimRange(arm_root) if p.GetName() == "ContactPad"]
        for prim in [p.GetParent() for p in self.pads] + [stage.GetPrimAtPath(cube_path)]:
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
        self.contacts_file = (folder / "contacts.csv").open("w", newline="", encoding="utf-8")
        self.poses_file = (folder / "pads.csv").open("w", newline="", encoding="utf-8")
        self.contacts = csv.writer(self.contacts_file)
        self.poses = csv.writer(self.poses_file)
        self.contacts.writerow(["t_s", "collider_0", "collider_1", "contact_count", "px", "py", "pz",
                                "nx", "ny", "nz", "ix", "iy", "iz", "separation_m"])
        self.poses.writerow(["t_s", "phase", "pad", "x_m", "y_m", "z_m", "min_x", "min_y", "min_z",
                             "max_x", "max_y", "max_z", "cube_x", "cube_y", "cube_z"])
        self.subscription = get_physx_simulation_interface().subscribe_contact_report_events(self.on_contact)

    def on_contact(self, headers, data):
        for h in headers:
            if h.num_contact_data:
                pair = [self.seconds, str(PhysicsSchemaTools.intToSdfPath(h.collider0)),
                        str(PhysicsSchemaTools.intToSdfPath(h.collider1)), h.num_contact_data]
                for index in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                    c = data[index]
                    self.contacts.writerow([*pair, *c.position, *c.normal, *c.impulse, c.separation])

    def sample(self, phase, cube_xyz):
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        for pad in self.pads:
            bounds = cache.ComputeWorldBound(pad).ComputeAlignedRange()
            self.poses.writerow([self.seconds, phase, str(pad.GetPath()), *bounds.GetMidpoint(),
                                 *bounds.GetMin(), *bounds.GetMax(), *cube_xyz])

    def close(self):
        self.subscription = None
        self.contacts_file.close()
        self.poses_file.close()


def clear_pick_area(stage):
    for name in ("PickStand", "CubePedestal"):
        prim = stage.GetPrimAtPath(f"/World/LoadingStation/{name}")
        if prim and prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Set(False)
