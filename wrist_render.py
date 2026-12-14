"""Render a wrist RGB image from live USD geometry with Isaac Sim's bundled Warp."""

import math

import numpy as np
from pxr import Usd, UsdGeom, UsdShade
import warp as wp

from track_camera import transform_points


@wp.kernel
def render(mesh: wp.uint64, colors: wp.array(dtype=wp.vec3), origin: wp.vec3,
           right: wp.vec3, up: wp.vec3, forward: wp.vec3, near: float, far: float,
           fx: float, fy: float, cx: float, cy: float, image: wp.array2d(dtype=wp.vec3)):
    y, x = wp.tid()
    ray = wp.normalize(forward + right * ((float(x) - cx) / fx) + up * ((cy - float(y)) / fy))
    hit = wp.mesh_query_ray(mesh, origin + ray * near, ray, far)
    if hit.result:
        light = wp.normalize(wp.vec3(-0.4, 0.3, 1.0))
        shade = 0.55 + 0.45 * wp.abs(wp.dot(wp.normalize(hit.normal), light))
        image[y, x] = colors[hit.face] * shade
    else:
        image[y, x] = wp.vec3(0.54, 0.56, 0.59)


def triangles(counts, indices):
    result = []
    start = 0
    for count in counts:
        polygon = indices[start:start + count]
        result.extend((polygon[0], polygon[i], polygon[i + 1]) for i in range(1, count - 1))
        start += count
    return result


def round_shape(prim):
    sphere = prim.IsA(UsdGeom.Sphere)
    shape = UsdGeom.Sphere(prim) if sphere else UsdGeom.Cylinder(prim)
    radius = shape.GetRadiusAttr().Get()
    if sphere:
        profile = [(radius * math.cos(t), radius * math.sin(t)) for t in np.linspace(-math.pi / 2, math.pi / 2, 13)]
    else:
        half = shape.GetHeightAttr().Get() / 2
        profile = [(0, -half), (radius, -half), (radius, half), (0, half)]
    segments = 24
    angles = np.linspace(0, 2 * math.pi, segments, endpoint=False)
    points = np.array([(r * math.cos(a), r * math.sin(a), z) for r, z in profile for a in angles])
    if not sphere:
        axis = shape.GetAxisAttr().Get()
        if axis == "X":
            points = points[:, [2, 0, 1]]
        elif axis == "Y":
            points = points[:, [1, 2, 0]]
    faces = []
    for ring, _ in enumerate(profile[:-1]):
        for i in range(segments):
            a, b = ring * segments + i, ring * segments + (i + 1) % segments
            faces.extend(((a, b, b + segments), (a, b + segments, a + segments)))
    return points, faces


def geometry(prim):
    if prim.IsA(UsdGeom.Mesh):
        mesh = UsdGeom.Mesh(prim)
        return np.asarray(mesh.GetPointsAttr().Get()), triangles(
            mesh.GetFaceVertexCountsAttr().Get(), mesh.GetFaceVertexIndicesAttr().Get())
    if prim.IsA(UsdGeom.Cube):
        size = UsdGeom.Cube(prim).GetSizeAttr().Get() / 2
        points = np.array([(-1, -1, -1), (1, -1, -1), (1, 1, -1), (-1, 1, -1),
                           (-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)]) * size
        faces = (0, 3, 2, 1, 4, 5, 6, 7, 0, 1, 5, 4, 1, 2, 6, 5, 2, 3, 7, 6, 3, 0, 4, 7)
        return points, triangles([4] * 6, faces)
    if prim.IsA(UsdGeom.Sphere) or prim.IsA(UsdGeom.Cylinder):
        return round_shape(prim)
    return None


def rgb_color(prim, geom):
    material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
    if material:
        shader = material.ComputeSurfaceSource()[0]
        if shader:
            diffuse = shader.GetInput("diffuseColor")
            if diffuse and diffuse.Get() is not None:
                return np.clip(np.asarray(diffuse.Get()) ** (1 / 2.2), 0, 1)
    display = geom.GetDisplayColorAttr().Get()
    return tuple(display[0]) if display else (0.81, 0.75, 0.23)


class WristRenderer:
    def __init__(self, stage, camera_path, width, height, *, demo_view=False):
        self.camera = UsdGeom.Camera.Get(stage, camera_path)
        self.width, self.height = width, height
        self.device = "cuda:0" if wp.is_cuda_available() else "cpu"
        self.geometries = []
        vertex_count = 0
        faces, face_colors = [], []
        for prim in Usd.PrimRange(stage.GetPrimAtPath("/World"), Usd.TraverseInstanceProxies()):
            path = str(prim.GetPath())
            if demo_view and (path.startswith("/World/Track/") or
                    ("/so101_new_calib/" in path and "gripper_link/" not in path
                     and "moving_jaw_so101_v1_link/" not in path)):
                continue
            geom = UsdGeom.Gprim(prim)
            if not geom or geom.ComputeVisibility() == "invisible" or geom.ComputePurpose() in ("guide", "proxy"):
                continue
            data = geometry(prim)
            if data is None:
                continue
            vertices, indices = data
            if len(vertices) == 0 or not indices:
                continue
            self.geometries.append((prim, vertices))
            faces.append(np.asarray(indices, dtype=np.int32) + vertex_count)
            face_colors.extend([rgb_color(prim, geom)] * len(indices))
            vertex_count += len(vertices)
        self.points = wp.array(self.world_points(UsdGeom.XformCache()), dtype=wp.vec3, device=self.device)
        self.mesh = wp.Mesh(self.points, wp.array(np.concatenate(faces).reshape(-1), dtype=wp.int32, device=self.device))
        self.colors = wp.array(np.asarray(face_colors, dtype=np.float32), dtype=wp.vec3, device=self.device)
        self.image = wp.empty((height, width), dtype=wp.vec3, device=self.device)
        self.focal_px = width * self.camera.GetFocalLengthAttr().Get() / self.camera.GetHorizontalApertureAttr().Get()
        self.near, self.far = self.camera.GetClippingRangeAttr().Get()

    def world_points(self, cache):
        return np.concatenate([transform_points(points, cache.GetLocalToWorldTransform(prim))
                               for prim, points in self.geometries]).astype(np.float32)

    def rgb(self):
        cache = UsdGeom.XformCache()
        wp.copy(self.points, wp.array(self.world_points(cache), dtype=wp.vec3, device=self.device))
        self.mesh.refit()
        pose = np.asarray(cache.GetLocalToWorldTransform(self.camera.GetPrim()))
        right, up, backward = (wp.vec3(*map(float, row)) for row in pose[:3, :3])
        origin = wp.vec3(*map(float, pose[3, :3]))
        wp.launch(render, (self.height, self.width),
                  inputs=[self.mesh.id, self.colors, origin, right, up, -backward,
                          float(self.near), float(self.far), float(self.focal_px), float(self.focal_px),
                          (self.width - 1) / 2, (self.height - 1) / 2, self.image], device=self.device)
        return np.clip(self.image.numpy() * 255, 0, 255).astype(np.uint8)
