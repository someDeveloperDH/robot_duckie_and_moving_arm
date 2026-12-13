"""Pinhole RGB fallback for track markings when Isaac Sim returns no camera frames."""

import numpy as np
from PIL import Image, ImageDraw
from pxr import Gf, UsdGeom

from scene import BODY, CAMERA


class TrackCamera:
    """Render the actual USD floor and marking geometry from the mounted camera pose."""

    def __init__(self, stage, size):
        self.size = size
        camera = UsdGeom.Camera.Get(stage, CAMERA)
        cache = UsdGeom.XformCache()
        body = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(BODY))
        self.mount = cache.GetLocalToWorldTransform(camera.GetPrim()) * body.GetInverse()
        focal_length = camera.GetFocalLengthAttr().Get()
        self.focal = np.array([size[0] * focal_length / camera.GetHorizontalApertureAttr().Get(),
                               size[1] * focal_length / camera.GetVerticalApertureAttr().Get()])
        self.center = (np.asarray(size) - 1) / 2
        self.near = camera.GetClippingRangeAttr().Get()[0]
        self.layers = []
        self.add_cube_top(stage, cache, "/World/Floor", (209, 211, 201))
        mesh = UsdGeom.Mesh.Get(stage, "/World/Track/BlackLine")
        points = transform_points(mesh.GetPointsAttr().Get(), cache.GetLocalToWorldTransform(mesh.GetPrim()))
        indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 4)
        self.layers.append((points, indices, (19, 21, 23)))
        for prim in stage.GetPrimAtPath("/World/Track").GetChildren():
            if prim.GetName().startswith("Dock"):
                self.add_cube_top(stage, cache, prim.GetPath(), (124, 174, 183))
        self.add_cube_top(stage, cache, "/World/Track/StopLine", (225, 38, 35))

    def add_cube_top(self, stage, cache, path, color):
        geom = UsdGeom.Cube.Get(stage, path)
        half = geom.GetSizeAttr().Get() / 2
        top = np.asarray([(-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)]) * half
        self.layers.append((transform_points(top, cache.GetLocalToWorldTransform(geom.GetPrim())),
                            np.asarray([[0, 1, 2, 3]]), color))

    def rgb(self, body_position, body_quaternion):
        body = Gf.Matrix4d(1.0).SetRotate(Gf.Quatd(float(body_quaternion[0]), Gf.Vec3d(*map(float, body_quaternion[1:]))))
        body.SetTranslateOnly(Gf.Vec3d(*map(float, body_position)))
        view = (self.mount * body).GetInverse()
        image = Image.new("RGB", self.size, (139, 145, 151))
        draw = ImageDraw.Draw(image)
        for points, indices, color in self.layers:
            camera_points = transform_points(points, view)
            faces = camera_points[indices]
            visible = (faces[:, :, 2] <= -self.near).any(axis=1)
            for face in faces[visible]:
                if np.any(face[:, 2] > -self.near):
                    face = clip_near(face, self.near)
                projected = face[:, :2] / -face[:, 2, None] * self.focal * [1, -1] + self.center
                draw.polygon([tuple(pixel) for pixel in projected], fill=color)
        return np.asarray(image)


def transform_points(points, matrix):
    transform = np.asarray(matrix)
    return np.asarray(points) @ transform[:3, :3] + transform[3, :3]


def clip_near(face, near):
    clipped = []
    previous = face[-1]
    for current in face:
        previous_visible = previous[2] <= -near
        current_visible = current[2] <= -near
        if current_visible != previous_visible:
            fraction = (-near - previous[2]) / (current[2] - previous[2])
            clipped.append(previous + fraction * (current - previous))
        if current_visible:
            clipped.append(current)
        previous = current
    return np.asarray(clipped)
