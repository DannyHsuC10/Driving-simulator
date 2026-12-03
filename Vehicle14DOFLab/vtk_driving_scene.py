"""Native OpenGL render window for the Windows driving view."""

import ctypes

import numpy as np
from vtkmodules.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
from vtkmodules.vtkCommonCore import vtkPoints
from vtkmodules.vtkCommonDataModel import vtkCellArray, vtkPolyData
from vtkmodules.vtkCommonMath import vtkMatrix4x4
from vtkmodules.vtkRenderingCore import vtkActor, vtkPolyDataMapper, vtkRenderer
from vtkmodules.vtkRenderingOpenGL2 import vtkWin32OpenGLRenderWindow

from ._vendor.suspension.project import CORNERS
from .driving_scene import Camera, value, vehicle_pose, wheel_marker


def rgb(color):
    return tuple(bytes.fromhex(color[1:]))


def mesh(cells, *, polygons):
    points = vtkPoints()
    points.SetData(numpy_to_vtk(np.concatenate(cells).astype(np.float32), deep=True))
    offsets = np.r_[0, np.cumsum([len(cell) for cell in cells], dtype=np.int64)]
    indices = np.arange(offsets[-1], dtype=np.int64)
    topology = vtkCellArray()
    topology.SetData(numpy_to_vtkIdTypeArray(offsets, deep=True),
                     numpy_to_vtkIdTypeArray(indices, deep=True))
    data = vtkPolyData()
    data.SetPoints(points)
    if polygons:
        data.SetPolys(topology)
    else:
        data.SetLines(topology)
    return data


def actor(data):
    mapper = vtkPolyDataMapper()
    mapper.SetInputData(data)
    result = vtkActor()
    result.SetMapper(mapper)
    result.GetProperty().LightingOff()
    return result


def solid(faces):
    points, colors = zip(*faces)
    data = mesh(points, polygons=True)
    data.GetCellData().SetScalars(numpy_to_vtk(np.array([rgb(color) for color in colors], dtype=np.uint8), deep=True))
    result = actor(data)
    result.GetMapper().SetScalarModeToUseCellData()
    result.GetMapper().SetColorModeToDirectScalars()
    return result


def lines(paths, color, width):
    points = [np.column_stack((path, np.zeros(len(path)))) for path in paths if len(path) >= 2]
    result = actor(mesh(points, polygons=False) if points else vtkPolyData())
    result.GetProperty().SetColor(*(channel / 255. for channel in rgb(color)))
    result.GetProperty().SetLineWidth(width)
    return result


class VtkDrivingScene:
    def __init__(self, host):
        self.window = vtkWin32OpenGLRenderWindow()
        self.renderer = vtkRenderer()
        self.renderer.SetBackground(*(channel / 255. for channel in rgb("#dae6e4")))
        self.window.AddRenderer(self.renderer)
        self.window.SetParentInfo(str(host.winfo_id()))
        self.window.SetShowWindow(False)
        self.window.SetMultiSamples(0)
        self.window.SetSize(host.winfo_width(), host.winfo_height())
        try:
            self.window.Initialize()
            if not self.window.SupportsOpenGL():
                raise RuntimeError("VTK 無法建立 OpenGL 繪圖環境。")
            handle = self.window.GetGenericWindowId()
            if handle is None:
                raise RuntimeError("VTK 無法建立內嵌視窗。")
            # The parent widget handles keyboard focus and driving inputs.
            enable_window = ctypes.windll.user32.EnableWindow
            enable_window.argtypes = (ctypes.c_void_p, ctypes.c_int)
            enable_window.restype = ctypes.c_int
            enable_window(int(handle.split("_")[1], 16), False)
            self.window.SetSwapControl(0)
        except (AttributeError, IndexError, OSError, RuntimeError, ValueError) as error:
            self.window.Finalize()
            raise RuntimeError(str(error)) from error
        self.geometry = None
        self.road = None
        self.body_matrix = vtkMatrix4x4()
        self.body_transform = np.eye(4)

    def set_scene(self, geometry, road):
        if self.geometry is geometry and self.road is road:
            return
        self.renderer.RemoveAllViewProps()
        self.geometry, self.road = geometry, road
        left, right, dashes = road
        self.renderer.AddActor(lines((left, right), "#375b64", 3.))
        self.renderer.AddActor(lines(dashes, "#536f76", 2.))
        if geometry is None:
            return

        body = solid(geometry.body_mesh)
        body.SetUserMatrix(self.body_matrix)
        self.renderer.AddActor(body)
        self.wheels = []
        for axle_y in geometry.axles[:, 1]:
            side = 1 if axle_y > 0 else -1
            wheel = solid(geometry.wheel_meshes[side])
            marker = solid([(wheel_marker(geometry.radius, side), "#e8e8da")])
            self.wheels.append((wheel, marker))
            self.renderer.AddActor(wheel)
            self.renderer.AddActor(marker)

        offsets = np.arange(-72., 73., 4.)
        centers = np.stack(np.meshgrid(offsets, offsets), axis=-1).reshape(-1, 2)
        crosses = (centers[:, None, None, :] + [[[-.05, 0.], [.05, 0.]], [[0., -.035], [0., .035]]])
        self.grid = lines(crosses.reshape(-1, 2, 2), "#a1b8b8", 1.)
        self.renderer.AddActor(self.grid)

    def draw(self, geometry, row, size, view):
        self.set_scene(geometry, geometry.road)
        world, yaw, origin, body, hubs = vehicle_pose(geometry, row)
        self.body_transform[:3, :3] = body
        self.body_transform[:3, 3] = origin
        self.body_matrix.DeepCopy(self.body_transform.ravel())
        for corner, position, (wheel, marker) in zip(CORNERS, hubs, self.wheels):
            angle = np.degrees(yaw) + value(row, f"{corner}_steer_deg")
            spin = np.degrees(value(row, f"{corner}_wheel_spin_rad") % (2. * np.pi))
            wheel.SetPosition(*position)
            wheel.SetOrientation(0., 0., angle)
            marker.SetPosition(*position)
            marker.SetOrientation(0., -spin, angle)

        self.grid.SetPosition(*(4. * np.floor(world / 4.)))
        self.render(world, yaw, size, view)

    def draw_preview(self, position, yaw, road, size, view):
        self.set_scene(None, road)
        self.render(np.r_[position, 0.], yaw, size, view)

    def render(self, world, yaw, size, view):
        width, height = size
        if self.window.GetSize() != size:
            self.window.SetSize(width, height)
        projection = Camera(world, yaw, width, height, view)
        camera = self.renderer.GetActiveCamera()
        camera.SetPosition(*projection.eye)
        camera.SetFocalPoint(*(projection.eye + projection.axes[2]))
        camera.SetViewUp(*projection.axes[1])
        camera.SetViewAngle(np.degrees(2. * np.arctan(height / (2. * projection.focal))))
        camera.SetWindowCenter(0., 2. * projection.center_y - 1.)
        camera.SetClippingRange(.55, projection.far)
        if not self.window.GetShowWindow():
            self.window.SetShowWindow(True)
        self.window.Render()

    def hide(self):
        self.window.SetShowWindow(False)

    def close(self):
        self.window.Finalize()
