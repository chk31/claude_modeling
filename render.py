"""
プレビュー PNG 描画 (VTK オフスクリーン + matplotlib でレイアウト/日本語ラベル)

必要: vtk, matplotlib。ヘッドレス環境では OSMesa か EGL が必要
(Ubuntu: apt install libosmesa6 libegl1)。
"""
import os

import numpy as np
import vtk
from vtk.util.numpy_support import vtk_to_numpy

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import logging
logging.getLogger("matplotlib.font_manager").setLevel(logging.ERROR)
plt.rcParams["font.family"] = ["IPAGothic", "IPAPGothic", "Noto Sans CJK JP", "DejaVu Sans"]

VIEWS = {
    # name: (カメラ位置の方向, 画面の上方向)。使用者は +Y 側 (手前) に立つ
    "front": ((0, 1, 0), (0, 0, 1)),     # 正面 (手前 +Y から)
    "back": ((0, -1, 0), (0, 0, 1)),     # 背面 (-Y から)
    "side": ((1, 0, 0), (0, 0, 1)),      # 側面 (+X から)
    "top": ((0, 0, 1), (0, 1, 0)),       # 上面
    "iso": ((0.9, 1.3, 0.8), (0, 0, 1)),
    "iso2": ((-1.0, 0.9, 0.5), (0, 0, 1)),
    "print": ((1, -1.2, 0.9), (0, 0, 1)),
}
VIEW_LABEL = {"front": "正面 (手前 +Y から)", "back": "背面 (−Y から)", "side": "側面 (+X 方向から)",
              "top": "上面 (+Z 方向から)", "iso": "等角", "iso2": "等角 (左手前から)", "print": "印刷姿勢"}


def _polydata(shape, tol=0.05):
    verts, tris = shape.tessellate(tol, 0.2)
    pts = vtk.vtkPoints()
    for v in verts:
        pts.InsertNextPoint(v.x, v.y, v.z)
    cells = vtk.vtkCellArray()
    for t in tris:
        cells.InsertNextCell(3)
        for i in t:
            cells.InsertCellPoint(i)
    pd = vtk.vtkPolyData()
    pd.SetPoints(pts)
    pd.SetPolys(cells)
    return pd


def render(items, view="iso", size=(900, 900), bounds=None, edges=True, zoom=1.0):
    """
    items: [(cq.Shape, (r,g,b), opacity), ...]
    戻り値: (H, W, 3) uint8
    """
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    for shape, color, opac in items:
        pd = _polydata(shape)
        nrm = vtk.vtkPolyDataNormals()
        nrm.SetInputData(pd)
        nrm.SetFeatureAngle(35)
        nrm.SplittingOn()
        m = vtk.vtkPolyDataMapper()
        m.SetInputConnection(nrm.GetOutputPort())
        a = vtk.vtkActor()
        a.SetMapper(m)
        p = a.GetProperty()
        p.SetColor(*color)
        p.SetOpacity(opac)
        p.SetAmbient(0.25)
        p.SetDiffuse(0.75)
        p.SetSpecular(0.15)
        ren.AddActor(a)
        if edges and opac > 0.5:
            fe = vtk.vtkFeatureEdges()
            fe.SetInputData(pd)
            fe.BoundaryEdgesOn()
            fe.FeatureEdgesOn()
            fe.SetFeatureAngle(35)
            fe.ManifoldEdgesOff()
            fe.NonManifoldEdgesOff()
            em = vtk.vtkPolyDataMapper()
            em.SetInputConnection(fe.GetOutputPort())
            em.ScalarVisibilityOff()
            ea = vtk.vtkActor()
            ea.SetMapper(em)
            ea.GetProperty().SetColor(0.1, 0.1, 0.1)
            ea.GetProperty().SetLineWidth(1.2)
            ren.AddActor(ea)
    d, up = VIEWS[view]
    cam = ren.GetActiveCamera()
    cam.ParallelProjectionOn()
    if bounds is None:
        ren.ResetCamera()
        b = ren.ComputeVisiblePropBounds()
    else:
        b = bounds
    c = ((b[0] + b[1]) / 2, (b[2] + b[3]) / 2, (b[4] + b[5]) / 2)
    dn = np.array(d, float)
    dn /= np.linalg.norm(dn)
    diag = np.linalg.norm([b[1] - b[0], b[3] - b[2], b[5] - b[4]])
    cam.SetFocalPoint(*c)
    cam.SetPosition(*(np.array(c) + dn * diag * 3))
    cam.SetViewUp(*up)
    ren.ResetCameraClippingRange()
    # 投影範囲: バウンディングボックス 8 頂点を画面座標に投影して決める
    upv = np.array(up, float)
    upv = upv - dn * np.dot(upv, dn)
    upv /= np.linalg.norm(upv)
    rgt = np.cross(upv, dn)
    corners = np.array([[x, y, z] for x in b[:2] for y in b[2:4] for z in b[4:]]) - np.array(c)
    w = np.ptp(corners @ rgt)
    h = np.ptp(corners @ upv)
    aspect = size[0] / size[1]
    cam.SetParallelScale(max(h, w / aspect) / 2 * 1.08 / zoom)
    light = vtk.vtkLight()
    light.SetLightTypeToCameraLight()
    light.SetPosition(0.3, 0.6, 1)
    ren.AddLight(light)
    rw = vtk.vtkRenderWindow()
    rw.SetOffScreenRendering(1)
    rw.AddRenderer(ren)
    rw.SetSize(*size)
    rw.SetMultiSamples(8)
    rw.Render()
    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(rw)
    w2i.ReadFrontBufferOff()
    w2i.Update()
    img = w2i.GetOutput()
    wd, ht, _ = img.GetDimensions()
    arr = vtk_to_numpy(img.GetPointData().GetScalars()).reshape(ht, wd, -1)[::-1, :, :3]
    rw.Finalize()
    return arr.copy()


def three_view(items, title, path, extra_text=None, print_items=None, print_title="印刷姿勢 (Z = 積層方向, ベッド = 下面)",
               print_view="print"):
    """正面/側面/上面/等角 (+印刷姿勢) を 1 枚に"""
    views = ["front", "side", "top", "iso"]
    n = len(views) + (1 if print_items else 0)
    cols = 3 if n > 4 else 2
    rows = int(np.ceil(n / cols))
    fig, axes = plt.subplots(rows, cols, figsize=(5.2 * cols, 5.2 * rows))
    axes = np.atleast_1d(axes).ravel()
    for ax, v in zip(axes, views):
        ax.imshow(render(items, v, size=(700, 700)))
        ax.set_title(VIEW_LABEL[v], fontsize=11)
        ax.axis("off")
    k = len(views)
    if print_items:
        ax = axes[k]
        ax.imshow(render(print_items, print_view, size=(700, 700)))
        ax.set_title(print_title, fontsize=11)
        ax.axis("off")
        k += 1
    for ax in axes[k:]:
        ax.axis("off")
    if extra_text:
        axes[-1].text(0.02, 0.98, extra_text, va="top", ha="left", fontsize=10, transform=axes[-1].transAxes,
                      family=plt.rcParams["font.family"])
    fig.suptitle(title, fontsize=14)
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)
    return path
