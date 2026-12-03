"""The presentation camera for the cell GUI and replay."""

from pxr import Gf, Usd, UsdGeom

from common.cell.process import CELL_DOCK_X


def hide_viewport_controls(window):
    # Match the viewport's built-in Hide UI treatment without hiding sensor windows.
    for name, category in (("Menubar", "menubar"), ("Axis", "guide")):
        layer = window._find_viewport_layer(name, category)
        if layer is not None:
            layer.visible = False
    window.dock_tab_bar_enabled = False


def frame_cell(stage):
    import omni.ui as ui
    from omni.kit.mainwindow import get_main_window
    from omni.kit.viewport.utility import get_active_viewport_and_window

    viewport, window = get_active_viewport_and_window()
    if viewport is None:
        return
    path = "/World/CaptureCamera"
    # The left front quarter (+Y) keeps the near front wheel left of the sensor cards.
    eye = Gf.Vec3d(CELL_DOCK_X + 5.5, 5.6, 3.5)
    target = Gf.Vec3d(CELL_DOCK_X - .35, .35, 1.)
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        camera = UsdGeom.Camera.Define(stage, path)
        camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())
        camera.CreateFocalLengthAttr(27.)
    viewport.camera_path = path
    main = get_main_window()
    main.get_main_menu_bar().visible = False
    main.get_status_bar_frame().visible = False
    for editor in ui.Workspace.get_windows():
        if editor.title not in (window.title, "DockSpace"):
            editor.visible = False
    window.undock()
    window.flags |= (ui.WINDOW_FLAGS_NO_TITLE_BAR | ui.WINDOW_FLAGS_NO_SCROLLBAR |
                     ui.WINDOW_FLAGS_NO_RESIZE | ui.WINDOW_FLAGS_NO_MOVE | ui.WINDOW_FLAGS_NO_DOCKING)
    hide_viewport_controls(window)

    size = None

    def resize():
        nonlocal size
        current = (ui.Workspace.get_main_window_width(), ui.Workspace.get_main_window_height())
        if current != size:
            size = current
            window.position_x = window.position_y = 0
            window.width, window.height = size
            from cell_runtime.mount.sensors import arrange_windows

            arrange_windows()

    return resize
