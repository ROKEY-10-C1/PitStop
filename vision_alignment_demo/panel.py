"""Isaac Sim panel for the D455 pair, fitted points and ALIGN errors."""

import cv2
import numpy as np
import omni.ui as ui
from scipy.spatial.transform import Rotation

from wheel_fasten_sim.monitor import image_panes, usable_points
from wheel_fasten_sim.pose_estimator import project

from vision_alignment_demo import settings as cfg


class Panel:
    def __init__(self, mode):
        self.requested_mode = mode
        self.record_requested = False
        self.window = ui.Window("Vision ALIGN", width=890, height=310, padding_x=10, padding_y=8)
        self.window.deferred_dock_in("Content", ui.DockPolicy.CURRENT_WINDOW_IS_ACTIVE)
        self.providers = (ui.ByteImageProvider(), ui.ByteImageProvider())
        with self.window.frame:
            with ui.HStack(spacing=12):
                for provider, title in zip(self.providers, ("D455 RGB", "D455 Depth")):
                    with ui.VStack(spacing=4, width=ui.Fraction(1)):
                        ui.Label(title, height=18)
                        ui.ImageWithProvider(provider, height=ui.Fraction(1),
                                             fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT)
                with ui.VStack(width=310, spacing=5):
                    with ui.HStack(height=28, spacing=6):
                        ui.Button("Track hub", clicked_fn=lambda: self.request("hub"))
                        ui.Button("Track wheel", clicked_fn=lambda: self.request("wheel"))
                    self.record_button = ui.Button("Record 15s", height=28, clicked_fn=self.request_record)
                    self.record_state = ui.Label("", height=20)
                    self.state = ui.Label("", height=22)
                    self.position = ui.Label("", height=18)
                    self.orientation = ui.Label("", height=18)
                    self.errors = ui.Label("", height=18)
                    self.distance = ui.Label("", height=18)
        self.clear("Waiting for D455")

    def request_record(self):
        self.record_requested = True

    def request(self, mode):
        self.requested_mode = mode

    def clear(self, message):
        blank = np.full((240, 320, 3), (17, 23, 30), np.uint8)
        self.show_images(blank, blank)
        self.show_state(message)

    def show_images(self, rgb, depth):
        for provider, image in zip(self.providers, (rgb, depth)):
            small = cv2.resize(image, (320, 240), interpolation=cv2.INTER_AREA)
            rgba = cv2.cvtColor(small, cv2.COLOR_RGB2RGBA)
            provider.set_bytes_data(bytearray(rgba.tobytes()), [320, 240])

    def show_frame(self, rgb, depth, result, k):
        empty = np.empty((0, 2))
        measured = (empty if result.measured_feature_points is None
                    else project(result.measured_feature_points, k))
        fitted = empty if not result.valid else project(result.fitted_feature_points, k)
        rgb, depth = image_panes(({}, rgb, depth, measured, empty, fitted), correction=None)
        optical_center = tuple(np.rint(k[:2, 2]).astype(int))
        for pane in (rgb, depth):
            cv2.drawMarker(pane, optical_center, (136, 193, 250), cv2.MARKER_CROSS, 30, 1, cv2.LINE_AA)
        if result.valid:
            projected = usable_points(project(result.position_xyz[None], k))
            if len(projected):
                center = tuple(projected[0].round().astype(int))
                for pane in (rgb, depth):
                    cv2.drawMarker(pane, center, (250, 250, 255), cv2.MARKER_CROSS, 16, 2, cv2.LINE_AA)
        self.show_images(rgb, depth)

    def show_state(self, message, target=None, alignment=None, fps=None):
        self.state.text = message if fps is None else f"{message}    |    {fps:.1f} FPS"
        if target is None or alignment is None:
            self.position.text = "World XYZ   —"
            self.orientation.text = "World RPY   —"
            self.errors.text = "Optical center / Normal / Phase   —"
            self.distance.text = "Lens distance   —"
            return
        x, y, z = target.center
        roll, pitch, yaw = Rotation.from_matrix(target.rotation).as_euler("xyz", degrees=True)
        self.position.text = f"World XYZ   {x:+.3f}, {y:+.3f}, {z:+.3f} m"
        self.orientation.text = f"World RPY   {roll:+.1f}, {pitch:+.1f}, {yaw:+.1f}°"
        self.errors.text = (f"Optical center  {1000 * alignment.center_m:.2f} mm    "
                            f"Normal  {alignment.normal_deg:.2f}°    Phase  {alignment.phase_deg:.2f}°")
        self.distance.text = (f"Lens distance  {1000 * alignment.distance_m:.1f} / "
                              f"{1000 * cfg.DEFAULT_OBSERVATION_DISTANCE:.0f} mm")
