"""Paint the estimator's measurements on the exact D455 RGB frame it used."""

HOLD_S = 2.


class FastenView:
    def __init__(self):
        self.side = ""
        self.remaining = 0.

    def show(self, corner, rgb, result):
        import cv2
        import numpy as np

        from ..mount.sensors import image_window
        from common.fasten.config import COUNT

        image = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        for u, v in result.get("tips_px", ()):
            if np.isfinite((u, v)).all() and 0 <= u < image.shape[1] and 0 <= v < image.shape[0]:
                pixel = (round(u), round(v))
                cv2.circle(image, pixel, 11, (18, 25, 18), -1, cv2.LINE_AA)
                cv2.circle(image, pixel, 7, (64, 255, 64), -1, cv2.LINE_AA)

        ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 88])
        if not ok:
            raise RuntimeError("could not encode the D455 frame")
        self.side = corner[-1]
        if "tips_px" in result:
            text = f"{corner}   Stud tips {result['record']['matched_studs']}/{COUNT}"
        else:
            text = f"{corner}   Stud-tip overlay unavailable"
        image_window(f"fasten:{self.side}", f"Fasten D455 {self.side}", True, text, jpeg.tobytes())
        self.remaining = HOLD_S

    def tick(self, dt):
        if self.remaining > 0.:
            self.remaining -= dt
            if self.remaining <= 0.:
                self.hide()

    def hide(self):
        if self.side:
            from ..mount.sensors import image_window

            image_window(f"fasten:{self.side}", f"Fasten D455 {self.side}", False)
            self.side = ""
            self.remaining = 0.
