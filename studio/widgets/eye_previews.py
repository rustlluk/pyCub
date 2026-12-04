"""Eye camera controls shared by the Studio programming modes."""
from PySide6.QtWidgets import QHBoxLayout, QPushButton, QWidget

from studio.i18n import I18nManager
from studio.sim_bridge import SimProcessSupervisor
from studio.widgets.flow_layout import FlowLayout
from studio.widgets.viewport import EmbeddedGLViewer, EyeCameraPanel


class EyePreviews(QWidget):
    def __init__(self, supervisor: SimProcessSupervisor, toolbar: FlowLayout):
        super().__init__()
        self.supervisor = supervisor
        self.buttons = {}
        self.panels = {}
        self._active = False
        self._using_viewport = False
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)
        for eye in ("l_eye", "r_eye"):
            button = QPushButton()
            button.setCheckable(True)
            self.buttons[eye] = button
            toolbar.addWidget(button)
            panel = EyeCameraPanel(eye)
            self.panels[eye] = panel
            layout.addWidget(panel)
            panel.hide()
            button.toggled.connect(self._selection_changed)
        self.hide()
        supervisor.eyesUpdated.connect(self._update_sensor_frames)

    @property
    def enabled_eyes(self) -> set[str]:
        return {eye for eye, button in self.buttons.items() if button.isChecked()}

    def _selection_changed(self) -> None:
        enabled = self.enabled_eyes
        for eye, panel in self.panels.items():
            panel.setVisible(eye in enabled)
        self.setVisible(bool(enabled))
        if self._active:
            self.supervisor.set_enabled_eyes(enabled)

    def activate(self) -> None:
        self._active = True
        self.supervisor.set_enabled_eyes(self.enabled_eyes)

    def deactivate(self) -> None:
        self._active = False
        self._set_viewport_preview(False)

    def scene_changed(self, manifest: dict) -> None:
        self._set_viewport_preview(False)
        for eye in manifest.get("configured_eyes", ()):
            if eye in self.buttons:
                self.buttons[eye].setChecked(True)

    def update_frame(self, viewer: EmbeddedGLViewer, frame: dict) -> None:
        poses = frame.get("eye_poses", {})
        rendered = set()
        for eye, pose in poses.items():
            if eye in self.buttons and self.buttons[eye].isChecked():
                images = viewer.render_eye(*pose)
                if images is not None:
                    self.panels[eye].update_eye_frames(*images)
                    rendered.add(eye)
        self._set_viewport_preview(bool(rendered) and rendered == poses.keys())

    def _set_viewport_preview(self, enabled: bool) -> None:
        if self._using_viewport != enabled:
            if self.supervisor.send_command({"cmd": "viewport_eye_preview", "enabled": enabled}):
                self._using_viewport = enabled

    def _update_sensor_frames(self, eyes: dict) -> None:
        if self._active and not self._using_viewport:
            for eye in self.enabled_eyes.intersection(eyes):
                self.panels[eye].update_eye_frames(eyes[eye].get("rgb"), eyes[eye].get("depth"))

    def apply_theme(self, theme: str) -> None:
        for panel in self.panels.values():
            panel.apply_theme(theme)

    def retranslate_ui(self, i18n: I18nManager) -> None:
        for eye, button in self.buttons.items():
            title = i18n.t(f"show_{eye}")
            button.setText(title)
            self.panels[eye].title_label.setText(title)
