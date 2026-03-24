from __future__ import annotations

from dataclasses import dataclass

from pynput import keyboard


@dataclass
class KeyState:
    follow_active: bool = False
    should_quit: bool = False


class KeyboardGate:
    """按住 g 跟随，松开 g 停止，按 q 退出。"""

    def __init__(self) -> None:
        self.state = KeyState()
        self._listener = keyboard.Listener(
            on_press=self._on_press,
            on_release=self._on_release,
        )

    def start(self) -> None:
        self._listener.start()

    def stop(self) -> None:
        self._listener.stop()

    def _on_press(self, key: keyboard.KeyCode | keyboard.Key) -> None:
        try:
            if key.char == "g":
                self.state.follow_active = True
            elif key.char == "q":
                self.state.should_quit = True
        except AttributeError:
            return

    def _on_release(self, key: keyboard.KeyCode | keyboard.Key) -> None:
        try:
            if key.char == "g":
                self.state.follow_active = False
        except AttributeError:
            return
