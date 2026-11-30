"""Patch the official sim's game_control/service.py so the scene injector (gym.py) gets each world frame and, while a
scene file is loaded, replaces the referee rules. The patch adds six lines before the rules update; nothing else changes."""

ANCHOR = "            self.rules.update(self.controller, world, dt)\n"
HOOK = ("            from extensions.game_control.gym import Gym\n"
        "            self._gym = getattr(self, \"_gym\", None) or Gym(self)\n"
        "            if self._gym.step(world, frame_time):\n"
        "                self.controller.seek(0.0)\n"
        "                self.controller.maybe_publish()\n"
        "                return\n")


def patch(src):
    """The patched service.py source. Raises ValueError if the anchor line is not there exactly once (another sim
    version) or the file is patched already."""
    if HOOK in src:
        raise ValueError("service.py is patched already")
    if src.count(ANCHOR) != 1:
        raise ValueError(f"anchor line found {src.count(ANCHOR)} times, expected once: this sim version needs a new patch")
    return src.replace(ANCHOR, HOOK + ANCHOR)
