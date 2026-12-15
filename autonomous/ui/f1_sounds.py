"""Station 2's F1 sounds (decisions 054, 055), in the operator process.

The sounds are the owner's own WAVs in AUDIO_DIR/F1_DIR, named in F1_FILES;
nothing is generated. F1Schedule picks when and which: a random moment
F1_INTERVAL_S after the last sound started (or after the mode was picked), a
random sound never the same twice in a row. The announcer plays them through
its own player, never over a phrase, while the Manual Course mode is selected
and the robot is in IDLE.
"""
import random


class F1Schedule:
    """When the next F1 sound is due, and which it is."""

    def __init__(self, cfg, names, rng=None):
        self.cfg, self.names = cfg, list(names)
        self.rng = rng or random.Random()
        self.due_t, self.last = None, None

    def start(self, now):
        # The mode was picked: the first sound F1_INTERVAL_S from now.
        self.due_t = now + self.rng.uniform(*self.cfg.F1_INTERVAL_S)

    def stop(self):
        self.due_t = None

    def due(self, now):
        return self.due_t is not None and now >= self.due_t and bool(self.names)

    def take(self, now):
        # The sound to play now (never the last one again, if there is
        # another); the next is due F1_INTERVAL_S after this one starts.
        choices = [n for n in self.names if n != self.last] or self.names
        self.last = self.rng.choice(choices)
        self.due_t = now + self.rng.uniform(*self.cfg.F1_INTERVAL_S)
        return self.last
