"""Manual command sampling at the physics tick boundary."""
DRIVE_KEYS = frozenset(('w','a','s','d','up','down','left','right','q','e'))
MOTION_KEYS = frozenset('ijkluo')


class ManualInput:
    def __init__(self):
        self.held = set()
        self.pending = set()

    def clear(self):
        self.held.clear()
        self.pending.clear()

    def press(self,key):
        if key not in self.held and key in DRIVE_KEYS:
            self.pending.add(key)
        self.held.add(key)

    def release(self,key):
        self.held.discard(key)

    def sample(self,chassis):
        # Preserve a tap shorter than one 50 ms tick exactly once. Do not
        # synthesize a queue of repeat presses while the renderer is busy.
        k = self.held | self.pending
        self.pending.clear()
        forward = bool(k&{'w','up'})-bool(k&{'s','down'})
        steer = bool(k&{'a','left'})-bool(k&{'d','right'})
        v = forward*(.08 if 'e' in k else .29)
        turn = steer*.22
        # Manual neutral engages the drive brake. Automated belt plans keep
        # the normal acceleration and coasting model.
        if not v or v*chassis.speed<0:
            chassis.speed=0.
        if not turn or turn*chassis.turn<0:
            chassis.turn=0.
        return v-turn,v+turn,.09 if 'e' in k else 0,'q' in k
