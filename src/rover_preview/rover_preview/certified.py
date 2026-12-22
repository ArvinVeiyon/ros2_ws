"""Acceptance rules for /preview/certified_costmap (rover_preview_layers/CertifyLayer). Pure.

One CertifiedCostmap = one costmap update: its final grid plus the mask generation
GenerationMaskLayer wrote in THAT update (Codex review 2026-12-23: bind the generation at
the producer, never infer it from timing or cells).

  * replay: within one costmap `instance`, `seq` must strictly increase; an equal or older
    seq is dropped. A new instance (costmap restarted) starts its own sequence.
  * identity: an update proves OUR mask only if generation, request_id, epoch and
    session_id all match -- checked on every snapshot, not once.
"""


class CertifiedTracker:
    def __init__(self):
        self.latest = None
        self._seq = {}           # instance -> last accepted seq

    def accept(self, m):
        """Returns True if `m` became the latest update, False if it was a replay."""
        last = self._seq.get(m.instance)
        if last is not None and m.seq <= last:
            return False
        self._seq[m.instance] = m.seq
        self.latest = m
        return True

    @staticmethod
    def is_ours(m, gen, key):
        """key = (request_id, epoch, session_id) as published with the mask."""
        return m is not None and bool(gen) and m.generation == gen and \
            (m.request_id, int(m.epoch), m.session_id) == key
