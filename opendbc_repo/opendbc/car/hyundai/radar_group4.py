"""Denso DNMWR006 front radar object identities."""

GROUP4_SLOTS = 8
GROUP4_NEW_OBJECT = 0x10

# Keep IDs positive, exactly representable as float32 and ordered by CAN slot.
# Reserve a separate block per slot so a new target cannot inherit another
# slot's motion history. The CAN slot itself still indexes RadarInterface.pts.
GROUP4_TRACK_IDS = range(1 << 23, 1 << 24)
GROUP4_IDS_PER_SLOT = len(GROUP4_TRACK_IDS) // GROUP4_SLOTS


class Group4TrackIds:
  def __init__(self):
    self.generations = [0] * GROUP4_SLOTS
    self.counters: list[int | None] = [None] * GROUP4_SLOTS

  def update(self, slot: int, counter: int, state: int, flags: int) -> int:
    # In recorded scans 0x10 marks a likely slot reassignment, even when
    # state stays at 3. Keep the new measurement and start a fresh filter.
    if self.counters[slot] != counter and state == 3 and flags & GROUP4_NEW_OBJECT:
      self.generations[slot] = (self.generations[slot] + 1) % GROUP4_IDS_PER_SLOT
    self.counters[slot] = counter
    return GROUP4_TRACK_IDS.start + slot * GROUP4_IDS_PER_SLOT + self.generations[slot]
