"""Stop by the planned cohort, including queued demand that SUMO has not inserted."""
from config import HZ, STOP_AFTER_COHORT


class Completion:
    def __init__(self, rows, window, cohort=STOP_AFTER_COHORT):
        self.end_tick = window.end * HZ
        self.mode = "cohort" if cohort else "full"
        # Warm-up arrivals can pass the stop line in the main window. Include
        # them so all clock balances, headways and vehicle pairs stay complete.
        self.pending = {r.vid for r in rows if not cohort or r.tick < self.end_tick}
        self.required = len(self.pending)

    def update(self, tick, arrived):
        self.pending.difference_update(arrived)
        return tick >= self.end_tick and not self.pending

    def verify(self, tick, trips, rows):
        missing = [r.vid for r in rows
                   if (self.mode == "full" or r.tick < self.end_tick)
                   and (r.vid not in trips or trips[r.vid].exit is None)]
        if tick < self.end_tick or self.pending or missing:
            raise RuntimeError(f"截至 {tick/HZ:g} s 尚未完成目标行程，"
                               f"缺失 {len(missing)} 辆 {missing[:5]}，请核查 DRAIN 和到达事件。")
        return dict(mode=self.mode, required=self.required,
                    background_planned=len(rows)-self.required)
