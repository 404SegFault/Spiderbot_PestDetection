"""Control: the operator's start and pause, and what the inspection is doing."""
from __future__ import absolute_import, division

import threading
from contextlib import contextmanager

import rospy


class Paused(Exception):
    """The operator took over, or asked to pause."""


class Control(object):
    """Who's in charge, and what the inspection is doing.

    The inspection runs in a worker thread (start()); the operator pauses it from ROS
    callbacks (request_pause()). Pausing only raises a flag: the worker notices at its next
    check_pause(), which it calls at least every 0.1 s, and that raises Paused.

    state is standby (not started yet), starting, planning, inspecting, checking, found,
    probing, recovering, returning, saving, done, paused or stopped (gave up on an error).
    text says the same for the phone, and step is (spot, spots) on the current route."""

    def __init__(self, on_change, on_pause):
        self.on_change = on_change  # after every state change (publishes the status)
        self.on_pause = on_pause    # when the worker stops for a pause (cancels navigation goals)
        self.start_lock = threading.Lock()
        self.state_lock = threading.Lock()  # orders the operator's pause against the worker's state updates
        self.worker, self.pause_requested, self.started, self.finished = None, False, False, False
        self.state, self.text, self.step = "standby", "", (0, 0)

    def running(self):
        """The worker thread is alive (it may still be winding down after a pause)."""
        return self.worker is not None and self.worker.is_alive()

    def auto(self):
        """The inspection is driving the robot."""
        return self.running() and not self.pause_requested

    def start(self, run, reset):
        """Start or resume the inspection: run() in the worker thread. After a finished
        inspection, call reset() and start a new one. Returns (success, message)."""
        worker = self.worker
        if worker is not None and worker.is_alive() and self.pause_requested:
            worker.join(5.0)  # paused a moment ago and still winding down: let it, then resume
        with self.start_lock:
            if self.running():
                if self.pause_requested:
                    return False, "Still pausing, try again"
                return True, "Already inspecting"
            resume = self.started and not self.finished
            if self.finished:  # the last inspection finished: start a new one from scratch
                reset()
                self.finished = False
            self.started, self.pause_requested = True, False
            self.worker = threading.Thread(target=run)
            self.worker.daemon = True
            self.worker.start()
        return True, "Inspection resumed" if resume else "Inspection started"

    def request_pause(self, text):
        """The operator paused the inspection or took over; the worker stops at its next check."""
        with self.state_lock:
            if not self.running() or self.pause_requested:
                return
            self.pause_requested = True
        self.set_state("paused", text)

    def check_pause(self):
        """For the worker: raises Paused if the operator asked it to stop."""
        if self.pause_requested:
            self.on_pause()
            raise Paused()

    def set_state(self, state, text, step=None):
        with self.state_lock:
            if self.pause_requested and state not in ("paused", "stopped", "done"):
                return  # paused: keep saying why (e.g. not "checking" again after a sign check)
            self.state, self.text = state, text
            if step is not None:
                self.step = step
        rospy.loginfo("Inspection: %s", text)
        self.on_change()

    @contextmanager
    def doing(self, state, text):
        """Show state/text while the body runs, then go back to what it said before. If the
        body raises (a pause, an error), the state is left for whoever handles that."""
        previous = (self.state, self.text)
        self.set_state(state, text)
        yield
        self.set_state(*previous)

    def finish(self, text):
        """The inspection is done; the next start() begins a new one."""
        self.finished = True
        self.set_state("done", text)

    def sleep(self, seconds, stop_for=None):
        """Wait, staying responsive to the operator and, if given, to stop_for (see
        Navigator.go)."""
        end = rospy.get_time() + seconds
        while rospy.get_time() < end and not rospy.is_shutdown():
            self.check_pause()
            if stop_for is not None and stop_for.pending():
                stop_for.handle()
            rospy.sleep(0.1)
