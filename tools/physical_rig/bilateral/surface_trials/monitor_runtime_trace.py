"""Bounded diagnostic storage; never controls a monitor or sends a command.

Records host clocks, not device application times. The executor adapter retains
Humble's take/return behavior and only observes metadata otherwise discarded.
Diagnostic failures disable recording; delegated exceptions still propagate.
"""
from array import array
import time


class IntRing:
    def __init__(self, capacity, width):
        if type(capacity) is not int or not 1 <= capacity <= 8192:
            raise ValueError('Bounded positive capacity required')
        if type(width) is not int or not 1 <= width <= 16:
            raise ValueError('Bounded positive width required')
        self.capacity, self.width, self.total = capacity, width, 0
        self.values = array('q', [0]) * (capacity * width)

    def append(self, row):
        if len(row) != self.width:
            raise ValueError('Trace row width differs')
        offset = (self.total % self.capacity) * self.width
        for i, value in enumerate(row):
            self.values[offset+i] = value
        self.total += 1

    def report(self):
        start = max(0, self.total-self.capacity)
        return dict(total=self.total, retained=self.total-start,
                    overwritten=start, width=self.width,
                    rows=[list(self.values[(i % self.capacity)*self.width:
                         (i % self.capacity+1)*self.width]) for i in range(start, self.total)])


class RuntimeTrace:
    LABELS = {1: 'critical', 2: 'source', 3: 'raw_rx', 4: 'raw_tx',
              5: 'c_feedback', 6: 'ab_feedback', 7: 'main', 8: 'native',
              9: 'tick', 10: 'loop_interval', 11: 'callback_A',
              12: 'callback_B', 13: 'callback_C', 14: 'other_callback'}

    def __init__(self, wall=time.monotonic_ns, cpu=time.thread_time_ns,
                 stage_capacity=2048, feedback_capacity=2048):
        self.wall, self.cpu = wall, cpu
        self.stages = IntRing(stage_capacity, 6)
        self.feedback_rows = IntRing(feedback_capacity, 11)
        self.stats = array('q', [0]) * (16*5)
        self.open = [None] * 16
        self.latest_take = [None] * 4
        self.latest_feedback = [None] * 4
        self.peak_feedback = [None] * 4
        self.feedback_stats = array('q', [0]) * 12
        self.peak_stage = [None] * 16
        self.loop_token = None
        self.frozen = False
        self.fault = None
        self.stop = None

    def fail(self, error):
        if self.fault is None:
            self.fault = type(error).__name__

    def enter(self, tag):
        if self.frozen or self.fault is not None:
            return None
        try:
            if tag not in self.LABELS or self.open[tag] is not None:
                raise ValueError('Unknown or recursive trace stage')
            token = (self.wall(), self.cpu())
            self.open[tag] = token
            return token
        except BaseException as error:
            self.fail(error)
            return None

    def leave(self, tag, token):
        if token is None or self.frozen or self.fault is not None:
            return
        try:
            wall, cpu = self.wall(), self.cpu()
            if self.open[tag] != token or wall < token[0] or cpu < token[1]:
                raise ValueError('Trace clock/token changed')
            self.open[tag] = None
            elapsed, used = wall-token[0], cpu-token[1]
            off = tag*5
            self.stats[off] += 1
            self.stats[off+1] += elapsed
            self.stats[off+2] += used
            record = (tag, token[0], wall, elapsed, used, self.stats[off])
            if elapsed > self.stats[off+3]:
                self.peak_stage[tag] = record
            self.stats[off+3] = max(self.stats[off+3], elapsed)
            self.stats[off+4] = max(self.stats[off+4], used)
            self.stages.append(record)
        except BaseException as error:
            self.fail(error)

    def invoke(self, tag, function, *args, **kwargs):
        token = self.enter(tag)
        try:
            return function(*args, **kwargs)
        finally:
            self.leave(tag, token)

    def loop(self):
        self.leave(10, self.loop_token)
        self.loop_token = self.enter(10)

    def take(self, message, info):
        if self.frozen or self.fault is not None:
            return
        try:
            if not hasattr(message, 'receive_time'):
                return
            axis = message.motor_id
            if axis not in (1, 2, 3):
                raise ValueError('Unknown feedback axis')
            self.latest_take[axis] = (message.feedback_count, self.wall(),
                int(info.get('source_timestamp', 0)), int(info.get('received_timestamp', 0)))
        except BaseException as error:
            self.fail(error)

    def feedback(self, axis, message, callback_now, ros_clock):
        if self.frozen or self.fault is not None:
            return
        try:
            taken = self.latest_take[axis]
            if taken is None or taken[0] != message.feedback_count:
                raise ValueError('Feedback callback lacks same-message take')
            before = self.wall()
            ros = ros_clock()
            after = self.wall()
            row = (axis, message.feedback_count, round(message.receive_time*1e9),
                   round(callback_now*1e9), taken[1], taken[2], taken[3],
                   before, ros, after, self.cpu())
            self.feedback_rows.append(row)
            self.latest_feedback[axis] = row
            age = row[3]-row[2]
            off = axis*3
            self.feedback_stats[off] += 1
            self.feedback_stats[off+1] += age
            self.feedback_stats[off+2] += int(age >= 20000000)
            previous = self.peak_feedback[axis]
            if previous is None or age > previous[3]-previous[2]:
                self.peak_feedback[axis] = row
        except BaseException as error:
            self.fail(error)

    def freeze(self, reason, monitor_now):
        if self.frozen:
            return
        try:
            self.stop = dict(reason=reason, monitor_now=monitor_now,
                             wall_ns=self.wall(), thread_cpu_ns=self.cpu())
        except BaseException as error:
            self.fail(error)
        self.frozen = True

    def report(self):
        return dict(schema=1, valid=self.fault is None, fault=self.fault,
            frozen=self.frozen, stop=self.stop,
            fixed_storage_bytes=sum(len(x)*x.itemsize for x in
                (self.stages.values, self.feedback_rows.values, self.stats, self.feedback_stats)),
            stage_columns=['tag','begin_ns','end_ns','wall_ns','thread_cpu_ns','ordinal'],
            feedback_columns=['axis','count','acquired_ns','callback_ns','take_ns',
                'rmw_source_ns','rmw_received_ns','bridge_before_ns','ros_clock_ns',
                'bridge_after_ns','thread_cpu_ns'],
            stages=self.stages.report(), feedback=self.feedback_rows.report(),
            statistics={self.LABELS[tag]:dict(count=self.stats[tag*5],
                total_wall_ns=self.stats[tag*5+1], total_cpu_ns=self.stats[tag*5+2],
                maximum_wall_ns=self.stats[tag*5+3],maximum_cpu_ns=self.stats[tag*5+4])
                for tag in self.LABELS},
            unfinished_at_freeze={self.LABELS[tag]:token for tag,token in enumerate(self.open)
                                  if token is not None},
            latest_feedback={axis:row for axis,row in enumerate(self.latest_feedback) if row is not None},
            peak_feedback={axis:row for axis,row in enumerate(self.peak_feedback) if row is not None},
            feedback_statistics={axis:dict(count=self.feedback_stats[axis*3],
                total_age_ns=self.feedback_stats[axis*3+1],over20ms=self.feedback_stats[axis*3+2])
                for axis in (1,2,3)},
            peak_stage={self.LABELS[tag]:row for tag,row in enumerate(self.peak_stage) if row is not None},
            scope='Host timing diagnostics only. RMW timestamps need the saved ROS/steady bridge; '
                  'no device sampling/application time. Fixed rings overwrite old diagnostics, '
                  'never control evidence. Recording freezes at first original STOP decision. '
                  'Instrumentation overhead must be assessed independently.')


def instrument_executor(base, trace):
    class ObservedExecutor(base):
        def _take_subscription(self, sub):
            # Original installed Humble executor body, with one observation.
            with sub.handle:
                msg_info = sub.handle.take_message(sub.msg_type, sub.raw)
                if msg_info is not None:
                    trace.take(msg_info[0], msg_info[1])
                    return msg_info[0]
            return None
    return ObservedExecutor
