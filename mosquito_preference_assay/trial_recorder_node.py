"""Own both bags, so recording begins at the TRIGGER and ends with the TRIAL.

    trigger    ──> both bags start: the assay topics, and the camera feeds
    trial ends ──> both closed, the assay bag after a short grace so the
                   final `phase: complete` message lands in it

Nothing is written while the rig sits armed waiting for an animal, and nothing
after the trial -- so the display can be held up between animals
(`hold_after_trial`) without either bag growing.

TWO DIFFERENT RECORDERS, because they have different problems.

*The assay bag is written in-process*, by this node. Spawning `ros2 bag
record` at the trigger costs 170-520 ms before the first message lands:
process start, participant creation, discovery, subscription matching -- all
of it work that could have been done while the rig sat armed doing nothing.
Measured, that lost the first ~0.5 s of a 15 s trial, which is exactly when
the animal is arriving.

So the subscriptions are created at LAUNCH and the callbacks simply drop what
arrives. At the trigger a rosbag2_py writer is opened and assigned, and the
same callbacks begin writing. Nothing to discover, nothing to start:
**measured 2 ms** from trigger to first message written, against 170-520 ms
for the spawned recorder.

Subscribing early means the LATCHED topics need care. experiment_info,
trial_start and stimulus_state are TRANSIENT_LOCAL and are published once,
before the trigger. A spawned recorder receives them on subscribe; this node
subscribed long ago and dropped them. So the latest message on each latched
topic is cached while armed and written first when the bag opens. Get that
wrong and the bag loses the experiment definition, which is far worse than a
slow start.

*The video bag stays a child process.* The same trick would mean subscribing
to ~620 MB/s of camera data for the whole armed period -- however long the
animal takes to arrive -- which is the cost the trigger-start design exists to
avoid. It keeps its 170-520 ms.

That estimate did not hold up. In the 172 trials recorded 2026-10-06..11-03,
the spawned video recorder took 0.17-3.6 s (median 0.81 s) to deliver its
first frame. Process start is a steady ~0.19 s; the rest is DDS discovery
of the camera topics, spread evenly over 0-3 s -- the signature of waiting
out Fast DDS's 3 s participant-announcement period. When the video started
more than 1 s late, the offline tracker found the triggering mosquito in only
~30% of trials, against ~70% when it started within 1 s.

So there is a second video mode, `video_mode: snapshot`:

    launch      ──> ONE `ros2 bag record --snapshot-mode` is spawned and
                    subscribes while the rig sits armed. It keeps only the
                    most recent `video_buffer_gb` of frames in RAM (a ring
                    buffer: memory is capped, however long the wait), and
                    writes nothing.
    trigger     ──> nothing to start; the frames are already arriving
    trial ends  ──> /rosbag2_recorder/snapshot writes the buffer, which holds
                    the whole trial plus the seconds BEFORE the trigger, then
                    the recorder is SIGINTed and its folder is moved to
                    <run>/video. The next buffer is spawned once that write is
                    done, so it has the whole animal swap to discover.

Size the buffer for trial + pre-trigger time at the camera rate: two
1440x1080 mono8 feeds are ~311 MB/s at 100 fps, so the 5.5 GB default holds
~17.7 s (15 s trial + ~2.7 s before the trigger; 5.0 GB would leave only ~1 s).
At 200 fps it would hold only ~9 s -- after every trial the node checks what
was written and logs an ERROR if the video starts after the trigger. Peak RAM
is about twice the buffer while a snapshot is written (~11 GB at the
default); at start-up the node warns if that is more than the RAM currently
available. Measured on rosbag2 0.15.12 with synthetic feeds:
memory stays flat at the cap while waiting, the snapshot holds exactly the
last buffer's worth of frames up to the call with no gaps, and frames arriving
after the call are not written.

`spawn` (the old behaviour) stays the default until snapshot mode has been
checked on the rig.

rosbag2 0.15.12 offers no pause/resume service and its keyboard control is
dead under a launch file, so the child recorder is stopped with SIGINT --
never kill, which would leave a bag with no metadata.yaml that `ros2 bag info`
and playback both refuse. The in-process writer has no close() either: it
flushes and writes metadata.yaml when the object is destroyed, so it is
dropped and gc'd deliberately.
"""

import gc
import datetime
import json
import os
import re
import shutil
import signal
import sqlite3
import subprocess
import threading
import time

import rclpy
import rosbag2_py
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rosbag2_interfaces.srv import Snapshot
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Bool, String

# The topics whose first moments matter, subscribed at launch so the trigger
# costs nothing. (topic, type, latched). The trigger topic is added from the
# node's parameters. Everything else in the graph is picked up at the trigger
# instead, where its start-up latency does not matter.
CRITICAL_TOPICS = [
    ("/stimulus_publisher/experiment_info", "std_msgs/msg/String", True),
    ("/stimulus_publisher/trial_start", "std_msgs/msg/String", True),
    ("/stimulus_publisher/stimulus_state", "std_msgs/msg/String", True),
    ("/stimulus_publisher/stimulus_position", "std_msgs/msg/String", False),
]

_LATCHED_QOS = QoSProfile(depth=10,
                          reliability=QoSReliabilityPolicy.RELIABLE,
                          durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
_LIVE_QOS = QoSProfile(depth=100, reliability=QoSReliabilityPolicy.RELIABLE)


class AssayWriter:
    """Pre-subscribed, in-process bag. Subscribe at launch, write from trigger."""

    def __init__(self, node, topics, exclude, enabled=True):
        self.node, self.exclude, self.enabled = node, exclude, enabled
        self.bag_dir = None
        self.writer = None
        self.closed = False
        self.started_at = None
        self.count = 0
        self._known = set()          # topics we have subscribed to
        self._types = {}             # topic -> message type string
        self._latched = {}           # topic -> (raw, stamp_ns), while armed
        self._subs = []

        for topic, type_str, latched in topics:
            self._subscribe(topic, type_str, latched)

    def _subscribe(self, topic, type_str, latched):
        if topic in self._known or not self.enabled:
            return
        try:
            msg_type = get_message(type_str)
        except (ImportError, AttributeError, ValueError) as exc:
            self.node.get_logger().warn(f"cannot record {topic} ({type_str}): {exc}")
            return
        # raw=True hands us the serialized bytes, so nothing is deserialized
        # and re-serialized on the way to disk.
        self._subs.append(self.node.create_subscription(
            msg_type, topic,
            lambda raw, t=topic, lat=latched: self._on_raw(t, raw, lat),
            _LATCHED_QOS if latched else _LIVE_QOS, raw=True))
        self._known.add(topic)
        self._types[topic] = type_str

    def _on_raw(self, topic, raw, latched):
        now = self.node.get_clock().now().nanoseconds
        if self.writer is None:
            # Armed: drop, except that the LAST message on a latched topic has
            # to survive -- it was published once, before the trigger, and will
            # never be sent again.
            if latched:
                self._latched[topic] = (raw, now)
            return
        self.writer.write(topic, raw, now)
        self.count += 1

    def start(self, bag_dir):
        """Open the bag. Runs in the executor thread, so no message can land
        between opening the writer and flushing the latched cache."""
        self.bag_dir = bag_dir
        if self.writer is not None or not self.bag_dir:
            return
        os.makedirs(os.path.dirname(os.path.abspath(self.bag_dir)) or ".",
                    exist_ok=True)
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=self.bag_dir, storage_id="sqlite3"),
                    rosbag2_py.ConverterOptions("cdr", "cdr"))
        for topic in self._known:
            writer.create_topic(rosbag2_py.TopicMetadata(
                name=topic, type=self._types[topic], serialization_format="cdr"))

        # Everything published before the trigger that still matters, in the
        # order it was received.
        for topic, (raw, stamp) in sorted(self._latched.items(),
                                          key=lambda kv: kv[1][1]):
            writer.write(topic, raw, stamp)
            self.count += 1

        self.started_at = time.time()
        self.writer = writer         # single assignment = the switch
        self.node.get_logger().info(
            f"  assay bag -> {self.bag_dir} "
            f"({len(self._latched)} latched messages carried over)")

    def reset(self):
        """Ready for another trial. The SUBSCRIPTIONS stay -- they are the
        whole point of this class, and re-creating them would reintroduce
        the discovery cost at the next trigger. Only the writer state is
        cleared; the latched cache keeps filling from the live
        subscriptions, so the next bag opens with that trial's own
        definition rather than the previous one's."""
        self.writer = None
        self.bag_dir = None
        self.closed = False
        self.started_at = None
        self.count = 0

    def adopt_remaining_topics(self):
        """Pick up everything else in the graph at the trigger. These get the
        start-up latency the critical topics were spared, which is fine --
        /rosout and /parameter_events have no meaningful first 300 ms."""
        if self.writer is None:
            return
        pattern = re.compile(self.exclude) if self.exclude else None
        for topic, types in self.node.get_topic_names_and_types():
            if topic in self._known or not types:
                continue
            if pattern and pattern.search(topic):
                continue             # the camera feeds -- the video bag owns them
            try:
                msg_type = get_message(types[0])
            except (ImportError, AttributeError, ValueError):
                continue
            self.writer.create_topic(rosbag2_py.TopicMetadata(
                name=topic, type=types[0], serialization_format="cdr"))
            self._types[topic] = types[0]
            self._known.add(topic)
            self._subs.append(self.node.create_subscription(
                msg_type, topic,
                lambda raw, t=topic: self._on_raw(t, raw, False),
                _LIVE_QOS, raw=True))

    def stop(self):
        if self.closed:
            return
        self.closed = True
        if self.writer is None:
            return
        held = time.time() - (self.started_at or time.time())
        # No close() on SequentialWriter: it flushes and writes metadata.yaml
        # when destroyed, so drop the reference and force collection.
        self.writer = None
        gc.collect()
        self.node.get_logger().info(
            f"  assay bag closed after {held:.1f} s, {self.count} messages: "
            f"{self.bag_dir}")


class Recorder:
    """One `ros2 bag record` child process -- used for the camera feeds."""

    def __init__(self, node, name, args):
        self.node, self.name, self.args = node, name, args
        self.bag_dir = None
        self.proc = None
        self.started_at = None
        self.closed = False

    def start(self, bag_dir):
        self.bag_dir = bag_dir
        if self.proc is not None or not self.bag_dir:
            return
        os.makedirs(os.path.dirname(os.path.abspath(self.bag_dir)) or ".",
                    exist_ok=True)
        cmd = ["ros2", "bag", "record", "-o", self.bag_dir] + self.args
        self.started_at = time.time()
        # start_new_session: the launch system SIGINTs the whole process
        # group, and this child must be stopped deliberately by us instead.
        self.proc = subprocess.Popen(cmd, start_new_session=True)
        self.node.get_logger().info(
            f"  {self.name} bag -> {self.bag_dir} (pid {self.proc.pid})")

    @property
    def active(self):
        """True while a trial's video is being recorded."""
        return self.proc is not None

    def reset(self):
        self.proc = None
        self.bag_dir = None
        self.closed = False
        self.started_at = None

    def shutdown(self, timeout):
        self.stop(timeout)

    def stop(self, timeout):
        if self.closed:
            return
        self.closed = True
        if self.proc is None or self.proc.poll() is not None:
            return
        # SIGINT so rosbag2 flushes its cache and writes metadata.yaml.
        self.proc.send_signal(signal.SIGINT)
        try:
            self.proc.wait(timeout=timeout)
            held = time.time() - (self.started_at or time.time())
            self.node.get_logger().info(
                f"  {self.name} bag closed after {held:.1f} s: {self.bag_dir}")
        except subprocess.TimeoutExpired:
            self.node.get_logger().error(
                f"{self.name} recorder did not finish within {timeout} s -- "
                f"killing it; that bag may lack metadata.yaml")
            self.proc.kill()


def bag_span(bag_dir):
    """(first_ns, last_ns, n_messages) over every .db3 in a bag directory."""
    first, last, n = None, None, 0
    for name in sorted(os.listdir(bag_dir)):
        if not name.endswith(".db3"):
            continue
        con = sqlite3.connect(f"file:{os.path.join(bag_dir, name)}?mode=ro", uri=True)
        try:
            lo, hi, k = con.execute(
                "select min(timestamp), max(timestamp), count(*) from messages").fetchone()
        finally:
            con.close()
        if k:
            first = lo if first is None else min(first, lo)
            last = hi if last is None else max(last, hi)
            n += k
    return first, last, n


def _mem_available_gb():
    """MemAvailable from /proc/meminfo in GB, or None if unreadable."""
    try:
        with open("/proc/meminfo") as fh:
            for line in fh:
                if line.startswith("MemAvailable:"):
                    return int(line.split()[1]) * 1024 / 1e9
    except (OSError, ValueError, IndexError):
        pass
    return None


def _check_ram(logger, buffer_gb):
    """Warn when the snapshot peak (~2x the buffer) exceeds available RAM."""
    avail = _mem_available_gb()
    if avail is None:
        return
    peak = 2.0 * buffer_gb
    msg = (f"video_buffer_gb={buffer_gb:g}: peak RAM while a snapshot is "
           f"written is ~{peak:.1f} GB; {avail:.1f} GB available now")
    if peak > avail:
        logger.warn(msg + " -- the machine may swap or the OOM killer may "
                    "stop the recorder. Close other programs or lower "
                    "video_buffer_gb (>= 4.9 GB for a 15 s trial at 100 fps).")
    else:
        logger.info(msg)


class SnapshotVideoRecorder:
    """The camera feeds via ONE long-lived snapshot-mode recorder per trial,
    spawned BEFORE the trigger -- see the module docstring.

    Lifecycle of one recorder process:
        spawn (launch, or once the previous trial's video is written)
          -> subscribed: ~/video_ready goes true, buffer starts filling
          -> trigger: start() just notes the trial's video path and the time
          -> trial complete: stop() calls the snapshot service, then SIGINTs;
             a thread waits for the write, moves the folder to <run>/video,
             checks the video covers the trigger, and spawns the next one.

    rosbag2 0.15.12 has no option to rename its node, so the service is always
    /rosbag2_recorder/snapshot and at most one recorder may exist at a time --
    which is also what keeps peak RAM at one buffer (x2 while writing).
    """

    SERVICE = "/rosbag2_recorder/snapshot"
    READY_LINE = "All requested topics are subscribed"

    def __init__(self, node, topics, save_dir, buffer_bytes, write_timeout):
        self.node = node
        self.topics = list(topics)
        self.save_dir = save_dir
        self.buffer_bytes = int(buffer_bytes)
        self.write_timeout = float(write_timeout)
        self.proc = None              # the recorder currently BUFFERING
        self.buffer_dir = None
        self.spawned_at = None
        self.ready_at = None
        self.bag_dir = None           # <run>/video, set at the trigger, cleared at re-arm
        self.trigger_wall = None
        self.closed = False
        self._k = 0
        self._shutting_down = False
        self._writers = []            # threads finishing earlier trials' videos
        self.client = node.create_client(Snapshot, self.SERVICE)
        self.ready_pub = node.create_publisher(Bool, "~/video_ready", _LATCHED_QOS)
        node.create_subscription(Log, "/rosout", self._on_rosout, 100)
        node.create_timer(2.0, self._check_ready)
        self._publish_ready(False)
        self.spawn()

    @property
    def log(self):
        return self.node.get_logger()

    @property
    def active(self):
        """True from the trigger until the trial's video is handed off."""
        return self.bag_dir is not None and not self.closed

    def _publish_ready(self, ready):
        self.ready_pub.publish(Bool(data=bool(ready)))

    # ------------------------------------------------------------ buffering
    def spawn(self):
        if self._shutting_down or self.proc is not None:
            return
        self._k += 1
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        # Same filesystem as the run folders, so the move at the end is a rename.
        self.buffer_dir = os.path.join(self.save_dir, f"video_buffer_{stamp}_{self._k}")
        os.makedirs(self.save_dir, exist_ok=True)
        cmd = (["ros2", "bag", "record", "--snapshot-mode",
                "--max-cache-size", str(self.buffer_bytes), "-o", self.buffer_dir]
               + self.topics)
        self.spawned_at, self.ready_at = time.time(), None
        self.proc = subprocess.Popen(cmd, start_new_session=True)
        self._publish_ready(False)
        self.log.info(
            f"video buffer: recorder spawned (pid {self.proc.pid}), "
            f"{self.buffer_bytes / 1e9:.1f} GB ring buffer -> {self.buffer_dir}")

    def _on_rosout(self, msg):
        if (self.proc is not None and self.ready_at is None
                and msg.name == "rosbag2_recorder" and self.READY_LINE in msg.msg):
            self.ready_at = time.time()
            self._publish_ready(True)
            self.log.info(
                f"video buffer READY: subscribed {self.ready_at - self.spawned_at:.2f} s "
                f"after spawn -- frames from now on are kept")

    def _check_ready(self):
        """Every 2 s: a buffer recorder that died (before or after subscribing)
        would otherwise go unnoticed until a trigger finds no video."""
        if self.proc is None or self._shutting_down:
            return
        if self.proc.poll() is not None:
            self.log.error(f"video buffer recorder exited unexpectedly (code "
                           f"{self.proc.returncode}){' mid-trial' if self.active else ''} "
                           f"-- respawning; frames before now are lost")
            dead = self.buffer_dir
            try:                             # never snapshotted: should hold nothing
                if not self.active and os.path.isdir(dead) and bag_span(dead)[2] == 0:
                    shutil.rmtree(dead)
            except (OSError, sqlite3.Error) as exc:
                self.log.warn(f"could not check/remove dead buffer {dead}: {exc}")
            self.proc = None
            self._publish_ready(False)
            self.spawn()
        elif self.ready_at is None and time.time() - self.spawned_at > 10.0:
            self.log.warn(f"video buffer not subscribed {time.time() - self.spawned_at:.0f} s "
                          f"after spawn -- are the cameras publishing {self.topics}?",
                          throttle_duration_sec=10.0)

    # ------------------------------------------------------------ the trial
    def start(self, bag_dir):
        """`bag_dir` is where this trial's video bag must end up (<run>/video),
        as for Recorder.start."""
        self.bag_dir = bag_dir
        self.trigger_wall = time.time()
        if self.proc is None or self.proc.poll() is not None:
            self.log.error("TRIGGER with NO video buffer running (the previous trial's "
                           "video is probably still being written) -- this trial will "
                           "have NO video. Wait for 'video buffer READY' before "
                           "re-arming.")
        elif self.ready_at is None:
            self.log.warn("TRIGGER before the video buffer subscribed -- the video "
                          "will start late")
        else:
            self.log.info(f"  video: buffer live for {self.trigger_wall - self.ready_at:.1f} s "
                          f"before the trigger, nothing to start")

    def stop(self, timeout=None, block=False):
        """Trial over: snapshot, then hand the recorder to a writer thread.
        Never blocks the executor unless `block` (used at shutdown, after
        spin has returned)."""
        if self.closed:
            return
        self.closed = True
        if self.bag_dir is None or self.proc is None or self.proc.poll() is not None:
            return
        job = dict(proc=self.proc, buffer_dir=self.buffer_dir, bag_dir=self.bag_dir,
                   trigger=self.trigger_wall, complete=time.time())
        self.proc = None                 # this recorder now belongs to the trial
        self._publish_ready(False)
        if not self.client.service_is_ready():
            self.log.error(f"{self.SERVICE} not available -- this trial's video is LOST")
            self._finish(job, snapshot_ok=False)
            return
        fut = self.client.call_async(Snapshot.Request())
        if block:
            rclpy.spin_until_future_complete(self.node, fut, timeout_sec=10.0)
            self._after_snapshot(fut, job)
        else:
            fut.add_done_callback(lambda f: self._after_snapshot(f, job))

    def _after_snapshot(self, fut, job):
        ok = fut.done() and fut.result() is not None and fut.result().success
        if not ok:
            self.log.error("snapshot service call failed -- this trial's video is LOST")
        self._finish(job, snapshot_ok=ok)

    def _finish(self, job, snapshot_ok):
        # SIGINT straight away: the recorder finishes writing the snapshot
        # before it exits (verified), and frames after the call are not kept.
        job["proc"].send_signal(signal.SIGINT)
        self.log.info(f"  video: snapshot requested, writing "
                      f"~{self.buffer_bytes / 1e9:.1f} GB in the background "
                      f"(pid {job['proc'].pid})")
        t = threading.Thread(target=self._write_and_respawn, args=(job, snapshot_ok),
                             daemon=False)
        self._writers.append(t)
        t.start()

    def _write_and_respawn(self, job, snapshot_ok):
        proc, t0 = job["proc"], time.time()
        try:
            proc.wait(timeout=self.write_timeout)
        except subprocess.TimeoutExpired:
            self.log.error(f"video recorder still writing after {self.write_timeout:.0f} s "
                           f"-- killing it; {job['buffer_dir']} may lack metadata.yaml")
            proc.kill()
            proc.wait()
        try:
            self._hand_off(job, snapshot_ok, time.time() - t0)
        except Exception as exc:                       # noqa: BLE001
            self.log.error(f"video hand-off failed: {exc!r}; the bag is still at "
                           f"{job['buffer_dir']}")
        finally:
            self.spawn()

    def _hand_off(self, job, snapshot_ok, took):
        src, dst = job["buffer_dir"], job["bag_dir"]
        first, last, n = bag_span(src) if os.path.isdir(src) else (None, None, 0)
        if not snapshot_ok or n == 0:
            self.log.error(f"video: nothing written for {dst} "
                           f"(left in place: {src})")
            return
        if os.path.exists(dst):
            raise FileExistsError(f"{dst} already exists")
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        os.rename(src, dst)
        pre = job["trigger"] - first / 1e9
        post = last / 1e9 - job["complete"]
        self.log.info(f"  video bag written in {took:.1f} s: {n} frames, from "
                      f"{pre:.2f} s before the trigger to {post:+.2f} s after the "
                      f"trial ended -> {dst}")
        if pre < 0:
            self.log.error(f"video starts {-pre:.2f} s AFTER the trigger: the ring buffer "
                           f"is too small for this trial at this frame rate -- raise "
                           f"video_buffer_gb")
        if post < -1.0:
            self.log.warn(f"video ends {-post:.2f} s BEFORE the trial ended -- did the "
                          f"cameras stop publishing?")

    def reset(self):
        """Re-armed: forget the finished trial. The buffer is already being
        refilled (or will be, once the previous video is written)."""
        self.bag_dir = None
        self.trigger_wall = None
        self.closed = False

    # ------------------------------------------------------------ shutdown
    def shutdown(self, timeout=None):
        """Mid-trial: save it. Idle: stop the empty buffer and remove it."""
        self._shutting_down = True
        if self.active:
            self.log.info("shutting down mid-trial -- saving this trial's video first")
            self.stop(block=True)
        elif self.proc is not None:
            proc, buf = self.proc, self.buffer_dir
            self.proc = None
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=30.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            # Never snapshotted, so it should hold no frames; check, don't assume.
            n = bag_span(buf)[2] if os.path.isdir(buf) else 0
            if n == 0 and os.path.isdir(buf):
                shutil.rmtree(buf)
            elif n:
                self.log.warn(f"idle video buffer unexpectedly holds {n} frames; kept: {buf}")
        busy = [t for t in self._writers if t.is_alive()]
        if busy:
            self.log.info(f"waiting for {len(busy)} video bag(s) to finish writing "
                          f"(up to {self.write_timeout:.0f} s)...")
        for t in busy:
            t.join(self.write_timeout + 5.0)
        self._publish_ready(False)


class TrialRecorderNode(Node):
    def __init__(self):
        super().__init__("trial_recorder")

        self.trigger_topic = str(
            self.declare_parameter("trigger_topic", "/arena/mosquito_present").value)
        msg_type = str(self.declare_parameter("trigger_msg_type", "string").value)
        self.state_topic = str(self.declare_parameter(
            "state_topic", "/stimulus_publisher/stimulus_state").value).strip()

        # One folder PER TRIAL, named at the trigger -- the launch file
        # cannot name them, because it runs once and a session now holds
        # as many trials as you re-arm for. The timestamp is the trigger
        # time, which is also more meaningful than launch time.
        self.save_dir = str(self.declare_parameter("save_dir", "").value).strip()
        self.run_name = str(
            self.declare_parameter("run_name", "trial").value).strip() or "trial"
        self.want_video = bool(self.declare_parameter("record_video", True).value)
        topics = self.declare_parameter("video_topics", [
            "/cam_sync/cam0/image_raw", "/cam_sync/cam1/image_raw"]).value
        video_topics = [str(t) for t in topics if str(t).strip()]
        exclude = str(self.declare_parameter("assay_exclude", "").value).strip()

        self.stop_timeout = float(self.declare_parameter("stop_timeout", 20.0).value)
        # The final `phase: complete` is published at the same instant the
        # trial ends; closing immediately would race it out of the recording.
        self.close_grace_sec = float(
            self.declare_parameter("close_grace_sec", 1.5).value)

        critical = list(CRITICAL_TOPICS)
        if self.trigger_topic:
            # Latched, so that the detection which started the trial lands in
            # the bag it started.
            critical.append((self.trigger_topic, "std_msgs/msg/String", True))

        # spawn    = start `ros2 bag record` at the trigger (0.2-3.6 s late)
        # snapshot = one ring-buffer recorder subscribed before the trigger
        self.video_mode = str(self.declare_parameter("video_mode", "spawn").value).strip()
        buffer_gb = float(self.declare_parameter("video_buffer_gb", 5.5).value)
        write_timeout = float(self.declare_parameter("video_write_timeout", 180.0).value)
        if self.video_mode not in ("spawn", "snapshot"):
            raise ValueError(f"video_mode must be 'spawn' or 'snapshot', got {self.video_mode!r}")

        self.assay = AssayWriter(self, critical, exclude,
                                 enabled=bool(self.save_dir))
        if self.video_mode == "snapshot" and self.want_video and self.save_dir:
            _check_ram(self.get_logger(), buffer_gb)
            self.video = SnapshotVideoRecorder(
                self, video_topics, os.path.abspath(os.path.expanduser(self.save_dir)),
                buffer_gb * 1e9, write_timeout)
        else:
            self.video = Recorder(self, "video", video_topics)
        self.trial_no = 0
        self._grace_timer = None
        # Set when completion is first SEEN, not when the bag closes: between
        # them is close_grace_sec of 10 Hz heartbeats still reporting
        # "complete", each of which would otherwise spawn another timer.
        self._closing = False

        kind = Bool if msg_type.lower() == "bool" else String
        self.create_subscription(kind, self.trigger_topic, self._on_trigger, 10)
        if self.state_topic:
            self.create_subscription(String, self.state_topic, self._on_state,
                                     _LATCHED_QOS)

        self.get_logger().info(
            f"trial_recorder ARMED on '{self.trigger_topic}' ({msg_type}) -- "
            f"subscribed, recording nothing.\n"
            f"  each trial -> {self.save_dir or '(recording disabled)'}/"
            f"{self.run_name}_<timestamp>/{{assay,video}}\n"
            f"  video topics: "
            f"{', '.join(video_topics) if self.want_video else '(video off)'}"
            f"{f' [video_mode={self.video_mode}]' if self.want_video else ''}")

    def _on_trigger(self, msg):
        # A Bool trigger counts only when True; a String event always does.
        if isinstance(msg, Bool) and not msg.data:
            return
        if self.assay.writer is not None or self.video.active:
            return                          # this trial already has its bags
        if not self.save_dir:
            self.get_logger().info("TRIGGER -- recording disabled, nothing written")
            return

        self.trial_no += 1
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        run_dir = os.path.abspath(os.path.expanduser(
            os.path.join(self.save_dir, f"{self.run_name}_{stamp}")))
        self.get_logger().info(
            f"TRIGGER -- trial {self.trial_no}, recording to {run_dir}")

        # assay first: it is the one that must be fast
        self.assay.start(os.path.join(run_dir, "assay"))
        self.assay.adopt_remaining_topics()
        if self.want_video:
            self.video.start(os.path.join(run_dir, "video"))

    def _on_state(self, msg):
        try:
            phase = json.loads(msg.data).get("phase")
        except (ValueError, AttributeError):
            return
        # Re-armed for the next animal: let the next trigger open new bags.
        # _closing is a one-way latch within a trial, so without clearing it
        # here the SECOND trial would record and never close -- losing it.
        if phase == "armed" and self._closing and self.assay.closed:
            self._closing = False
            self.assay.reset()
            self.video.reset()
            self.get_logger().info("re-armed -- ready to record the next trial")
            return

        if phase != "complete" or self._closing:
            return
        self._closing = True
        self.get_logger().info(
            "trial complete -- closing both bags. The display may stay up; "
            "nothing further is recorded.")
        self.video.stop(self.stop_timeout)
        self._grace_timer = self.create_timer(
            self.close_grace_sec, self._close_assay)

    def _close_assay(self):
        if self._grace_timer is not None:
            self._grace_timer.cancel()
            self._grace_timer = None
        self.assay.stop()

    def stop_all(self):
        if self.assay.writer is None and not self.video.active:
            self.get_logger().info("no trigger fired -- no bags written")
        self.video.shutdown(self.stop_timeout)
        self.assay.stop()


def _sigterm_as_interrupt(*_):
    raise KeyboardInterrupt


def main(args=None):
    # rclpy's own SIGINT handler would shut the context down before stop_all()
    # runs, and in snapshot mode stop_all() still needs it: a Ctrl-C mid-trial
    # must call the snapshot service, or that trial's video is never written.
    # So SIGINT stays a plain KeyboardInterrupt and SIGTERM is made one too.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    # Set both explicitly: a process started with SIGINT ignored (any
    # background job of a non-interactive shell) would otherwise never stop.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, _sigterm_as_interrupt)
    node = TrialRecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Idempotent: normally both are already closed at the trial's end.
        node.stop_all()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
