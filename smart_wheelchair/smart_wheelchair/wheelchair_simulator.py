"""Smart Wheelchair V5.1 — Smart Campus

Tkinter + ROS 2, designed for a virtual classroom simulation only.
Listens to /cmd_vel; publishes /scan and four virtual ultrasonic ranges.
Moving pedestrians follow varied routes, pace, pauses, and local avoidance. Direction-aware warning and audible
alert are simulated locally. No hardware output.
Run with --self-test to check the pure Python simulation without ROS or a GUI.
"""

import math
import io
import struct
import wave
import sys
import time
import threading
from dataclasses import dataclass
import tkinter as tk
from tkinter import ttk

# All map coordinates are in logical canvas pixels; resizing does not change
# the physics. ROS Twist and LaserScan keep their usual SI units.
WIDTH, HEIGHT = 1000, 620
BOUNDS = (12.0, 12.0, 988.0, 608.0)
PIXELS_PER_METER = 65.0
RADIUS = 22.0
BRAKE_MARGIN = 0.14 * PIXELS_PER_METER
WARNING_DISTANCE = 0.60  # metres, virtual demonstration threshold
START = (505.0, 335.0, math.pi / 2)
MAX_LINEAR = 0.6          # m/s, same limit as the existing controller
MAX_ANGULAR = 0.6         # rad/s, same limit as the existing controller
CMD_TIMEOUT = 0.5         # real seconds
SCAN_PERIOD = 0.1          # real seconds, nominal 10 Hz
SAMPLES = 360
RANGE_MIN = 0.02
RANGE_MAX = 3.0
US_MIN = 0.02
US_MAX = 1.50
US_FOV = math.radians(30)
US_RAYS = 13
US_DIRECTIONS = (("front", "Depan", 0.0),
                 ("left", "Kiri", math.pi / 2),
                 ("right", "Kanan", -math.pi / 2),
                 ("rear", "Belakang", math.pi))
PEDESTRIAN_HALF = 12.0
ANGLE_INCREMENT = 2.0 * math.pi / SAMPLES
SCAN_DIRECTIONS = tuple(
    (math.cos(i * ANGLE_INCREMENT), math.sin(i * ANGLE_INCREMENT))
    for i in range(SAMPLES)
)

# Visual and collision objects share the same rectangles.
# The art is illustrative and not an accessibility-certified floor plan.
@dataclass(frozen=True)
class Obstacle:
    box: tuple
    kind: str
    name: str = ""


@dataclass
class Pedestrian:
    name: str
    route: tuple
    speed: float
    color: str
    index: int = 1
    waiting: bool = False
    pause_indices: tuple = ()
    pause_seconds: float = 0.7
    pause_remaining: float = 0.0
    blocked_time: float = 0.0
    direction: int = 1
    sidestep: int = 1
    heading: float = 0.0
    walk_distance: float = 0.0

    def __post_init__(self):
        self.x, self.y = self.route[0]
        tx, ty = self.route[self.index]
        self.heading = math.atan2(ty-self.y, tx-self.x)

    @property
    def box(self):
        return person_box(self.x, self.y)


@dataclass(frozen=True)
class UltrasonicReading:
    name: str
    label: str
    distance: float
    origin: tuple
    endpoints: tuple


def person_box(x, y):
    h = PEDESTRIAN_HALF
    return (x-h, y-h, x+h, y+h)


def rectangles_overlap(a, b, margin=0.0):
    return not (a[2] + margin <= b[0] or b[2] + margin <= a[0]
                or a[3] + margin <= b[1] or b[3] + margin <= a[1])


def make_pedestrians():
    # Independent walking itineraries with different paces and short stops.
    # All route coordinates are in the same space as the campus collision map.
    specs = [
        ("Pejalan kaki 1", ((425,255),(680,255),(680,305),(380,305),(380,255)),
         0.96, "#8054b3", (2,), 0.65, 1),
        ("Pejalan kaki 2", ((105,518),(105,498),(365,498),(365,533),(105,533)),
         0.76, "#ca6f39", (0,2), 1.3, -1),
        ("Pejalan kaki 3", ((920,530),(620,530),(620,570),(920,570)),
         1.08, "#526fa5", (1,), 0.6, 1),
        ("Pejalan kaki 4", ((192,100),(192,240),(300,240),(300,280),(192,280)),
         0.88, "#2e8b83", (0,3), 1.0, -1),
        ("Pejalan kaki 5", ((505,458),(505,562),(550,562),(550,432),(530,410),
                           (530,345),(600,345),(600,360),(520,360),(520,420)),
         1.12, "#b64e72", (1,6), 0.8, 1),
        ("Pejalan kaki 6", ((505,120),(505,240),(570,240),(570,290),(505,290)),
         0.81, "#8e842e", (0,3), 1.2, -1),
    ]
    return [Pedestrian(name,route,speed,color,pause_indices=pauses,
                       pause_seconds=duration,sidestep=side)
            for name,route,speed,color,pauses,duration,side in specs]


def campus_objects():
    result = []

    def add(kind, name, *boxes):
        for box in boxes:
            result.append(Obstacle(box, kind, name))

    add("wall", "Dinding gedung",
        (26, 24, 974, 34), (26, 34, 36, 382),
        (964, 34, 974, 382), (26, 382, 450, 392),
        (560, 382, 974, 392))
    add("wall", "Partisi ruang",
        (330, 34, 340, 195), (640, 34, 650, 195),
        (820, 34, 830, 195),
        (36, 195, 150, 205), (242, 195, 470, 205),
        (560, 195, 718, 205), (802, 195, 964, 205))

    add("desk", "Meja dan kursi kelas",
        (56, 61, 116, 103), (245, 61, 305, 103),
        (56, 127, 116, 169), (245, 127, 305, 169))
    add("shelf", "Rak buku",
        (358, 60, 420, 175), (588, 60, 625, 175))
    add("desk", "Meja layanan perpustakaan", (462, 45, 552, 65))
    add("cabinet", "Panel lift", (655, 48, 668, 77))
    add("stairs", "Tangga — jalur tertutup", (830, 34, 964, 195))

    add("reception", "Meja resepsionis", (54, 319, 192, 362))
    add("bench", "Kursi tunggu", (790, 326, 945, 356))
    add("planter", "Tanaman lobby", (60, 263, 83, 286),
        (929, 264, 952, 287))

    add("planter", "Taman dan pepohonan",
        (42, 426, 166, 474), (259, 426, 383, 474),
        (42, 555, 166, 592), (259, 555, 383, 592))
    add("bench", "Bangku taman", (173, 434, 247, 451))
    add("car", "Mobil terparkir",
        (638, 430, 700, 498),
        (810, 430, 867, 498),
        (902, 430, 954, 498))
    return tuple(result)


CAMPUS_OBJECTS = campus_objects()
LIFT_DOOR = Obstacle((718, 195, 802, 205), "door", "Pintu lift")


def rectangle_distance(x, y, box):
    """Distance from a point to the filled axis-aligned rectangle."""
    x1, y1, x2, y2 = box
    dx = max(x1 - x, 0.0, x - x2)
    dy = max(y1 - y, 0.0, y - y2)
    return math.hypot(dx, dy)


def ray_rectangle(ox, oy, dx, dy, box):
    """First intersection with a filled rectangle, or infinity.

    Slab method: compute intersections with x/y intervals directly.
    Direction (dx, dy) must be normalized.
    """
    x1, y1, x2, y2 = box
    near, far = -math.inf, math.inf

    if abs(dx) < 1e-12:
        if not x1 <= ox <= x2:
            return math.inf
    else:
        a, b = (x1 - ox) / dx, (x2 - ox) / dx
        near, far = max(near, min(a, b)), min(far, max(a, b))

    if abs(dy) < 1e-12:
        if not y1 <= oy <= y2:
            return math.inf
    else:
        a, b = (y1 - oy) / dy, (y2 - oy) / dy
        near, far = max(near, min(a, b)), min(far, max(a, b))

    if far < max(near, 0.0):
        return math.inf
    return max(near, 0.0)


def wall_distance(ox, oy, dx, dy):
    """First intersection with the outer boundary, from inside the map."""
    x1, y1, x2, y2 = BOUNDS
    tx = ((x2 - ox) / dx if dx > 0
          else (x1 - ox) / dx if dx < 0 else math.inf)
    ty = ((y2 - oy) / dy if dy > 0
          else (y1 - oy) / dy if dy < 0 else math.inf)
    return min(tx, ty)


class CampusModel:
    """Pure Python model. No ROS or Tkinter dependency in the physics."""

    def __init__(self, pedestrians_enabled=True):
        self.lift_open = True
        self.pedestrians_enabled = bool(pedestrians_enabled)
        self.obstacles = CAMPUS_OBJECTS
        self.time_scale = 3
        self.controller_level = None
        self.reset()

    def static_obstacles(self):
        return CAMPUS_OBJECTS + (() if self.lift_open else (LIFT_DOOR,))

    def refresh_obstacles(self):
        people = tuple(Obstacle(p.box, "pedestrian", p.name)
                       for p in self.pedestrians) if self.pedestrians_enabled else ()
        self.obstacles = self.static_obstacles() + people

    def set_pedestrians_enabled(self, enabled):
        if enabled:
            # Do not introduce a new virtual obstacle on top of the chair.
            if any(rectangle_distance(self.x, self.y, p.box)
                   < RADIUS + BRAKE_MARGIN for p in self.pedestrians):
                return False
        self.pedestrians_enabled = bool(enabled)
        self.refresh_obstacles()
        return True

    def advance_pedestrians(self, dt):
        if not self.pedestrians_enabled:
            return
        solids = self.static_obstacles()
        bx1, by1, bx2, by2 = BOUNDS
        for person in self.pedestrians:
            if person.pause_remaining > 0.0:
                person.pause_remaining = max(0.0, person.pause_remaining-dt)
                person.waiting = True
                continue

            def arrive():
                if person.index in person.pause_indices:
                    person.pause_remaining = person.pause_seconds
                person.index = (person.index+person.direction) % len(person.route)
                person.blocked_time = 0.0

            tx, ty = person.route[person.index]
            dx, dy = tx-person.x, ty-person.y
            distance = math.hypot(dx, dy)
            if distance < 1e-8:
                arrive()
                person.waiting = True
                continue
            # Small pace changes on a continuous cycle, not random frame jitter.
            pace = 1.0 + 0.09*math.sin(person.walk_distance/95.0)
            step = min(distance, person.speed*pace*PIXELS_PER_METER*dt)
            heading = math.atan2(dy, dx)
            old_gap = rectangle_distance(self.x,self.y,person.box)-RADIUS
            # Try direct progress first, then short side steps. All candidates
            # must avoid walls, furniture, other people and the wheelchair.
            offsets = (0, person.sidestep*math.pi/6, -person.sidestep*math.pi/6,
                       person.sidestep*math.pi/3, -person.sidestep*math.pi/3,
                       person.sidestep*math.pi/2, -person.sidestep*math.pi/2)
            moved = False
            for offset in offsets:
                bearing = heading + offset
                nx,ny = (person.x + step*math.cos(bearing),
                         person.y + step*math.sin(bearing))
                candidate = person_box(nx,ny)
                new_gap = rectangle_distance(self.x,self.y,candidate)-RADIUS
                if (candidate[0]<bx1 or candidate[1]<by1 or
                    candidate[2]>bx2 or candidate[3]>by2 or
                    new_gap < -1e-8 or
                    (new_gap < BRAKE_MARGIN and new_gap < old_gap-1e-8) or
                    any(rectangles_overlap(candidate,o.box,1.0) for o in solids) or
                    any(other is not person and rectangles_overlap(candidate,other.box,2.0)
                        for other in self.pedestrians)):
                    continue
                person.x,person.y = nx,ny
                change = (bearing-person.heading+math.pi)%(2*math.pi)-math.pi
                turn = max(-10*dt,min(10*dt,change))
                person.heading += turn
                person.walk_distance += step
                person.waiting = False
                person.blocked_time = 0.0 if abs(offset)<1e-9 else person.blocked_time+dt
                if abs(offset)<1e-9 and distance <= step+1e-8:
                    arrive()
                moved = True
                break
            if not moved:
                person.waiting = True
                person.blocked_time += dt
            # Reverse the itinerary when a persistent obstacle blocks this leg.
            # No teleportation, including after congestion at a doorway.
            if person.blocked_time >= 2.0:
                person.index = (person.index-person.direction)%len(person.route)
                person.direction *= -1
                person.blocked_time = 0.0
                person.pause_remaining = 0.35
        self.refresh_obstacles()

    def reset(self):
        self.alert_level = "CLEAR"
        self.alert_distance = math.inf
        self.alert_direction = ""
        self.x, self.y, self.angle = START
        self.command_linear = 0.0
        self.command_angular = 0.0
        self.actual_linear = 0.0
        self.actual_angular = 0.0
        self.status = "READY"
        self.brake_reason = ""
        self.distance_travelled = 0.0
        self.pedestrians = make_pedestrians()
        self.refresh_obstacles()

    def set_command(self, linear, angular):
        if not math.isfinite(linear) or not math.isfinite(angular):
            linear, angular = 0.0, 0.0
        self.command_linear = max(-MAX_LINEAR, min(MAX_LINEAR, linear))
        self.command_angular = max(-MAX_ANGULAR, min(MAX_ANGULAR, angular))

    def clearances(self, x, y):
        """Distances from the circular footprint to every solid object."""
        x1, y1, x2, y2 = BOUNDS
        yield x - x1 - RADIUS, "Batas area"
        yield x2 - x - RADIUS, "Batas area"
        yield y - y1 - RADIUS, "Batas area"
        yield y2 - y - RADIUS, "Batas area"
        for obj in self.obstacles:
            yield rectangle_distance(x, y, obj.box) - RADIUS, obj.name

    def clearance(self, x, y):
        return min(value for value, _ in self.clearances(x, y))

    def blocked(self, x, y):
        return self.clearance(x, y) < -1e-8

    def set_lift_open(self, opening):
        # A closing virtual door cannot overlap or squeeze the wheelchair.
        if not opening:
            d = rectangle_distance(self.x, self.y, LIFT_DOOR.box)
            if d < RADIUS + BRAKE_MARGIN:
                return False
            if self.pedestrians_enabled and any(rectangles_overlap(p.box,LIFT_DOOR.box)
                    for p in self.pedestrians):
                return False
        self.lift_open = bool(opening)
        self.refresh_obstacles()
        return True

    def translation_guard(self, nx, ny):
        """Virtual proximity guard using the same map as the ideal LiDAR.

        A prospective pose is rejected if it overlaps a solid rectangle or
        approaches a rectangle within the configured margin. Moving away
        or parallel to a nearby object remains possible. This is a simplified
        simulator rule and does not implement physical braking dynamics.
        """
        before = list(self.clearances(self.x, self.y))
        after = list(self.clearances(nx, ny))
        for clearance, name in after:
            if clearance < -1e-8:
                return "COLLISION GUARD", name
        for (old, _), (new, name) in zip(before, after):
            if new < BRAKE_MARGIN and new < old - 1e-8:
                return "AUTO BRAKE", name
        return None

    def advance(self, real_dt):
        # Time acceleration belongs solely to the canvas simulation.
        # Substeps avoid passing through a thin wall at high time scales.
        real_elapsed = max(0.0, min(real_dt, 0.1))
        elapsed = real_elapsed * self.time_scale
        if elapsed <= 0:
            return
        # Pedestrian integration always uses the same real-time substeps.
        # Only the wheelchair receives additional substeps at higher factors.
        real_steps = max(1, math.ceil(real_elapsed / 0.025))
        person_dt = real_elapsed / real_steps
        chair_steps = max(1, math.ceil(person_dt*self.time_scale/0.025))
        dt = person_dt*self.time_scale/chair_steps
        distance_moved = 0.0
        angular = self.command_angular
        linear = self.command_linear
        self.status = "CLEAR" if linear or angular else "IDLE"
        self.brake_reason = ""

        for _ in range(real_steps):
            self.advance_pedestrians(person_dt)
            for _ in range(chair_steps):
                # A circular footprint can rotate without changing its shape.
                mid_angle = self.angle + angular * dt / 2
                self.angle = (self.angle + angular * dt + math.pi) % (
                    2 * math.pi) - math.pi
                if abs(linear) < 1e-8:
                    continue
                travel = linear * PIXELS_PER_METER * dt
                nx = self.x + math.cos(mid_angle) * travel
                ny = self.y - math.sin(mid_angle) * travel
                hit = self.translation_guard(nx, ny)
                if hit:
                    self.status, self.brake_reason = hit
                    continue
                self.x, self.y = nx, ny
                distance_moved += abs(travel)
                self.status, self.brake_reason = "CLEAR", ""

        self.actual_linear = math.copysign(
            distance_moved / PIXELS_PER_METER / elapsed, linear)
        self.actual_angular = angular
        self.distance_travelled += distance_moved / PIXELS_PER_METER

    def ultrasonic(self):
        """Four beam-cone readings from the rim of the circular robot.

        Each cone samples 13 ray directions across 30 degrees. It reports
        the nearest intersection in that cone. This deliberately simplified
        virtual model does not simulate echoes, absorbance or sensor noise.
        """
        maximum = US_MAX * PIXELS_PER_METER
        readings = []
        for name, label, relative in US_DIRECTIONS:
            angle = self.angle + relative
            ox = self.x + RADIUS * math.cos(angle)
            oy = self.y - RADIUS * math.sin(angle)
            nearby = [obj.box for obj in self.obstacles
                      if rectangle_distance(ox, oy, obj.box) <= maximum]
            endpoints = []
            nearest = math.inf
            for i in range(US_RAYS):
                offset = US_FOV * (i/(US_RAYS-1) - 0.5)
                dx, dy = math.cos(angle+offset), -math.sin(angle+offset)
                hit = wall_distance(ox, oy, dx, dy)
                for box in nearby:
                    hit = min(hit, ray_rectangle(ox, oy, dx, dy, box))
                if hit <= maximum:
                    nearest = min(nearest, hit/PIXELS_PER_METER)
                length = min(hit, maximum)
                endpoints.append((ox + length*dx, oy + length*dy))
            distance = nearest if nearest >= US_MIN else -math.inf
            readings.append(UltrasonicReading(name, label, distance,
                                               (ox,oy), tuple(endpoints)))
        return tuple(readings)

    def scan(self):
        """Return 360 centre-to-hit ranges in metres and canvas endpoints.

        Sample 0 is forward. Positive angles turn counter-clockwise in ROS.
        A no-return ray is +inf and its display endpoint is at RANGE_MAX.
        """
        ox, oy = self.x, self.y
        maximum = RANGE_MAX * PIXELS_PER_METER
        ca, sa = math.cos(self.angle), math.sin(self.angle)
        nearby = [
            obj.box for obj in self.obstacles
            if rectangle_distance(ox, oy, obj.box) <= maximum
        ]
        ranges, endpoints = [], []
        for c, s in SCAN_DIRECTIONS:
            dx = ca * c - sa * s
            dy = -(sa * c + ca * s)
            hit = wall_distance(ox, oy, dx, dy)
            for box in nearby:
                hit = min(hit, ray_rectangle(ox, oy, dx, dy, box))
            if hit <= maximum:
                distance = hit / PIXELS_PER_METER
                ranges.append(distance if distance >= RANGE_MIN
                              else -math.inf)
            else:
                ranges.append(math.inf)
            length = min(hit, maximum)
            endpoints.append((ox + length * dx, oy + length * dy))
        return ranges, endpoints


def directional_alert(model, ranges, ultrasonic, active=True):
    """Virtual directional proximity warning; does not command motion.

    Compare the front/rear cone with LiDAR hit points lying within the virtual
    travel corridor. The two ideal sensor models share a common map, so this
    is a simple combined proximity check, not independent physical fusion.
    The geometric brake remains authoritative and always wins over warnings.
    """
    if not active:
        return "CLEAR", math.inf, ""
    if model.brake_reason:
        return "BRAKE", max(0.0, model.clearance(model.x,model.y))/PIXELS_PER_METER, ""
    if abs(model.command_linear) < 0.005:
        return "CLEAR", math.inf, ""
    forward = model.command_linear > 0
    direction = "front" if forward else "rear"
    label = "Depan" if forward else "Belakang"
    nearest = math.inf
    for reading in ultrasonic:
        if reading.name == direction:
            if reading.distance == -math.inf:
                nearest = 0.0
            elif math.isfinite(reading.distance):
                nearest = reading.distance
    if len(ranges) == SAMPLES:
        centre = 0 if forward else SAMPLES//2
        radius = RADIUS/PIXELS_PER_METER
        # Only count points inside the projected travel corridor; a wall
        # beside the robot should not create an alarm when passing parallel.
        for offset in range(-35,36):
            dist = ranges[(centre+offset)%SAMPLES]
            if dist == -math.inf:
                nearest = 0.0
                continue
            if not math.isfinite(dist):
                continue
            angle = offset*ANGLE_INCREMENT
            lateral = abs(dist*math.sin(angle))
            if lateral <= radius:
                travel = dist*math.cos(angle)-math.sqrt(max(0,radius*radius-lateral*lateral))
                if travel >= -radius:
                    nearest=min(nearest,max(0.0,travel))
    if nearest <= WARNING_DISTANCE:
        return "CAUTION", nearest, label
    return "CLEAR", nearest, label


def alert_wav(state):
    """Create short original audible PCM signals; no external files required."""
    sample_rate=22050
    # Warning: one gentle pulse. Brake: two distinct higher-frequency pulses.
    segments=((660,0.19),(0,0.04)) if state=="CAUTION" else (
        (920,0.13),(0,0.07),(1175,0.17),(0,0.03))
    data=bytearray()
    for frequency,duration in segments:
        count=round(sample_rate*duration)
        for i in range(count):
            t=i/sample_rate
            envelope=max(0.0,min(1.0,t/0.012,(duration-t)/0.018))
            value=int(12500*envelope*math.sin(2*math.pi*frequency*t)) if frequency else 0
            data.extend(struct.pack("<h",value))
    buffer=io.BytesIO()
    with wave.open(buffer,"wb") as out:
        out.setnchannels(1)
        out.setsampwidth(2)
        out.setframerate(sample_rate)
        out.writeframes(data)
    return buffer.getvalue()


class AlarmSound:
    """Plays short WAV signals through Windows audio in a background worker."""
    def __init__(self, player=None):
        self.last_error=None
        if player is None:
            try:
                import winsound
                def player(wav):
                    # SND_MEMORY plays a PCM WAV via the default Windows audio
                    # endpoint, synchronously in this worker, not the GUI.
                    winsound.PlaySound(wav,winsound.SND_MEMORY | winsound.SND_NODEFAULT)
            except ImportError:
                player=None
                self.last_error="Windows audio tidak tersedia"
        self.player=player
        self.sounds={k:alert_wav(k) for k in ("CAUTION","BRAKE")}
        self.condition=threading.Condition()
        self.state="CLEAR"
        self.preview=[]
        self.closed=False
        self.thread=None
        if player is not None:
            self.thread=threading.Thread(target=self.run,daemon=True,
                                         name="virtual-proximity-audio")
            self.thread.start()

    def update(self,state,enabled=True):
        requested=state if enabled and state in ("CAUTION","BRAKE") else "CLEAR"
        with self.condition:
            if not enabled:
                self.preview.clear()
            if requested!=self.state:
                self.state=requested
                if requested!="CLEAR":
                    self.preview.clear()
                self.condition.notify_all()

    def test(self):
        with self.condition:
            if self.player is None or self.closed:
                return False
            if self.state!="CLEAR":
                return False
            self.preview=["CAUTION","BRAKE"]
            self.condition.notify_all()
            return True

    def run(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda:self.closed or
                                        self.state!="CLEAR" or bool(self.preview))
                if self.closed:
                    return
                previewing=self.state=="CLEAR"
                state=self.preview.pop(0) if previewing else self.state
            try:
                self.player(self.sounds[state])
            except Exception as error:
                with self.condition:
                    self.last_error=str(error)
                    self.state="CLEAR"
                    self.closed=True
                    self.preview.clear()
                    self.condition.notify_all()
                return
            with self.condition:
                self.condition.wait_for(
                    lambda:self.closed or self.state!=("CLEAR" if previewing else state),
                    timeout=0.15 if previewing else (0.55 if state=="CAUTION" else 0.18))
                if self.closed:
                    return

    def close(self):
        with self.condition:
            self.closed=True
            self.state="CLEAR"
            self.preview.clear()
            self.condition.notify_all()
        if self.thread is not None:
            self.thread.join(timeout=0.6)


class CampusView:
    """Map drawing with a fixed logical coordinate system."""

    BG = "#f1f4f6"
    INK = "#243447"

    def __init__(self, root, model):
        self.root, self.model = root, model
        root.title("Smart Wheelchair V5.1 | Campus Simulation")
        root.configure(bg="#142334")
        root.resizable(False, False)

        # Fit the map to typical laptop displays. No geometry changes.
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        self.zoom = max(0.35, min(1.1, (sw - 36) / WIDTH,
                                 (sh - 285) / HEIGHT))
        self.show_lidar = tk.BooleanVar(value=True)
        self.show_ultrasonic = tk.BooleanVar(value=True)
        self.alarm_enabled = tk.BooleanVar(value=True)
        self.people_enabled = tk.BooleanVar(value=model.pedestrians_enabled)
        self.ultrasonic_status = tk.StringVar(value="Ultrasonic: menunggu data")
        self.people_status = tk.StringVar(value="")
        self.last_ultrasonic = ()
        self.people_callback = None
        self.audio_callback = None
        self.speed = tk.StringVar(value="3x")
        self.status_message = tk.StringVar(value="Menunggu /cmd_vel")
        self.lift_label = tk.StringVar(value="Tutup pintu lift")
        self.reset_callback = None
        self.lift_callback = None
        self.last_endpoints = None
        self.last_scan_origin = (model.x, model.y)

        header = tk.Frame(root, bg="#142334", padx=12, pady=5)
        header.pack(fill="x")
        tk.Label(header, text="SMART CAMPUS", font=("Segoe UI", 17, "bold"),
                 fg="#f8fafc", bg="#142334").pack(side="left")
        tk.Label(header, text="V5.1  |  Analog Control + Active Pedestrians",
                 fg="#9fb3c8", bg="#142334",
                 font=("Segoe UI", 10)).pack(side="right")

        toolbar = tk.Frame(root, bg="#e5eaf0", padx=8, pady=5)
        toolbar.pack(fill="x")
        ttk.Label(toolbar, text="Pengali kursi roda").pack(side="left", padx=(2, 5))
        for factor in (1, 2, 3, 5):
            ttk.Radiobutton(toolbar, text=f"{factor}x", value=f"{factor}x",
                            variable=self.speed,
                            command=self.change_speed).pack(side="left", padx=2)
        ttk.Checkbutton(toolbar, text="LiDAR", variable=self.show_lidar,
                        command=self.toggle_lidar).pack(side="left", padx=8)
        ttk.Button(toolbar, text="Reset posisi",
                   command=self.request_reset).pack(side="left", padx=3)
        ttk.Button(toolbar, textvariable=self.lift_label,
                   command=self.request_lift).pack(side="left", padx=3)

        sensorbar = tk.Frame(root, bg="#e5eaf0", padx=8, pady=2)
        sensorbar.pack(fill="x")
        ttk.Checkbutton(sensorbar, text="Visual ultrasonic",
                        variable=self.show_ultrasonic,
                        command=self.toggle_ultrasonic).pack(side="left", padx=3)
        ttk.Checkbutton(sensorbar, text="Pejalan kaki aktif",
                        variable=self.people_enabled,
                        command=self.toggle_people).pack(side="left", padx=8)
        ttk.Checkbutton(sensorbar, text="Alarm suara",
                        variable=self.alarm_enabled).pack(side="left", padx=8)
        ttk.Button(sensorbar,text="Tes suara",command=self.request_audio_test).pack(side="left",padx=3)
        tk.Label(sensorbar, textvariable=self.people_status,
                 fg="#704a92", bg="#e5eaf0", font=("Segoe UI", 9, "bold")
                 ).pack(side="right", padx=3)

        self.canvas = tk.Canvas(
            root, width=round(WIDTH * self.zoom),
            height=round(HEIGHT * self.zoom),
            bg=self.BG, highlightthickness=0,
        )
        self.canvas.pack(padx=8, pady=(6, 0))
        self.draw_map()
        self.ray_items = []
        for _ in range(0, SAMPLES, 5):
            ray = self.canvas.create_line(0, 0, 0, 0, fill="#78bc99",
                                          width=1, tags="lidar")
            dot = self.canvas.create_oval(0, 0, 0, 0, fill="#159456",
                                          outline="", tags="lidar")
            self.ray_items.append((ray, dot))
        self.draw_pedestrians()
        self.draw_wheelchair()

        dashboard = tk.Frame(root, bg="#142334", padx=10, pady=5)
        dashboard.pack(fill="x")
        self.metrics = {}
        for index, (key, caption) in enumerate([
            ("speed", "LEVEL • KECEPATAN NOMINAL"),
            ("distance", "LIDAR TERDEKAT"),
            ("clearance", "JARAK BODY"),
            ("brake", "STATUS"),
        ]):
            dashboard.columnconfigure(index, weight=1)
            card = tk.Frame(dashboard, bg="#25394d", padx=10, pady=4)
            card.grid(row=0, column=index, sticky="nsew", padx=3)
            tk.Label(card, text=caption, font=("Segoe UI", 8, "bold"),
                     bg="#25394d", fg="#b6c8da").pack(anchor="w")
            label = tk.Label(card, text="-", bg="#25394d", fg="#ffffff",
                             font=("Segoe UI", 12, "bold"))
            label.pack(anchor="w")
            self.metrics[key] = label

        tk.Label(root, textvariable=self.ultrasonic_status, anchor="w",
                 padx=15, bg="#142334", fg="#f7c77d",
                 font=("Segoe UI", 10, "bold")).pack(fill="x")
        tk.Label(root, textvariable=self.status_message, anchor="w",
                 padx=15, bg="#142334", fg="#c6d4e2",
                 font=("Segoe UI", 9)).pack(fill="x")
        tk.Label(root, text="W/S: maju/mundur  |  A/D: belok  |  1–5: level  |  X: stop",
                 bg="#142334", fg="#9fb3c8", font=("Segoe UI", 8),
                 padx=15, pady=3, anchor="w").pack(fill="x")

    def coords(self, *points):
        return tuple(p * self.zoom for p in points)

    def rect(self, box, fill, outline="", width=1, **kwargs):
        return self.canvas.create_rectangle(
            *self.coords(*box), fill=fill, outline=outline,
            width=max(1, width * self.zoom), **kwargs
        )

    def oval(self, box, fill, outline="", width=1, **kwargs):
        return self.canvas.create_oval(
            *self.coords(*box), fill=fill, outline=outline,
            width=max(1, width * self.zoom), **kwargs
        )

    def line(self, *points, fill, width=1, **kwargs):
        return self.canvas.create_line(
            *self.coords(*points), fill=fill,
            width=max(1, width * self.zoom), **kwargs
        )

    def text(self, x, y, text, size=11, color=None, bold=False, **kwargs):
        return self.canvas.create_text(
            *self.coords(x, y), text=text, fill=color or self.INK,
            font=("Segoe UI", max(7, round(size * self.zoom)),
                  "bold" if bold else "normal"), **kwargs
        )

    def draw_map(self):
        self.rect(BOUNDS, "#e9edf1", "#8597a9", 2)
        self.rect((26, 24, 974, 392), "#fbfaf6")
        self.rect((36, 34, 330, 195), "#f4e9d9")
        self.rect((340, 34, 640, 195), "#e5eee9")
        self.rect((650, 34, 820, 195), "#d7e3ef")
        self.rect((36, 205, 964, 301), "#e1e7ee")
        self.rect((36, 301, 964, 382), "#f4f0e8")
        # Outdoor surfaces and continuous pedestrian paths.
        self.rect((30, 403, 395, 602), "#c3d9b7")
        self.rect((166, 405, 259, 602), "#ede4cb")
        self.rect((30, 474, 395, 555), "#ede4cb")
        self.rect((395, 483, 610, 548), "#e6dcc5")
        self.rect((450, 392, 560, 608), "#e6dcc5")
        self.rect((610, 405, 974, 602), "#7e8995")
        self.rect((610, 510, 974, 548), "#b1bac3")
        for x1, x2 in [(626, 710), (710, 800), (800, 885), (885, 971)]:
            self.rect((x1, 420, x2, 507), "", "#f2f5f7", 1.5)
        self.rect((710, 420, 800, 507), "#2877b7", "#f2f5f7", 2)
        self.text(755, 461, "P\nAKSES", 13, "#ffffff", True)
        self.line(611, 568, 974, 568, fill="#e4e9ed", dash=(8, 6))
        self.line(36, 301, 964, 301, fill="#c5cdd6", width=1)
        # Mark room entrances, without adding invisible collision objects.
        for x1, x2 in [(150, 242), (470, 560), (718, 802)]:
            self.line(x1, 197, x2, 197, fill="#9eaebc", dash=(3, 4))
        self.line(450, 389, 560, 389, fill="#9eaebc", dash=(4, 5))

        for obj in CAMPUS_OBJECTS:
            self.draw_obstacle(obj)
        self.draw_lift_door()

        self.text(190, 46, "RUANG KELAS", 11, bold=True)
        self.text(490, 88, "PERPUSTAKAAN", 10, bold=True)
        self.text(735, 55, "LIFT", 12, bold=True)
        self.text(735, 77, "Lantai 1", 9)
        self.text(500, 255, "K O R I D O R   U T A M A", 10,
                  "#698094", True)
        self.text(500, 367, "LOBBY / PINTU MASUK", 10, "#6a665b", True)
        self.text(123, 310, "Resepsionis", 8)
        self.text(865, 367, "Ruang tunggu", 8)
        self.text(212, 518, "TAMAN KAMPUS", 10, "#425c3b", True)
        self.text(505, 574, "Jalur akses", 9, "#6d6654", True)
        self.text(800, 589, "PARKIRAN", 11, "#ffffff", True)
        self.text(18, 613, "Denah ilustratif  |  65 px = 1 m",
                  7, "#526477", anchor="w")

    def draw_obstacle(self, obj):
        x1, y1, x2, y2 = obj.box
        box = obj.box
        kind = obj.kind
        if kind == "wall":
            self.rect(box, "#475569")
        elif kind == "desk":
            self.rect(box, "#bd9870", "#8b6b4b", 1.5)
            self.rect((x1 + 4, y1 + 3, x2 - 4, y2 - 12),
                      "#d6b389", "#a2815e")
            if y2-y1 > 27:
                cx = (x1 + x2) / 2
                self.rect((cx-11, y2-11, cx+11, y2-2), "#687b8d")
        elif kind == "shelf":
            self.rect(box, "#a28264", "#795d45", 1.5)
            palette = ("#64748b", "#f4e3bf", "#8d9c8a", "#b96f72")
            for y in range(int(y1+5), int(y2-5), 20):
                self.rect((x1+3, y, x2-3, min(y+15, y2-3)),
                          "#e1d0b9", "#8b6b4b")
                for i, x in enumerate(range(int(x1+5), int(x2-5), 9)):
                    self.rect((x, y+2, min(x+6, x2-4),
                               min(y+13, y2-4)), palette[i % 4])
        elif kind == "cabinet":
            self.rect(box, "#8292a6", "#4f6378")
        elif kind == "stairs":
            self.rect(box, "#b8c2cd", "#68788a")
            for y in range(int(y1+12), int(y2), 13):
                self.line(x1+8, y, x2-8, y, fill="#8796a5")
            self.text((x1+x2)/2, (y1+y2)/2, "TANGGA\nTertutup", 10,
                      "#34465b", True)
        elif kind == "reception":
            self.rect(box, "#b89372", "#7b5e43", 1.5)
            self.rect((x2-42, y1+6, x2-10, y1+25), "#567085")
            self.rect((x1+6, y2-7, x2-6, y2-3), "#765b43")
        elif kind == "bench":
            self.rect(box, "#738c9b", "#4d6775", 1.5)
            self.rect((x1+3, y1+3, x2-3, y1+8), "#4d6775")
            for x in range(int(x1+32), int(x2-3), 34):
                self.line(x, y1+8, x, y2-2, fill="#a9bec8")
        elif kind == "planter":
            self.rect(box, "#719b66", "#526f46", 1.5)
            if x2-x1 > 50:
                for x in (x1+25, x2-25):
                    cy = (y1+y2)/2
                    r = min(19, (y2-y1)/2 - 2)
                    self.oval((x-r, cy-r, x+r, cy+r), "#527d49")
                    self.oval((x-r+3, cy-r+2, x+r-4, cy+r-5),
                              "#85b477")
            else:
                self.oval((x1+2, y1+2, x2-2, y2-2), "#4c7845")
        elif kind == "car":
            self.rect(box, "#596c7d", "#334155", 2)
            self.rect((x1+6, y1+9, x2-6, y1+25), "#b5c9d6")
            self.rect((x1+6, y2-24, x2-6, y2-9), "#b5c9d6")
            self.rect((x1+6, y1+29, x2-6, y2-28), "#8096a7")
            for x in (x1+7, x2-15):
                self.rect((x, y1+2, x+8, y1+6), "#f3e7a9")
                self.rect((x, y2-6, x+8, y2-2), "#cf7272")

    def draw_lift_door(self):
        self.canvas.delete("lift_door")
        if self.model.lift_open:
            self.line(710, 197, 718, 197, fill="#438b78", width=3,
                      tags="lift_door")
            self.line(802, 197, 810, 197, fill="#438b78", width=3,
                      tags="lift_door")
        else:
            self.rect(LIFT_DOOR.box, "#8397ad", "#4c6479", 1,
                      tags="lift_door")
            self.line(760, 195, 760, 205, fill="#e3edf4",
                      tags="lift_door")
        self.lift_label.set("Tutup pintu lift" if self.model.lift_open
                            else "Buka pintu lift")

    def draw_pedestrians(self):
        self.canvas.delete("pedestrian")
        if not self.model.pedestrians_enabled:
            self.people_status.set("Pejalan kaki: OFF")
            return
        for i, person in enumerate(self.model.pedestrians, 1):
            x, y = person.x, person.y
            ca,sa = math.cos(person.heading),math.sin(person.heading)
            def position(u,v):
                return x+u*ca-v*sa,y+u*sa+v*ca
            def limb(a,b,color,width):
                self.line(*position(*a),*position(*b),fill=color,
                          width=width,tags="pedestrian")
            stride = 0.0 if person.waiting else 3.4*math.sin(person.walk_distance*0.25)
            # Two alternating feet and arms, torso, and a forward-facing head.
            for side in (-1,1):
                limb((-3,side*3),(-5+side*stride,side*3),"#344055",3.5)
                limb((1,side*6),(-2-side*stride,side*7),"#a37d5d",2.2)
            body=[p for u,v in ((-6,-5),(3,-6),(5,-3),(5,3),(3,6),(-6,5))
                  for p in position(u,v)]
            self.canvas.create_polygon(*self.coords(*body),fill=person.color,
                outline="#394454",width=max(1,self.zoom),tags="pedestrian")
            hx,hy=position(5,0)
            self.oval((hx-4.5,hy-4.5,hx+4.5,hy+4.5),"#edc49d",
                      "#665041",1,tags="pedestrian")
            if person.waiting:
                self.oval((x-2,y-15,x+2,y-11),"#d69326",tags="pedestrian")
            self.text(x,y+17,f"P{i}",7,"#56647a",True,tags="pedestrian")
        waiting = sum(p.waiting for p in self.model.pedestrians)
        self.people_status.set(
            f"Pejalan kaki: {len(self.model.pedestrians)}  |  Menunggu: {waiting}")
        self.canvas.tag_raise("wheelchair")

    def draw_wheelchair(self):
        c, m = self.canvas, self.model
        c.delete("wheelchair")
        # Circular collision footprint, rotated top-down wheelchair artwork.
        tags = "wheelchair"
        color = ("#c74739" if m.alert_level=="BRAKE" else
                 "#d69326" if m.alert_level=="CAUTION" else "#2563eb")
        self.oval((m.x-RADIUS, m.y-RADIUS, m.x+RADIUS, m.y+RADIUS),
                  "", "#7e8da0", 1, dash=(3, 3), tags=tags)
        self.oval((m.x-RADIUS-4, m.y-RADIUS-4, m.x+RADIUS+4, m.y+RADIUS+4),
                  "", "#c74739" if m.alert_level=="BRAKE" else
                  "#d69326" if m.alert_level=="CAUTION" else "#529c74",
                  1, dash=(2, 4), tags=tags)

        ca, sa = math.cos(m.angle), math.sin(m.angle)

        def rotate(u, v):
            return m.x + u*ca + v*sa, m.y - u*sa + v*ca

        def polygon(local, fill, outline="", width=1):
            points = [p for u, v in local for p in rotate(u, v)]
            c.create_polygon(*self.coords(*points), fill=fill,
                             outline=outline,
                             width=max(1, width*self.zoom), tags=tags)

        for a, b in [(-17, -12), (12, 17)]:
            polygon([(-12, a), (11, a), (11, b), (-12, b)], "#263342")
        polygon([(-12,-11), (12,-11), (16,-7), (16,7), (12,11), (-12,11)],
                color, "#123c6b", 1.5)
        polygon([(-10,-9), (-5,-9), (-5,9), (-10,9)], "#d4e2ee")
        polygon([(10,-7), (19,-7), (19,-1), (10,-1)], "#25394d")
        polygon([(10,1), (19,1), (19,7), (10,7)], "#25394d")
        polygon([(-3,-4), (6,-4), (6,-7), (13,0), (6,7), (6,4), (-3,4)],
                "#ffffff")
        self.oval((m.x-2, m.y-2, m.x+2, m.y+2), "#102a43", tags=tags)
        c.tag_raise(tags)

    def change_speed(self):
        self.model.time_scale = int(self.speed.get().rstrip("x"))

    def request_audio_test(self):
        if self.audio_callback:
            self.audio_callback()

    def request_reset(self):
        if self.reset_callback:
            self.reset_callback()

    def request_lift(self):
        if self.lift_callback:
            self.lift_callback()

    def toggle_people(self):
        if self.people_callback:
            self.people_callback()

    def toggle_ultrasonic(self):
        if not self.show_ultrasonic.get():
            self.canvas.delete("ultrasonic")
        elif self.last_ultrasonic:
            self.draw_ultrasonic(self.last_ultrasonic)

    @staticmethod
    def format_ultrasonic(value):
        if value == -math.inf:
            return "< 0.02 m"
        return f"{value:.2f} m" if math.isfinite(value) else "> 1.50 m"

    def draw_ultrasonic(self, readings):
        self.last_ultrasonic = readings
        self.canvas.delete("ultrasonic")
        text = "US  |  " + "   •   ".join(
            f"{r.label}: {self.format_ultrasonic(r.distance)}" for r in readings)
        self.ultrasonic_status.set(text)
        if not self.show_ultrasonic.get():
            return
        for r in readings:
            ox, oy = r.origin
            color = ("#c15822" if r.distance < 0.35 else
                     "#b98335" if math.isfinite(r.distance) else "#c1a982")
            # Draw only five of the thirteen sampled cone rays. Each ray
            # stops at the first obstruction or at the virtual max range.
            for i in range(0, US_RAYS, 3):
                px, py = r.endpoints[i]
                self.line(ox, oy, px, py, fill=color, width=1.2,
                          dash=(3,3), tags="ultrasonic")
            self.oval((ox-2,oy-2,ox+2,oy+2), "#f8b85e", color,
                      tags="ultrasonic")
        self.canvas.tag_raise("pedestrian")
        self.canvas.tag_raise("wheelchair")

    def toggle_lidar(self):
        if not self.show_lidar.get():
            self.canvas.itemconfigure("lidar", state="hidden")
        elif self.last_endpoints is not None:
            self.draw_scan(self.last_endpoints, self.last_scan_origin)

    def draw_scan(self, endpoints, origin):
        self.last_endpoints = endpoints
        self.last_scan_origin = origin
        if not self.show_lidar.get():
            self.canvas.itemconfigure("lidar", state="hidden")
            return
        self.canvas.itemconfigure("lidar", state="normal")
        for i, (ray, dot) in enumerate(self.ray_items):
            px, py = endpoints[i*5]
            ox, oy = origin
            self.canvas.coords(ray, *self.coords(ox, oy, px, py))
            measured = math.hypot(px-ox, py-oy) < RANGE_MAX*PIXELS_PER_METER-1e-6
            if measured:
                self.canvas.coords(dot, *self.coords(px-1.7, py-1.7,
                                                     px+1.7, py+1.7))
                self.canvas.itemconfigure(dot, state="normal")
            else:
                self.canvas.itemconfigure(dot, state="hidden")
        self.canvas.tag_raise("pedestrian")
        self.canvas.tag_raise("wheelchair")

    def update_dashboard(self, active, reset_hold, nearest, scan_hz, note=""):
        m = self.model
        level = f"L{m.controller_level}/5" if m.controller_level is not None else "L—"
        self.metrics["speed"].configure(
            text=f"{level}  |  {abs(m.actual_linear):.2f} m/s")
        distance = f"{nearest:.2f} m" if math.isfinite(nearest) else "Di luar jangkauan"
        self.metrics["distance"].configure(text=distance)
        self.metrics["clearance"].configure(
            text=f"{max(0.0,m.clearance(m.x,m.y))/PIXELS_PER_METER:.2f} m")
        status = ("RESET / WAIT" if reset_hold else
                  "NO CMD" if not active else
                  "CAUTION" if m.alert_level=="CAUTION" else m.status)
        color = ("#fba49c" if m.alert_level=="BRAKE" else
                 "#f7c77d" if m.alert_level=="CAUTION" or reset_hold else
                 "#c3d4e3" if not active else "#6ee7b7")
        self.metrics["brake"].configure(text=status, fg=color)
        scan_label = f"{scan_hz:.1f} Hz" if scan_hz else "10 Hz target"
        details = (f"/cmd_vel {'aktif' if active else 'menunggu'}"
                   f"  |  /scan {scan_label}, {SAMPLES} sampel"
                   f"  |  Efektif {abs(m.actual_linear)*m.time_scale:.2f} m/s ({m.time_scale}x)"
                   f"  |  Lift {'terbuka' if m.lift_open else 'tertutup'}")
        if reset_hold:
            details += "  |  Lepaskan tombol gerak"
        elif m.brake_reason and active:
            details += f"  |  {m.brake_reason}"
        elif m.alert_level=="CAUTION" and active:
            details += f"  |  {m.alert_direction} {m.alert_distance:.2f} m: peringatan"
        if not self.alarm_enabled.get():
            details += "  |  MUTE"
        if note:
            details += f"  |  {note}"
        self.status_message.set(details)


def run_self_test():
    """Deterministic checks without a ROS 2 install or display server."""
    from collections import deque

    model = CampusModel(pedestrians_enabled=False)
    assert not model.blocked(model.x, model.y)
    assert model.clearance(model.x, model.y) > BRAKE_MARGIN
    assert not math.isfinite(ray_rectangle(0, 0, 1, 0, (2, 1, 3, 4)))
    assert ray_rectangle(0, 0, 1, 0, (2, -1, 3, 1)) == 2
    assert ray_rectangle(0, 0, 0, 1, (-1, 2, 1, 3)) == 2
    assert not math.isfinite(ray_rectangle(0, 0, -1, 0, (2, -1, 3, 1)))
    assert ray_rectangle(2, 0, 1, 0, (2, -1, 3, 1)) == 0

    # Initial heading points north, towards the library service desk.
    ranges, endpoints = model.scan()
    assert len(ranges) == len(endpoints) == 360
    assert math.isinf(ranges[0])  # Service desk is initially beyond 3 m.
    model.x, model.y, model.angle = 505, 130, math.pi / 2
    ranges, points = model.scan()
    assert abs(ranges[0] - 65 / PIXELS_PER_METER) < 1e-8
    assert abs(points[0][1] - 65) < 1e-8
    model.angle = 0
    assert abs(model.scan()[0][90] - 1.0) < 1e-8

    # Direct forward brake at each scale, then retreat.
    for factor in (1, 2, 3, 5):
        model.reset()
        model.time_scale = factor
        model.set_command(0.6, 0)
        for _ in range(700):
            model.advance(0.05)
            assert not model.blocked(model.x, model.y)
        assert model.status == "AUTO BRAKE", (factor, model.status)
        gap = model.clearance(model.x, model.y)
        assert BRAKE_MARGIN - 1e-7 <= gap < BRAKE_MARGIN + 2
        assert abs(model.actual_linear) < 1e-9
        previous = model.y
        model.set_command(-0.6, 0)
        model.advance(0.1)
        assert model.y > previous
        model.set_command(0, 0.6)
        old_angle = model.angle
        model.advance(0.1)
        assert old_angle != model.angle
        model.set_command(9, 9)
        assert model.command_linear == MAX_LINEAR
        assert model.command_angular == MAX_ANGULAR

    # Test side and rear movement, wall boundary, and door semantics.
    model.reset()
    model.x, model.y, model.angle = 760, 200, math.pi/2
    assert not model.set_lift_open(False)
    model.reset()
    assert model.set_lift_open(False)
    assert model.blocked(760, 200)
    model.x, model.y, model.angle = 760, 255, math.pi/2
    assert abs(model.scan()[0][0] - 50/PIXELS_PER_METER) < 1e-8
    model.set_lift_open(True)
    assert not model.blocked(760, 200)
    assert model.scan()[0][0] > 50/PIXELS_PER_METER
    model.x, model.y, model.angle = 505, 577, math.pi/2
    model.time_scale = 5
    model.set_command(-0.6, 0)
    model.advance(0.1)
    assert not model.blocked(model.x, model.y)
    assert model.status == "AUTO BRAKE" or model.status == "COLLISION GUARD"

    # Check that the chosen spawn can reach all required campus zones with
    # the nominal virtual braking clearance, using an 8 px grid.
    # This is a geometry test, not a navigation feature in the simulator.
    model.reset()
    step = 8
    start = (504, 336)
    targets = {
        "kelas": (192, 120), "perpustakaan": (504, 120),
        "lift": (760, 112), "koridor": (504, 256),
        "lobby": (504, 336), "taman": (208, 512),
        "parkiran": (752, 552),
    }
    visited = {start}
    queue = deque([start])
    while queue:
        x, y = queue.popleft()
        for dx, dy in [(step,0),(-step,0),(0,step),(0,-step)]:
            nx, ny = x+dx, y+dy
            if (nx,ny) not in visited and model.clearance(nx,ny) >= BRAKE_MARGIN:
                visited.add((nx,ny))
                queue.append((nx,ny))
    for name, target in targets.items():
        assert target in visited, f"Unreachable zone: {name}"

    # Direction, mount offset and no-return behavior of four virtual sensors.
    model.x, model.y, model.angle = 505, 130, math.pi/2
    us = {r.name: r for r in model.ultrasonic()}
    assert set(us) == {"front", "left", "right", "rear"}
    assert abs(us["front"].distance - (65-RADIUS)/PIXELS_PER_METER) < 1e-8
    assert math.isinf(us["rear"].distance)
    model.angle = 0
    assert abs({r.name:r.distance for r in model.ultrasonic()}["left"]
               - (65-RADIUS)/PIXELS_PER_METER) < 1e-8

    # Dynamic obstacles must be visible to both types of virtual sensor.
    model = CampusModel()
    model.x, model.y, model.angle = 425, 335, math.pi/2
    front_lidar = model.scan()[0][0]
    front_us = {r.name:r.distance for r in model.ultrasonic()}["front"]
    assert abs(front_lidar - (80-PEDESTRIAN_HALF)/PIXELS_PER_METER) < 1e-8
    assert abs(front_us - (80-PEDESTRIAN_HALF-RADIUS)/PIXELS_PER_METER) < 1e-8
    assert model.set_pedestrians_enabled(False)
    assert model.scan()[0][0] > front_lidar
    assert {r.name:r.distance for r in model.ultrasonic()}["front"] > front_us
    assert model.set_pedestrians_enabled(True)

    # Routes are collision-free and all six people move at each multiplier.
    for factor in (1, 2, 3, 5):
        model.reset()
        model.time_scale = factor
        initial = [(p.x,p.y) for p in model.pedestrians]
        moved = set()
        for _ in range(220):
            model.advance(0.05)
            for i, p in enumerate(model.pedestrians):
                if math.hypot(p.x-initial[i][0], p.y-initial[i][1]) > 5:
                    moved.add(i)
                assert not any(rectangles_overlap(p.box, o.box)
                               for o in model.static_obstacles())
                assert rectangle_distance(model.x, model.y, p.box) >= RADIUS
                assert not any(other is not p and rectangles_overlap(p.box,other.box)
                               for other in model.pedestrians)
        assert moved == set(range(len(model.pedestrians)))

    # Put a stationary virtual wheelchair across the corridor. The person
    # must yield, then the chair can move away. Test at 5x.
    model.reset()
    model.x, model.y, model.angle = 505,255,math.pi/2
    model.time_scale = 5
    for _ in range(200):
        model.advance(0.05)
        assert not model.blocked(model.x,model.y)
    assert model.pedestrians[0].walk_distance > 10
    assert model.clearance(model.x,model.y) >= BRAKE_MARGIN - 1e-6
    model.set_command(-0.6,0)
    previous = model.y
    model.advance(0.1)
    assert model.y > previous
    assert not model.blocked(model.x,model.y)

    # The virtual collision guard also brakes against a person.
    model.reset()
    model.x, model.y, model.angle = 425, 300,math.pi/2
    person = model.pedestrians[0]
    person.route = ((425,255),(425,255))  # stationary test fixture
    model.time_scale = 5
    model.set_command(0.6,0)
    model.advance(0.1)
    assert model.status == "AUTO BRAKE"
    assert model.brake_reason == person.name
    assert model.clearance(model.x,model.y) >= BRAKE_MARGIN-1e-6

    model.set_command(0,0)
    model.set_pedestrians_enabled(False)
    model.x,model.y = person.x,person.y
    assert not model.set_pedestrians_enabled(True)

    # Pedestrian pace is independent of the wheelchair multiplier.
    a,b=CampusModel(),CampusModel()
    a.time_scale,b.time_scale=1,5
    for _ in range(20):
        a.advance(0.05); b.advance(0.05)
    for pa,pb in zip(a.pedestrians,b.pedestrians):
        assert abs(pa.walk_distance-pb.walk_distance)<1e-9
        assert abs(pa.x-pb.x)+abs(pa.y-pb.y)<1e-9

    # The early proximity alert warns, but does not stop motion.
    model = CampusModel(pedestrians_enabled=False)
    model.x, model.y, model.angle = 505, 120, math.pi/2
    model.set_command(0.6,0)
    assert directional_alert(model,model.scan()[0],model.ultrasonic())[0]=="CAUTION"
    before_y=model.y
    model.advance(0.02)
    assert model.y<before_y
    assert not model.brake_reason
    # The same object is ignored as a directional warning while reversing.
    model.set_command(-0.6,0)
    assert directional_alert(model,model.scan()[0],model.ultrasonic())[0]=="CLEAR"
    # Stationary and stale command states do not beep.
    model.set_command(0,0)
    assert directional_alert(model,model.scan()[0],model.ultrasonic())[0]=="CLEAR"
    model.set_command(0.6,0)
    assert directional_alert(model,model.scan()[0],model.ultrasonic(),False)[0]=="CLEAR"
    model.y=97
    model.advance(0.10)
    assert model.brake_reason
    assert directional_alert(model,model.scan()[0],model.ultrasonic())[0]=="BRAKE"
    assert not model.blocked(model.x,model.y)
    # Audio validation and worker routing (no real speaker in self-test).
    for state in ("CAUTION","BRAKE"):
        with wave.open(io.BytesIO(alert_wav(state)),"rb") as sound:
            assert sound.getnchannels()==1 and sound.getframerate()==22050
            frames=sound.readframes(sound.getnframes())
            assert max(abs(x[0]) for x in struct.iter_unpack("<h",frames))>1000
    audio_calls=[]
    alarm=AlarmSound(player=lambda wav:audio_calls.append(wav))
    assert alarm.test()
    deadline=time.monotonic()+1.0
    while len(audio_calls)<2 and time.monotonic()<deadline:
        time.sleep(0.01)
    assert audio_calls[:2]==[alarm.sounds["CAUTION"],alarm.sounds["BRAKE"]]
    alarm.update("BRAKE")
    deadline=time.monotonic()+0.5
    while len(audio_calls)<3 and time.monotonic()<deadline:
        time.sleep(0.01)
    assert audio_calls[2]==alarm.sounds["BRAKE"]
    alarm.update("BRAKE",False)
    assert alarm.state=="CLEAR"
    alarm.close()
    assert not alarm.thread.is_alive()

    model.reset()
    model.set_pedestrians_enabled(True)
    start_time = time.perf_counter()
    for _ in range(100):
        model.scan()
        model.ultrasonic()
    ms = (time.perf_counter()-start_time)*10
    print("PASS: V2 regression — ray geometry, 360 samples, 1x–5x braking,")
    print("      reverse/rotation, lift obstruction and route connectivity.")
    print("PASS: V5 — four ultrasonic cones, 6 pedestrians, sensor detection,")
    print("      pedestrian yielding, independent pedestrian clock, collision guard and toggling.")
    print("PASS: V5 — caution without stopping, reverse/idle, brake priority,")
    print("      distinct nonblocking audio patterns and mute (mock audio).")
    print(f"Average combined virtual sensor calculation: {ms:.2f} ms over 100 scans.")
    print("ROS 2 communication and the Tkinter GUI need separate testing.")


def main(args=None):
    # Allow the geometry to be tested without installing ROS 2 on the test machine.
    if "--self-test" in sys.argv[1:]:
        run_self_test()
        return

    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from std_msgs.msg import UInt8
    from sensor_msgs.msg import LaserScan, Range

    class WheelchairSimulator(Node):
        def __init__(self, root):
            super().__init__("wheelchair_simulator")
            self.root = root
            self.model = CampusModel()
            self.view = CampusView(root, self.model)
            self.view.reset_callback = self.reset_position
            self.view.lift_callback = self.toggle_lift
            self.view.people_callback = self.toggle_people
            self.view.audio_callback = self.test_audio
            self.last_cmd = None
            self.reset_hold = False
            self.last_tick = time.monotonic()
            self.last_scan = None
            self.last_dashboard = 0.0
            self.next_scan = self.last_tick
            self.scan_hz = 0.0
            self.nearest = math.inf
            self.note = ""
            self.note_until = 0.0
            self.closed = False
            self.alarm = AlarmSound()
            self.audio_error_reported = False
            self.latest_ranges = ()
            self.latest_ultrasonic = ()

            # Keep the existing controller contract: Twist on /cmd_vel.
            # Depth 1: only the latest command matters to the virtual robot.
            self.subscription = self.create_subscription(
                Twist, "/cmd_vel", self.command_callback, 1
            )
            self.level_subscription = self.create_subscription(
                UInt8, "/speed_level", self.level_callback, 1
            )
            self.scan_publisher = self.create_publisher(LaserScan, "/scan", 10)
            self.ultrasonic_publishers = {
                name: self.create_publisher(Range, f"/ultrasonic/{name}", 10)
                for name, _, _ in US_DIRECTIONS
            }
            self.get_logger().info("SMART CAMPUS V5.1 — VIRTUAL SIMULATION")
            self.get_logger().info("/cmd_vel | /speed_level | /scan | /ultrasonic/front,left,right,rear")
            self.get_logger().info("6 pedestrian obstacles with independent routes and pace")
            self.get_logger().info("Directional caution <= 0.60 m | virtual brake margin 0.14 m")
            if self.alarm.player is None:
                self.get_logger().info("Audio unavailable; visual warnings remain active.")
            self.root.protocol("WM_DELETE_WINDOW", self.close)
            self.root.after(0, self.tick)

        def test_audio(self):
            self.view.alarm_enabled.set(True)
            if self.alarm.test():
                self.note="Tes suara: peringatan dan brake"
            elif self.alarm.last_error:
                self.note="Audio gagal; lihat terminal"
                self.get_logger().info(f"Audio: {self.alarm.last_error}")
            else:
                self.note="Tes suara: alarm sedang aktif"
            self.note_until=time.monotonic()+4.0

        def level_callback(self, msg):
            if 1 <= msg.data <= 5:
                self.model.controller_level = int(msg.data)

        def command_callback(self, msg):
            self.last_cmd = time.monotonic()
            linear, angular = msg.linear.x, msg.angular.z
            if self.reset_hold:
                # Reset while a movement key is held must not instantly move.
                if abs(linear) <= 0.001 and abs(angular) <= 0.001:
                    self.reset_hold = False
                self.model.set_command(0.0, 0.0)
            else:
                self.model.set_command(linear, angular)

        def reset_position(self):
            self.model.reset()
            self.reset_hold = self.last_cmd is not None and (
                time.monotonic() - self.last_cmd <= CMD_TIMEOUT)
            self.last_tick = time.monotonic()
            self.next_scan = self.last_tick
            self.nearest = math.inf
            self.latest_ranges = ()
            self.latest_ultrasonic = ()
            self.alarm.update("CLEAR")
            self.note = "Posisi awal dipulihkan"
            self.note_until = self.last_tick + 2.0
            self.view.draw_pedestrians()
            self.view.draw_wheelchair()

        def toggle_people(self):
            desired = self.view.people_enabled.get()
            if self.model.set_pedestrians_enabled(desired):
                self.note = "Pejalan kaki aktif" if desired else "Pejalan kaki disembunyikan"
            else:
                self.view.people_enabled.set(self.model.pedestrians_enabled)
                self.note = "Posisi pejalan kaki terlalu dekat; pindah dulu"
            self.note_until = time.monotonic()+3.0
            self.view.draw_pedestrians()
            self.next_scan = time.monotonic()

        def toggle_lift(self):
            if self.model.set_lift_open(not self.model.lift_open):
                self.view.draw_lift_door()
                self.next_scan = time.monotonic()
                self.note = "Pintu lift berubah"
            else:
                self.note = "Pintu terhalang kursi roda"
            self.note_until = time.monotonic() + 3.0

        def publish_scan(self, now):
            m = self.model
            ranges, endpoints = m.scan()
            self.latest_ranges = ranges
            msg = LaserScan()
            stamp = self.get_clock().now().to_msg()
            msg.header.stamp = stamp
            msg.header.frame_id = "laser_frame"
            msg.angle_min = 0.0
            msg.angle_max = (SAMPLES - 1) * ANGLE_INCREMENT
            msg.angle_increment = ANGLE_INCREMENT
            msg.time_increment = 0.0  # ideal instantaneous virtual scan
            period = SCAN_PERIOD if self.last_scan is None else now-self.last_scan
            msg.scan_time = float(period)
            msg.range_min = RANGE_MIN
            msg.range_max = RANGE_MAX
            msg.ranges = ranges
            self.scan_publisher.publish(msg)
            if self.last_scan is not None and period > 0:
                hz = 1.0 / period
                self.scan_hz = hz if self.scan_hz == 0.0 else (
                    0.8*self.scan_hz + 0.2*hz)
            self.last_scan = now
            self.nearest = min((r for r in ranges if math.isfinite(r)),
                               default=math.inf)
            self.view.draw_scan(endpoints, (m.x,m.y))

            ultrasonic = m.ultrasonic()
            self.latest_ultrasonic = ultrasonic
            for reading in ultrasonic:
                us_msg = Range()
                us_msg.header.stamp = stamp
                us_msg.header.frame_id = f"ultrasonic_{reading.name}"
                us_msg.radiation_type = Range.ULTRASOUND
                us_msg.field_of_view = US_FOV
                us_msg.min_range = US_MIN
                us_msg.max_range = US_MAX
                us_msg.range = reading.distance
                if hasattr(us_msg, "variance"):
                    us_msg.variance = 0.0  # unspecified, ideal simulation
                self.ultrasonic_publishers[reading.name].publish(us_msg)
            self.view.draw_ultrasonic(ultrasonic)

        def tick(self):
            if self.closed:
                return
            try:
                if not rclpy.ok():
                    self.close()
                    return
                # Single-threaded ROS processing keeps all Tk calls in the
                # GUI thread. A depth-1 subscriber discards superseded commands.
                rclpy.spin_once(self, timeout_sec=0)
                rclpy.spin_once(self, timeout_sec=0)
                now = time.monotonic()
                dt = now - self.last_tick
                self.last_tick = now
                active = (self.last_cmd is not None and
                          now-self.last_cmd <= CMD_TIMEOUT)
                if not active:
                    self.model.set_command(0,0)
                    self.reset_hold = False
                self.model.advance(dt)
                if now >= self.next_scan:
                    self.publish_scan(now)
                    self.next_scan += SCAN_PERIOD
                    if self.next_scan <= now:
                        self.next_scan = now + SCAN_PERIOD
                m=self.model
                m.alert_level,m.alert_distance,m.alert_direction=directional_alert(
                    m,self.latest_ranges,self.latest_ultrasonic,active)
                self.alarm.update(m.alert_level,self.view.alarm_enabled.get())
                self.view.draw_pedestrians()
                self.view.draw_wheelchair()
                if now-self.last_dashboard >= 0.12:
                    note = self.note if now < self.note_until else ""
                    if self.alarm.last_error and self.view.alarm_enabled.get():
                        note = "Audio tidak tersedia; cek terminal"
                        if not self.audio_error_reported:
                            self.get_logger().info(f"Audio: {self.alarm.last_error}")
                            self.audio_error_reported = True
                    self.view.update_dashboard(
                        active, self.reset_hold, self.nearest, self.scan_hz, note)
                    self.last_dashboard = now
            except KeyboardInterrupt:
                self.close()
                return
            except Exception as error:
                self.get_logger().error(f"Simulator stopped: {error}")
                self.close()
                return
            self.root.after(15, self.tick)

        def close(self):
            self.closed = True
            self.model.set_command(0,0)
            self.alarm.close()
            self.root.quit()

    rclpy.init(args=args)
    root = None
    node = None
    try:
        root = tk.Tk()
        node = WheelchairSimulator(root)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.alarm.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if root is not None:
            try:
                root.destroy()
            except tk.TclError:
                pass


if __name__ == "__main__":
    main()
