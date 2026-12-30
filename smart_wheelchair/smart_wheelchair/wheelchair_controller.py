"""Smart Wheelchair V5.1 — Windows virtual controller.

Publishes /cmd_vel and /speed_level from keyboard and gamepad input. No hardware output.
Default: keyboard. Press G for a gamepad, N to select the next one, C to
calibrate, B for speed-button mapping, K to return to keyboard. Native XInput is preferred for Xbox-compatible devices;
optional pygame-ce (or pygame) supports additional SDL-compatible gamepads.
"""

import ctypes
import math
import os
import sys
import time
from dataclasses import dataclass, replace

MAX_LINEAR = 0.6
MAX_ANGULAR = 0.6
DEADZONE = 0.145
DT = 1 / 60
LEVEL_PERIOD = 0.5
LEVEL_DEFAULT = 3


def approach(current, target, step):
    return min(current+step,target) if current < target else max(current-step,target)


def clamp(value, lower=-1.0, upper=1.0):
    return max(lower,min(upper,value))


def axis_value(raw, centre, direction):
    # Normalize each side around a calibrated neutral centre.
    delta = raw - centre
    span = (1.0-centre) if delta >= 0 else (1.0+centre)
    return clamp(delta / max(span, 0.05)) * direction


def radial_response(forward, right):
    """A circular deadzone and gentle curve for proportional steering."""
    radius = math.hypot(forward, right)
    if radius <= DEADZONE:
        return 0.0, 0.0
    t = (min(radius, 1.0) - DEADZONE) / (1.0 - DEADZONE)
    magnitude = 0.75*t + 0.25*t*t
    return forward*magnitude/radius, right*magnitude/radius


def smooth_command(current, target, dt, acceleration, deceleration):
    slowing = abs(target) < abs(current) or current*target < 0
    return approach(current, target, (deceleration if slowing else acceleration)*dt)


@dataclass(frozen=True)
class Device:
    id: int
    name: str
    standard: bool


@dataclass(frozen=True)
class Sample:
    axes: tuple
    buttons: tuple
    hat: tuple = (0,0)


@dataclass
class Mapping:
    forward_axis: int = 1
    forward_sign: int = -1
    forward_centre: float = 0.0
    right_axis: int = 0
    right_sign: int = 1
    right_centre: float = 0.0
    stop: int = 1
    slower: int = 4
    faster: int = 5

    def motion(self, sample):
        if max(self.forward_axis,self.right_axis) >= len(sample.axes):
            return 0.0,0.0
        forward=axis_value(sample.axes[self.forward_axis],
                           self.forward_centre,self.forward_sign)
        right=axis_value(sample.axes[self.right_axis],
                         self.right_centre,self.right_sign)
        forward,right=radial_response(forward,right)
        # D-pad is an alternative for mapped pads with a hats API.
        if abs(forward) < 1e-6 and abs(right) < 1e-6:
            right,forward=sample.hat
        return forward,-right


def button(sample, index):
    return 0 <= index < len(sample.buttons) and bool(sample.buttons[index])


class Calibration:
    """Learn the physical axis and button indices for a generic gamepad."""
    def __init__(self):
        self.phase="centre"
        self.centre=()
        self.mapping=Mapping(stop=-1,slower=-1,faster=-1)
        self.used=set()
        self.previous=set()

    def update(self,sample,enter=False):
        axes=sample.axes
        current={i for i,b in enumerate(sample.buttons) if b}
        edges=current-self.previous
        self.previous=current
        if self.phase=="centre":
            if enter and len(axes)>=2:
                self.centre=tuple(axes)
                self.phase="forward"
                return "Dorong analog MAJU, tahan sebentar."
        elif self.phase in ("forward","right"):
            if len(axes)!=len(self.centre):
                self.phase="centre"
                return "Perangkat berubah. Lepaskan analog dan tekan Enter."
            indices=[i for i in range(len(axes))
                     if self.phase!="right" or i!=self.mapping.forward_axis]
            if indices:
                i=max(indices,key=lambda k:abs(axes[k]-self.centre[k]))
                delta=axes[i]-self.centre[i]
                if abs(delta)>=0.62:
                    sign=1 if delta>0 else -1
                    if self.phase=="forward":
                        self.mapping.forward_axis=i
                        self.mapping.forward_sign=sign
                        self.mapping.forward_centre=self.centre[i]
                        self.phase="return1"
                    else:
                        self.mapping.right_axis=i
                        self.mapping.right_sign=sign
                        self.mapping.right_centre=self.centre[i]
                        self.phase="return2"
                    return "Lepaskan analog kembali ke tengah."
        elif self.phase in ("return1","return2"):
            if len(axes)==len(self.centre) and all(
                    abs(a-b)<0.20 for a,b in zip(axes,self.centre)):
                if self.phase=="return1":
                    self.phase="right"
                    return "Dorong analog ke KANAN, tahan sebentar."
                self.phase="stop"
                return "Tekan tombol STOP pilihanmu (Enter untuk lewati)."
        elif self.phase in ("stop","slower","faster"):
            available=sorted(edges-self.used)
            if available or enter:
                i=available[0] if available and not enter else -1
                setattr(self.mapping,self.phase,i)
                if i>=0:
                    self.used.add(i)
                if self.phase=="stop":
                    self.phase="slower"
                    return "Tekan tombol untuk turunkan level (Enter untuk lewati)."
                if self.phase=="slower":
                    self.phase="faster"
                    return "Tekan tombol untuk naikkan level (Enter untuk lewati)."
                self.phase="done"
                return "Kalibrasi selesai. Lepaskan analog dan semua tombol."
        return None


class SpeedButtonCalibration:
    """Learn speed buttons without changing the existing stick/stop mapping."""
    def __init__(self, mapping):
        self.mapping=replace(mapping)
        self.phase="release_down"
        self.previous=set()

    def update(self, sample):
        pressed={i for i,b in enumerate(sample.buttons) if b}
        edges=pressed-self.previous
        self.previous=pressed
        if self.phase.startswith("release"):
            if not pressed:
                if self.phase=="release_down":
                    self.phase="slower"
                    return "Tekan satu tombol untuk TURUNKAN level (mis. LB)."
                self.phase="faster"
                return "Tekan satu tombol untuk NAIKKAN level (mis. RB)."
            return None
        candidates=sorted(edges-{self.mapping.stop})
        if self.phase=="faster":
            candidates=[i for i in candidates if i!=self.mapping.slower]
        if not candidates:
            if edges:
                return "Tombol sudah dipakai untuk STOP atau turun. Pilih tombol lain."
            return None
        chosen=candidates[0]
        if self.phase=="slower":
            self.mapping.slower=chosen
            self.phase="release_up"
            return f"Tombol turun terdeteksi (indeks {chosen}). Lepaskan semua tombol."
        self.mapping.faster=chosen
        self.phase="done"
        return f"Tombol naik terdeteksi (indeks {chosen}). Mapping selesai."


class XInputGamepad(ctypes.Structure):
    _fields_=[("wButtons",ctypes.c_uint16),
              ("left_trigger",ctypes.c_uint8),("right_trigger",ctypes.c_uint8),
              ("lx",ctypes.c_int16),("ly",ctypes.c_int16),
              ("rx",ctypes.c_int16),("ry",ctypes.c_int16)]


class XInputState(ctypes.Structure):
    _fields_=[("packet",ctypes.c_uint32),("gamepad",XInputGamepad)]


class XInputBackend:
    name="XInput Windows (tanpa library tambahan)"
    def __init__(self):
        get_state=None
        for dll in ("xinput1_4.dll","xinput1_3.dll","xinput9_1_0.dll"):
            try:
                lib=ctypes.WinDLL(dll)
                get_state=lib.XInputGetState
                self.lib=lib
                break
            except (OSError,AttributeError):
                continue
        if get_state is None:
            raise RuntimeError("XInput tidak tersedia.")
        get_state.argtypes=[ctypes.c_uint32,ctypes.POINTER(XInputState)]
        get_state.restype=ctypes.c_uint32
        self.get_state=get_state

    def poll(self): pass

    def read(self,i):
        state=XInputState()
        if self.get_state(i,ctypes.byref(state))!=0:
            return None
        g=state.gamepad
        # Preserve a raw axis convention shared with SDL; up is negative.
        axes=(clamp(g.lx/32767.0),clamp(-g.ly/32767.0))
        masks=(0x1000,0x2000,0x4000,0x8000,0x0100,0x0200,
               0x0020,0x0010,0x0040,0x0080)
        buttons=tuple(bool(g.wButtons&mask) for mask in masks)
        hat=(int(bool(g.wButtons&0x0008))-int(bool(g.wButtons&0x0004)),
             int(bool(g.wButtons&0x0001))-int(bool(g.wButtons&0x0002)))
        return Sample(axes,buttons,hat)

    def devices(self):
        return [Device(i,f"XInput controller {i+1}",True)
                for i in range(4) if self.read(i) is not None]

    def close(self): pass


class SDLBackend:
    name="SDL / Pygame (dukungan gamepad lintas merek)"
    def __init__(self):
        os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT","1")
        os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS","1")
        import pygame
        self.pg=pygame
        self.joysticks={}
        try:
            pygame.display.init()
            pygame.display.set_mode((1,1),pygame.HIDDEN)
            pygame.joystick.init()
            pygame.event.pump()
        except Exception:
            self.close()
            raise

    def poll(self):
        for event in self.pg.event.get():
            if event.type==self.pg.JOYDEVICEREMOVED:
                self.joysticks.pop(event.instance_id,None)

    def devices(self):
        self.poll()
        devices=[]
        new={}
        for i in range(self.pg.joystick.get_count()):
            try:
                joy=self.pg.joystick.Joystick(i)
                joy.init()
                key=joy.get_instance_id()
                name=joy.get_name()
                standard=any(word in name.lower() for word in
                             ("xbox","x-box","xinput","x-box 360"))
                new[key]=joy
                devices.append(Device(key,name,standard))
            except self.pg.error:
                continue
        self.joysticks=new
        return devices

    def read(self,i):
        joy=self.joysticks.get(i)
        if joy is None:
            return None
        try:
            return Sample(
                tuple(joy.get_axis(a) for a in range(joy.get_numaxes())),
                tuple(joy.get_button(b) for b in range(joy.get_numbuttons())),
                joy.get_hat(0) if joy.get_numhats() else (0,0))
        except self.pg.error:
            return None

    def close(self):
        try:
            self.pg.joystick.quit()
            self.pg.display.quit()
        except Exception:
            pass


def choose_backend():
    # The Daxa in Xbox mode has known native button masks. Do not guess
    # those indices from the name of a raw SDL joystick if XInput can read it.
    native=None
    force_sdl=os.environ.get("WHEELCHAIR_GAMEPAD_BACKEND","").lower()=="sdl"
    try:
        native=XInputBackend()
        if not force_sdl and native.devices():
            return native
    except Exception:
        native=None
    try:
        return SDLBackend()
    except Exception:
        return native


class Keyboard:
    def __init__(self):
        self.user32=ctypes.windll.user32
        self.previous=set()
    def sample(self):
        keys="WASDXQGKNBC12345"
        pressed={c for c in keys if self.user32.GetAsyncKeyState(ord(c))&0x8000}
        if self.user32.GetAsyncKeyState(13)&0x8000:
            pressed.add("ENTER")
        edges=pressed-self.previous
        self.previous=pressed
        return pressed,edges


def run_self_test():
    assert ctypes.sizeof(XInputGamepad)==12
    assert ctypes.sizeof(XInputState)==16
    mapping=Mapping()
    assert mapping.motion(Sample((0,-1),()))==(1,0)
    assert mapping.motion(Sample((1,0),()))==(0,-1)
    assert mapping.motion(Sample((0,1),()))==(-1,0)
    assert mapping.motion(Sample((0.1,-0.1),()))==(0,0)
    assert mapping.motion(Sample((0,0),(),(1,1)))==(1,-1)
    assert approach(0,0.6,0.04)==0.04
    assert not button(Sample((),(1,)),-1)
    c=Calibration()
    # A deliberately different generic controller: axes 3 and 2,
    # positive forward and negative right, offset neutral values.
    centre=(0.0,0.0,0.1,-0.1)
    c.update(Sample(centre,()),enter=True)
    c.update(Sample((0,0,0.1,0.9),()))
    c.update(Sample(centre,()))
    c.update(Sample((0,0,-0.9,-0.1),()))
    c.update(Sample(centre,()))
    c.update(Sample(centre,(0,0,1)))
    c.update(Sample(centre,(0,0,0)))
    c.update(Sample(centre,(1,0,0)))
    c.update(Sample(centre,(0,0,0)))
    c.update(Sample(centre,(0,1,0)))
    assert c.phase=="done"
    assert (c.mapping.forward_axis,c.mapping.forward_sign)==(3,1)
    assert (c.mapping.right_axis,c.mapping.right_sign)==(2,-1)
    assert (c.mapping.stop,c.mapping.slower,c.mapping.faster)==(2,0,1)
    assert c.mapping.motion(Sample((0,0,-0.9,0.9),()))[0]>0.7
    assert c.mapping.motion(Sample((0,0,-0.9,0.9),()))[1]<-0.7
    assert 0 < mapping.motion(Sample((0,-0.35),()))[0] < 0.35
    assert smooth_command(0,0.6,0.05,2,3)==0.1
    assert abs(smooth_command(0.2,0,0.05,2,3)-0.05)<1e-9
    remap=SpeedButtonCalibration(mapping)
    remap.update(Sample((0,0),()))
    remap.update(Sample((0,0),(False,)*7+(True,)))
    remap.update(Sample((0,0),()))
    remap.update(Sample((0,0),(False,)*8+(True,)))
    assert remap.phase=="done" and remap.mapping.slower==7 and remap.mapping.faster==8
    assert remap.mapping.forward_axis==mapping.forward_axis
    assert mapping.slower==4 and mapping.faster==5
    print("PASS: keyboard, XInput, radial response, calibration and speed-button remapping.")


def main(args=None):
    if "--self-test" in sys.argv[1:]:
        run_self_test()
        return
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from std_msgs.msg import UInt8

    class WheelchairController(Node):
        def __init__(self):
            super().__init__("wheelchair_controller")
            self.publisher=self.create_publisher(Twist,"/cmd_vel",10)
            self.level_publisher=self.create_publisher(UInt8,"/speed_level",1)
            self.keyboard=Keyboard()
            self.backend=choose_backend()
            self.mode="KEYBOARD"
            self.device=None
            self.mapping=None
            self.calibration=None
            self.speed_calibration=None
            self.mappings={}
            self.neutral_since=None
            self.guard=True
            self.old_buttons=set()
            self.speed_level=LEVEL_DEFAULT
            self.current_linear=0.0
            self.current_angular=0.0
            self.running=True
            self.reset_button=False
            self.last_input_time=time.monotonic()
            self.last_level_sent=-math.inf
            self.publish_level()
            self.timer=self.create_timer(DT,self.read_inputs)
            self.log("SMART WHEELCHAIR V5.1 | Virtual keyboard + gamepad")
            self.log("W/S maju-mundur | A/D belok | 1-5 level | X stop | Q quit")
            self.log("G gamepad | N perangkat berikutnya | K keyboard | C kalibrasi penuh | B tombol kecepatan")
            if self.backend:
                self.log("Backend: "+self.backend.name)
                self.show_devices(self.backend.devices())
            else:
                self.log("Tidak ada backend gamepad. Keyboard tetap aktif.")

        def log(self,message):
            self.get_logger().info(message)

        def show_devices(self,devices):
            if not devices:
                self.log("Belum ada gamepad. Hubungkan, lalu tekan G.")
            for i,d in enumerate(devices,1):
                self.log(f"Gamepad {i}: {d.name} (ID {d.id})")

        def publish_command(self,linear,angular):
            msg=Twist()
            msg.linear.x=float(linear)
            msg.angular.z=float(angular)
            self.publisher.publish(msg)

        def publish_level(self):
            msg=UInt8()
            msg.data=self.speed_level
            self.level_publisher.publish(msg)
            self.last_level_sent=time.monotonic()

        def hard_stop(self):
            self.current_linear=self.current_angular=0.0
            self.publish_command(0.0,0.0)

        def enter_guard(self):
            self.hard_stop()
            self.guard=True
            self.neutral_since=None
            self.old_buttons=set()

        def select_device(self,next_device=False):
            self.enter_guard()
            self.calibration=None
            self.speed_calibration=None
            if self.backend is None:
                self.log("Gamepad tidak tersedia. Keyboard tetap aktif.")
                self.mode="KEYBOARD"
                return
            try:
                devices=self.backend.devices()
            except Exception as e:
                self.log(f"Gagal membaca perangkat: {e}")
                devices=[]
            self.show_devices(devices)
            if not devices:
                self.device=None
                self.mode="GAMEPAD"
                return
            ids=[d.id for d in devices]
            selected=ids.index(self.device.id) if self.device and self.device.id in ids else -1
            index=((selected+1)%len(ids) if next_device else max(selected,0))
            self.device=devices[index]
            self.mode="GAMEPAD"
            self.mapping=self.mappings.get(self.device.id)
            if self.mapping is None and self.device.standard:
                self.mapping=Mapping()
            self.log(f"Gamepad terpilih: {index+1} — {self.device.name}")
            if self.mapping is None:
                self.begin_calibration()
            else:
                self.log(f"STOP={self.mapping.stop}, turun={self.mapping.slower}, naik={self.mapping.faster}.")
                self.log("Lepaskan analog/tombol. LB turun, RB naik (Xbox); B untuk mapping ulang tombol.")

        def begin_calibration(self):
            if self.device is None:
                self.log("Pilih gamepad dengan G dahulu.")
                return
            self.enter_guard()
            self.speed_calibration=None
            self.calibration=Calibration()
            self.log("KALIBRASI: lepaskan seluruh analog, lalu tekan Enter.")

        def begin_speed_calibration(self):
            if self.device is None or self.mapping is None:
                self.log("Pilih gamepad dengan G dan selesaikan kalibrasi dahulu.")
                return
            self.enter_guard()
            self.calibration=None
            self.speed_calibration=SpeedButtonCalibration(self.mapping)
            self.log("MAPPING TOMBOL: lepaskan analog dan semua tombol dahulu.")

        def change_level(self,level):
            level=max(1,min(5,level))
            if level!=self.speed_level:
                self.speed_level=level
                self.publish_level()
                self.log(f"Speed Level: {level}/5")

        def gamepad_motion(self,keys,edges):
            if self.device is None or self.backend is None:
                self.hard_stop()
                return None
            try:
                self.backend.poll()
                sample=self.backend.read(self.device.id)
            except Exception:
                sample=None
            if sample is None:
                self.hard_stop()
                self.device=None
                self.mapping=None
                self.calibration=None
                self.speed_calibration=None
                self.log("Gamepad terputus. Gerakan berhenti. G untuk sambungkan ulang, K untuk keyboard.")
                return None
            if self.speed_calibration:
                message=self.speed_calibration.update(sample)
                if message: self.log(message)
                if self.speed_calibration.phase=="done":
                    self.mapping=self.speed_calibration.mapping
                    self.mappings[self.device.id]=self.mapping
                    self.speed_calibration=None
                    self.enter_guard()
                    self.log("Lepaskan analog/tombol. Gunakan tombol baru untuk level.")
                self.hard_stop()
                return None
            if self.calibration:
                message=self.calibration.update(sample,"ENTER" in edges)
                if message: self.log(message)
                if self.calibration.phase=="done":
                    self.mapping=self.calibration.mapping
                    self.mappings[self.device.id]=self.mapping
                    self.calibration=None
                    self.enter_guard()
                self.hard_stop()
                return None
            if self.mapping is None:
                self.hard_stop()
                return None

            m=self.mapping
            forward,angular=m.motion(sample)
            pressed={i for i,b in enumerate(sample.buttons) if b}
            new_buttons=pressed-self.old_buttons
            self.old_buttons=pressed
            if button(sample,m.stop) or "X" in keys:
                if not self.guard:
                    self.log("STOP — lepaskan analog dan tombol.")
                self.enter_guard()
                return None
            if self.guard:
                neutral=(abs(forward)<1e-6 and abs(angular)<1e-6 and not pressed)
                if not neutral:
                    self.neutral_since=None
                elif self.neutral_since is None:
                    self.neutral_since=time.monotonic()
                elif time.monotonic()-self.neutral_since>=0.25:
                    self.guard=False
                    self.log("Gamepad siap.")
                self.hard_stop()
                return None
            if new_buttons:
                self.log(f"Tombol gamepad: {sorted(new_buttons)}")
            if m.slower in new_buttons:
                self.change_level(self.speed_level-1)
            if m.faster in new_buttons:
                self.change_level(self.speed_level+1)
            return forward,angular

        def read_inputs(self):
            now=time.monotonic()
            dt=max(0.0,min(0.1,now-self.last_input_time))
            self.last_input_time=now
            if now-self.last_level_sent>=LEVEL_PERIOD:
                self.publish_level()
            keys,edges=self.keyboard.sample()
            if "Q" in keys:
                self.hard_stop()
                self.running=False
                return
            if "K" in edges:
                self.mode="KEYBOARD"
                self.calibration=None
                self.speed_calibration=None
                self.enter_guard()
                self.log("Mode keyboard.")
                return
            if "G" in edges or "N" in edges:
                self.select_device("N" in edges)
                return
            if "C" in edges and self.mode=="GAMEPAD":
                self.begin_calibration()
                return
            if "B" in edges and self.mode=="GAMEPAD":
                self.begin_speed_calibration()
                return
            if "X" in keys and self.mode=="KEYBOARD":
                self.hard_stop()
                return
            for i in range(1,6):
                if str(i) in edges:
                    self.change_level(i)

            if self.mode=="GAMEPAD":
                motion=self.gamepad_motion(keys,edges)
                if motion is None: return
                linear,angular=motion
            else:
                linear=float(("W" in keys)-("S" in keys))
                angular=float(("A" in keys)-("D" in keys))
                # After switching back from a gamepad, require neutral keys
                # before the keyboard can take over. At startup this clears
                # as soon as the user releases movement keys.
                if self.guard:
                    if linear or angular:
                        self.hard_stop()
                        return
                    self.guard=False
            factor=self.speed_level/5.0
            self.current_linear=smooth_command(self.current_linear,
                linear*MAX_LINEAR*factor,dt,2.0,3.0)
            # Level changes translation only; steering keeps the same response.
            self.current_angular=smooth_command(self.current_angular,
                angular*MAX_ANGULAR,dt,4.5,6.0)
            self.publish_command(self.current_linear,self.current_angular)

        def close(self):
            if self.backend:
                self.backend.close()

    rclpy.init(args=args)
    node=None
    try:
        node=WheelchairController()
        while rclpy.ok() and node.running:
            rclpy.spin_once(node,timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.hard_stop()
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=="__main__":
    main()
