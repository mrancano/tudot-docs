#!/usr/bin/python3
# -*- coding: utf-8 -*-
# Copyright 2022-2023 Baader-Planetarium GmbH
# 6.11.2023

"""
Baader-Planetarium GmbH Python Dome control example library.
Only optional external dependency is pwi4_client.py
for sayncing the dome to a running Planewave PWI4 instance.

BasicDome Example:

import bp_dome                                     # import the library

MyDome = bp_dome.BasicDome(ip = '192.168.14.106')  # init dome class
MyDome.show_status()                               # pretty print status dictionary
{......
.....}
MyDome.shutter_open()                              # Fully open the dome shutter
MyDome.shutter_open()                              # Fully open the dome shutter
>>> True
MyDome.flap_open()                                 # Fully open the dome flap
>>> True
# goto 180 deg, turning clockwise with 50% speed:
MyDome.azi_goto(position=180, direction=CLOCKWISE, speed_limit=0.5)
>>> True
MyDome.enable_shield_follow_shutter(window=25)     # shield will follow shutter with 25 degree window offset
MyDome.shutter_goto(pos=20.0)                      # move shutter to 20 deg
>>> True
MyDome.shutter_goto(pos=70.0)                      # move shutter to 27 deg
>>> True
MyDome.disable_shield_follow_shutter()
>>> True
MyDome.shield_retract()                            # retract solar-shield
>>> True
MyDome.close()                                     # close shutter and flap
>>> True
MyDome.azi_goto(0)                                 # move azimuth to position 0 degree
>>> True

---

AllSkyDome Example:
MyDome = bp_dome.AllSkyDome("XXX.XXX.XXX.XXX")
MyDome.connect():    # Connect to dome and start background status update thread
MyDome.open_seg1()       # Open dome segment 1
"""

import socket
import struct
import time
import json
import sys
from pprint import pprint
import threading
import signal
import os
import enum
from random import random

DEFAULT_IP_ADDR = "10.11.10.1"
TCP_CMD_PORT = 12358
BUFFER_SIZE = 8192

UPDATE_EVERY_X_S = 0.1 #100ms
SHIELD_SHUTTER_BASE_OFFSET = 30.0	# percentage of encoder range ~ roughly degrees
DEBUG_COM = False
SHOW_SYNC = False


#Try Importing Planewave Interface 4 library: "pwi4_client.py"
try:
    import lib.pwi4_client as pwi4
    PWI4_CLIENT_AVAILABLE = True
except ImportError:
    PWI4_CLIENT_AVAILABLE = False


def clear_screen():
    """Clear screen on Unix OS"""
    os.system('clear')

def clear_screen_windows():
    """Clear screen on windows OS."""
    os.system('cls')

# Get operating system
if os.name =='nt':
    os_type = 'nt'
    clear = clear_screen_windows
else:
    clear = clear_screen
    os_type = 'unix'

class ENUM(enum.IntEnum):
    @classmethod
    def items(cls):
        return set(item.value for item in cls)

# Direction Enum
class DIR(ENUM):
    NONE = -1
    CLOCKWISE = 0
    CW = 0
    COUNTER_CLOCKWISE = 1
    CCW = 1

#  Decorator returning threaded function
def return_threaded(fn):
    """threaded decorator. Starts function in new child thread and returns handler object"""
    def wrapper(*args, **kwargs):
        thread = threading.Thread(target=fn, args=args, kwargs=kwargs, daemon=True, name=fn.__name__)
        # thread.start()  # instead start thread manually with thread.start()
        return thread
    return wrapper

# Decorator starting function as new thread
def threaded(fn):
    """threaded decorator. Starts function in new child thread."""
    def wrapper(*args, **kwargs):
        thread = threading.Thread(target=fn, args=args, kwargs=kwargs, daemon=True, name=fn.__name__)
        thread.start()
        return
    return wrapper

class Dome():
    """
    Baader-Planetarium Dome Class
    Keyword arguments:
        ip   -- ip address of dome bsae controller (eg "192.168.1.101")
        port -- dome communication port (default=12358)
    """
    def __init__(self, ip:str=DEFAULT_IP_ADDR, port:int=TCP_CMD_PORT):

        self._status_dict = {}
        self._do_disconnect_flag:bool = False
        self._auto_update_thread:threading.Thread = None
        self._auto_update_period_sec = UPDATE_EVERY_X_S
        self._is_synced = False

        self._buffer = bytearray(BUFFER_SIZE)
        self._status_dict:dict = {}
        self._is_connected:bool = False
        self._ts_last_status_sec:float = 0.0

        self.port:int = port
        self.sock = None
        try:
            # Check if valid IP adress
            _ = socket.inet_aton(ip)
            self.ip_addr = ip

        except OSError as error:
            raise ValueError('{} is not a valid IP address: {}'.format(ip, error))
            return

        self._lock = threading.Lock()
        self._new_status_available = threading.Event()

        # register exit signal handlers
        signal.signal(signal.SIGINT, self._exit_gracefully)
        signal.signal(signal.SIGTERM, self._exit_gracefully)
        if os_type != 'nt':
            signal.signal(signal.SIGQUIT, self._exit_gracefully)
        return

    @property
    def status_dict(self):
        self._lock.acquire()
        ret_dict = self._status_dict
        self._lock.release()
        return ret_dict

    @status_dict.setter
    def status_dict(self, new_dict: dict):
        self._lock.acquire()
        self._status_dict = new_dict
        self._lock.release()
        return

    def is_new_status_available(self):
        """Blocks until a new status is retrieved by background auto update-thread"""
        if self.is_connected:
            return self._new_status_available.wait(timeout = self._auto_update_period_sec*2)
        return False

    @property
    def is_connected(self):
        """Return connection state"""
        return self._is_connected

    def connect(self, period_sec:float = 0.5):
        """Connect to dome and start auto update status dict thread"""
        self._do_disconnect_flag = False

        if self.get_status():
            self._is_connected = True
            #print('Connected to dome ({}:{})'.format(self.ip_addr, self.port))
            self._auto_update_thread = self._auto_update_status_thread_func(period_sec)
            self._auto_update_thread.start()
            return True
        else:
            return False

    def disconnect(self):
        """Stop the thread auto-updating the status dict"""
        if self.is_connected:
            self._do_disconnect_flag = True
            return self._auto_update_thread.join()
        return True

    def reboot(self):
        """Reboot the dome controller (takes ~30s)"""
        req = {'req': 'reboot'}
        return self._is_ack(self._send_dict(req))

    def restart(self):
        """Restart the dome control software (takes ~30s)"""
        req = {'req': 'restart'}
        return self._is_ack(self._send_dict(req))

    def get_status(self):
        """Get the dome status dictionary (-> MyDome.status_dict)"""
        req = {'req': 'status'}
        rep = self._send_dict(req)
        if rep:
            self.status_dict = rep.get('status')
        return self._is_ack(rep)

    def show_status(self):
        """print the dome status dictionary"""
        self.get_status()
        pprint(self.status_dict)
        return

    def stop_all(self):
        """
        Stop all drives. This can be issued at any time.
        It and will also work even if the dome is set to MANUAL mode (it will not LOCK the drives)
        """
        req = {'req': 'stop_all'}
        return self._is_ack(self._send_dict(req))

    def open(self):
        """Open the dome shutter and flap (until endstop)"""
        req = {'req': 'open'}
        return self._is_ack(self._send_dict(req))

    def close(self):
        """Close dome shutter and flap (until endstop)"""
        req = {'req': 'close'}
        return self._is_ack(self._send_dict(req))

    def light_off(self):
        """Lights off"""
        req = {'req': 'light_off'}
        return self._is_ack(self._send_dict(req))

    def light_white(self):
        """Lights white on (red light off)"""
        req = {'req': 'light_white'}
        return self._is_ack(self._send_dict(req))

    def light_red(self):
        """Red Light on (white light off)"""
        req = {'req': 'light_red'}
        return self._is_ack(self._send_dict(req))

    def disable_eclosure_on_weather_alarm(self, i_am_aware_of_the_consequences:bool=False):
        """Disable emergency-closure on weather alarm. Only do that if there is a known malfunction
        of the weather (wind/rain) sensor and you have better data to rely on judging the weather situation!
        No guarantee for weathering damages of dome or equipment!
        """
        if i_am_aware_of_the_consequences:
            req = {'req': 'disable_eclosure_on_weather_alarm'}
            return self._is_ack(self._send_dict(req))
        else:
            return False

    def enable_eclosure_on_weather_alarm(self):
        """Enable emergency-closure on weather alarm"""
        req = {'req': 'enable_eclosure_on_weather_alarm'}
        return self._is_ack(self._send_dict(req))

    def set_com_timeout(self, timeout_sec:float = 180.0):
        """Set the communication timeout [sec]. The dome will do an emergency
        closure if no communication is registered via TCP/IP or RS232 commands for
        the set period os seconds. Valid range = [10, 1800] seconds.
        """
        if ((timeout_sec >= 10.0) and (timeout_sec <= 1800.0)):
            req = {'req': 'set_com_timeout', 'timeout_sec': timeout_sec}
            return self._is_ack(self._send_dict(req))
        else:
            print('ERROR: Communication timeout intervall not valid! Valid range= [10, 1800].')
            return False

    def get_network_conf(self):
        """Returns the systemd-networkd network configuration file."""
        req = {'req': 'get_network_conf'}
        rep = self._send_dict(req)
        if rep:
            network_conf = rep.get('network_conf')
            pprint(network_conf)
        return self._is_ack(rep)

    def set_network_conf(self, mode:str, ip:str = None, netmask:str = None, gateway:str = None, dns:str = None, i_am_fully_aware_of_the_consequences:bool = False):
        """
        Write systemd-networkd wired.network configuration file:

        If mode is set to "static" a valid ip-address is mandatory.
        Netmask, Gateway and DNS addresses are always optional.

        The settings are validated on the dome controller itself.
        You will get an error msg.

        This does not protect you from making settings that will not work with your
        current network configuration. Please make really sure you know waht you are doing!

        The configuration will not take effect until the next reboot.
        You are advised to set the configuration, then read it back with get_network_conf()
        to make sure it is really set the way you intend to.

        Static Example:

        [Match]
        Name=eth0

        [Network]
        #DHCP=ipv4
        Address=192.168.0.123/24
        Gateway=192.168.0.1
        DNS=192.168.0.1
        Address=169.254.123.58/16  # ipv4 local link (APIPA) fallback address

        DHCP Example:

        [Match]
        Name=eth0

        [Network]
        DHCP=ipv4
        #Address=
        #Gateway=
        #DNS=
        Address=169.254.123.58/16  # ipv4 local link (APIPA) fallback address

        The ipv4 local link (APIPA) fallback address '169.254.123.58/16' is always added.
        If anything goes wrong, directly connect a computer with static address eg. 169.254.123.1/16 (subnet_mask = 255.255.0.0)
        in order to reach the dome controller and correct the ip-configuration again.
        """

        if not i_am_fully_aware_of_the_consequences:
            print("Error: Missing the 'i_am_fully_aware_of_the_consequences' flag!")
            return False

        try:
            if mode not in ['dhcp', 'static']:
                print('Error: "mode" must be "dhcp" or "static"!')
                return False

            req = {'req': 'set_network_conf', 'mode': f'{mode}', 'ip': f'{ip}', 'mask': f'{netmask}', 'gw': f'{gateway}', 'dns': f'{dns}'}

            print(req)
            return self._is_ack(self._send_dict(req))

        except Exception as e:
            print(f"Error: {e}")
            return False

    def _is_ack(self, reply_dict:dict):
        """
        Return True is dict contains key:value 'rep':'ACK'
        Print error if contains key 'err' .
        """
        if reply_dict is None:
            return False
        else:
            ack = reply_dict.get('rep')
            if ack == 'ACK':
                return True
            else:
                err = reply_dict.get('err')
                if err:
                    print(f'ERROR: {err}')
                return False

    def _pack_dict(self, data_dict: dict)->bytes:
        """Pack python dict to JSON (utf-8 encoding and append to 4 bytes message length)"""
        data_json = json.dumps(data_dict).encode('utf-8')
        return struct.pack('!I', len(data_json)) + data_json

    def _unpack_dict(self, data_bytes: bytes)->dict:
        """Unpack dict. Return None on fail."""
        reply_dict = None
        reply_dict = json.loads(data_bytes[4:], strict = False)
        return reply_dict

    def _send_dict(self, request:dict):
        """Send json dict with request string to dome. open and close connection for each request"""
        buffer = b''
        reply_dict = None
        self._lock.acquire()
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(2.0)

            try:
                self.sock.connect((self.ip_addr, self.port))
            except OSError as exc:
                raise ConnectionError from exc

            try:
                self.sock.sendall(self._pack_dict(request))    # [4 bytes message length (!I)][message]
            except OSError as exc:
                raise ConnectionError from exc

            # Get length of message:
            buffer = self.sock.recv(BUFFER_SIZE)

            if len(buffer) >= 4:
                size = struct.unpack('!I', buffer[:4])[0]

                while len(buffer) < (size + 4):
                    chunk = self.sock.recv((size + 4) - len(buffer))
                    if not chunk:
                        break
                    buffer += chunk

            self.sock.shutdown(socket.SHUT_RDWR) # By convention, but not actually necessary
            self.sock.close()

            if buffer:
                reply_dict = self._unpack_dict(buffer)
                if DEBUG_COM is True:
                    pprint(reply_dict)
            else:
                self._is_connected = False
                print('ERROR: No response from dome!')
            return reply_dict

        except Exception as exc:
            raise ConnectionError("Failed to send request!") from exc

        finally:
            self._lock.release()

    def _exit_gracefully(self, signum, frame):
        """Stop all tests/threads etc."""
        self.disconnect()
        self.stop_all()
        sys.exit(0)

    @return_threaded
    def _auto_update_status_thread_func(self, period_sec:float=UPDATE_EVERY_X_S):
        """Get dome status dict every Xs in new thread (default=0.5s)"""
        self._do_disconnect_flag = False
        self._auto_update_period_sec = period_sec

        while not self._do_disconnect_flag:
            delta_t = time.time() - self._ts_last_status_sec
            if delta_t < self._auto_update_period_sec:
                time.sleep(self._auto_update_period_sec - delta_t)
            try:
                if self.get_status():
                    self._new_status_available.set()        # threading event to wait for new dome status
            except ConnectionError as exc:
                print(f'ERROR: {exc}')

            self._ts_last_status_sec = time.time()
        self._is_connected = False
        return

    def await_next_status_update(self, timeout_sec: float=None):
        """Await dome status update of background thread
        blocks until new status dict is retrieved from dome if no
        timeout is set.
        Returns True if status_available event was set by update-thread.
        """
        if not self.is_connected:
            self.connect()
        return self._new_status_available.wait(timeout_sec)

    def help(self):
        """Print all available class methods"""
        method_list = [func for func in dir(self) if callable(getattr(self, func)) and not func.startswith("__") and not func.startswith("_")]

        print("\nAvailable dome functions:\n-------------------------")
        for method in method_list:
                print(f".{method}()")
        return


class BasicDome(Dome):
    """
    Basic SlitDome featuring AzimuthDrive with encoder for azi_goto positioning,
    Flap and Shutter (without encoder
    """
    def __init__(self, ip:str=DEFAULT_IP_ADDR, port:int=TCP_CMD_PORT):
        super().__init__(ip, port)
        self._random_test_thread = None
        self._do_stop_random_test_flag = False
        self._pwi4_sync_thread = None
        self._pwi4_sync_stop_flag:bool = False
        self.pwi4_mount = None
        self._hysteresis = 0.2

    def _exit_gracefully(self, signum, frame):
        """stop PWI4 sync, random_test and disconnect"""
        self._pwi4_sync_stop_flag = True
        self._do_stop_random_test_flag = True
        self._do_disconnect_flag = True
        return super()._exit_gracefully(signum, frame)

    def park(self, position:float=0.0):
        """Close the dome shutter and flap and rotate the azimuth to a desired position."""
        return self.close() and self.azi_goto(position=position, speed_limit=0.5)

    def is_closed(self):
        """Return true if the dome is closed"""
        if not self.is_connected:
            if not self.get_status():
                print("ERROR: Could not retrieve dome status!")
        return (self.status_dict["SlitDome"]["Shutter"]["state"] in ["CLOSED", "LOCKED"])

    def shutter_open(self):
        """Open the shutter (until endstop)"""
        req = {'req': 'shutter_open'}
        return self._is_ack(self._send_dict(req))

    def shutter_close(self):
        """Close the shutter (until endstop). Flap has to be closed first."""
        req = {'req': 'shutter_close'}
        return self._is_ack(self._send_dict(req))

    def shutter_stop(self):
        """Stop shutter movement."""
        req = {'req': 'shutter_stop'}
        return self._is_ack(self._send_dict(req))

    def flap_open(self):
        """Fully open the dome flap (until endstop)."""
        req = {'req': 'flap_open'}
        return self._is_ack(self._send_dict(req))

    def flap_close(self):
        """Fully close the dome flap. (Shutter must be outside collision range)."""
        req = {'req': 'flap_close'}
        return self._is_ack(self._send_dict(req))

    def flap_stop(self):
        """Stop the flap movement."""
        req = {'req': 'flap_stop'}
        return self._is_ack(self._send_dict(req))

    def azi_stop(self):
        """Stop the azimuth drive movement."""
        req = {'req': 'azi_stop'}
        return self._is_ack(self._send_dict(req))

    def azi_zero(self):
        """Rotate clockwise until the azimuth zeroing/homing switch is activated. Decelerate, then slowly return to switch position.\\"""
        req = {'req': 'azi_zero'}
        return self._is_ack(self._send_dict(req))
        
    def azi_rot_cw(self):
        """Rotate azimuth clockwise"""
        req = {'req': 'azi_rot_cw'}
        return self._is_ack(self._send_dict(req))

    def azi_rot_ccw(self):
        """Rotate azimuth clockwise"""
        req = {'req': 'azi_rot_ccw'}
        return self._is_ack(self._send_dict(req))

    def azi_goto(self, position:float, direction:DIR = None, speed_limit:float=None):
        """Rotate the dome azimuth to a desired position
        Parameters:
            position (float):       Target position 0.0°-360.0°
            direction (int):        Direction of movement. (default=None). If None dome will choose the shorter direction.
            speed_limit (float):    Speed limit (0.1-1.0). (default=None). If None dome will rotate at maximum speed.
        """
        position = (position % 360.0)

        req = {'req': 'azi_goto', 'pos': position}

        if direction in DIR.items():
            req['dir'] = direction

        if speed_limit is not None:
            if speed_limit < 0.0:   speed_limit = 0.0
            elif speed_limit > 1.0: speed_limit = 1.0
            req['spd'] = speed_limit

        return self._is_ack(self._send_dict(req))

    def azi_set_max_val(self, max_raw_val:int):
        """Set maximum raw encoder value.
        Parameters:
            max_raw_val(int):   Max. value which equals 360 degrees. used to optimize relative encoder ticks.
        """

        if ((max_raw_val >= 1000) and (max_raw_val <= 32767)):
            req = {'req': 'azi_enc_set_max_raw_val', 'max_raw_val': max_raw_val}
            return self._is_ack(self._send_dict(req))
        else:
            print("ERROR: Invalid range. Valid range = [1000, 32767]")
            return False

    def azi_set_offset(self, offset_deg:float):
        """Set azimuth encoder offset [degrees]."""
        if ((-360.0 < offset_deg) and (offset_deg < 360.0)):
            req = {'req': 'azi_enc_set_offset', 'offset_deg': offset_deg}
            return self._is_ack(self._send_dict(req))
        else:
            print("ERROR: Invalid range. Valid range = [-360.0, 360.0]")
            return False

    @return_threaded
    def _sync_to_pwi4_thread_func(self, host: str="127.0.0.1", port: int=8220, offset:float = 0, update_intervall_s:float = 0.5):
        """Threaded function syncing the dome to running PWI4 instance.

        Parameters:
            host(str):              PWI4 host ip address.
            port(int):              PWI4 port.
            offset(float):          offset in dergrees.
            update_intervall_s:     sync dome to telescope every X seconds.
        """
        last_pos = 0.0
        current_pos = 0.0
        if update_intervall_s < 0.5:
            update_intervall_s = 0.5  # limit to 0.5s

        pwi4_instance = pwi4.PWI4(host, port)

        try:
            pwi4_status = pwi4_instance.status()

        except Exception as error:
            print("ERROR: Could not get mount status: {}".format(error))
            return

        if not pwi4_status.mount.is_connected:
            print("Error: Mount is not connected to PWI4!")
            return

        print("Dome will follow mount connected to PWI4 ({}:{})...".format(host, port))

        while not self._pwi4_sync_stop_flag:
            pwi4_status = pwi4_instance.status()
            current_pos = round(pwi4_status.mount.azimuth_degs, 2) + offset

            # If mount position differs more than hysteresis, send new goto command.
            if (abs(current_pos - last_pos)%360.0 > self._hysteresis):
                self.azi_goto(position=current_pos)

            #else get status so the dome does not close due to COM-Timeout.
            else:
                self.get_status()

            last_pos = current_pos

            if SHOW_SYNC:
                print("AZIMUTH GOTO: {} deg...".format(s.mount.azimuth_degs))
            time.sleep(update_intervall_s)

        self.azi_stop()
        print("Dome stops following mount connected to PWI4 ({}:{}).".format(host, port))
        return

    def pwi4_sync_enable(self, host: str="127.0.0.1", port: int=8220, offset_degs:float=0.0, update_interval_s:float = 0.5):
        """Start syncing dome to mount connected to PWI4 (Planewave Interface 4).
        Dome will use the current "azimuth_degs" as GOTO target.

        Parameters:
            host (str, optional):                   IP address of PC running PWI4. Defaults to "127.0.0.1".
            port (int, optional):                   PWI4 API port. Defaults to 8220.
            offset_degs (float, optional):          Constant offset in degs., Can be sued to center Telescope in dome slit. Defaults to 0 deg.
            update_interval_s (float, optional):    Update GOTO interval. Defaults to 0.5 sec.
        """
        if not PWI4_CLIENT_AVAILABLE:
            print("ERROR: PWI4 client library is not available!")
            return False

        elif self._is_synced:
            print("ERROR: Dome is already synced!")
            return

        try:
            _ = socket.inet_aton(host)

        except Exception as error:
            print(f'{host} is not a valid IPv4 address: {error}')

        try:
            self._pwi4_sync_stop_flag = False
            self._pwi4_sync_thread = self._sync_to_pwi4_thread_func(host, port, offset_degs, update_interval_s)
            self._pwi4_sync_thread.start()

        except Exception as error:
            print(f'Failed starting "sync-to_pwi4-thread: {error}"')
            return False

        self._is_synced = True
        return True

    def pwi4_sync_disable(self):
        """Disable syncing dome to PWI4 mount."""
        self._pwi4_sync_stop_flag = True
        return self._pwi4_sync_thread.join()

    def random_test_start(self, random_azi_speed:bool = False, shutter:bool = False):
        """ Start random Test. Dome will go to random azimuth positions with random delays between 0.5 and 15s.

        Parameters:
            random_azi_speed(bool):     if True, random azimuth speed between 10% and 100% is used.
        """

        self._do_stop_random_test_flag = False
        self._random_test_thread = self._random_test_thread_func(random_azi_speed = random_azi_speed)
        return self._random_test_thread.start()

    def random_test_stop(self):
        """ Stop random test"""
        self._do_stop_random_test_flag = True
        return self._random_test_thread.join()

    @return_threaded
    def _random_test_thread_func(self, random_azi_speed:bool = False, shutter:bool = False):
        """Threaded random test function."""
        print('Random Test start...')

        while not self._do_stop_random_test_flag:
            try:
                azi_target = round(random() * 360.0, 1)
                azi_direction = DIR.CLOCKWISE if random() < 0.5 else DIR.COUNTER_CLOCKWISE
                if random_azi_speed:
                    azi_speed_limit = round(0.1 + random()*0.9, 2)
                else:
                    azi_speed_limit = 1.0
                print(f'AZIMUTH_GOTO: POS: {azi_target:.1f} DIR: {azi_direction} SPEED: {azi_speed_limit:.1f}')
                self.azi_goto(azi_target, azi_direction, azi_speed_limit)

                sleep_time = round(random() * 15 + 0.5 , 1)
                print(f'Random test sleep: {sleep_time:.1f}s')
                time.sleep(sleep_time)

            except Exception as e:
                print(f'ERROR: {e}')

        self.azi_stop()
        print('Random test stop')
        return


class AdvancedDome(BasicDome):
    """
    Advanced Dome featuring geared drive for high rotation speeds (up to 40deg/s) and
    shutter encoder for shutter_goto positioning.
    """

    def is_closed(self):
        """Return true if the dome is closed"""
        if not self.is_connected:
            if not self.get_status():
                print("ERROR: Could not retrieve dome status!")
        return (self.status_dict["AdvancedDome"]["Shutter"]["state"] in ["CLOSED", "LOCKED"])

    def shutter_goto(self, position:float):
        """Move shutter to desired position. (If "shield_follow_shutter" is enabled, also move shield with offset=SHIELD_SHUTTER_BASE_OFFSET)
        Parameters:
            position (float): Shutter position in 0-100 % of opening. Corresponds approx. to degrees (with respect to dome center)
        """
        if position < 0.0:      position = 0.0
        elif position > 100.0:  position = 100.0

        req = {'req': 'shutter_goto', 'pos': position}
        return self._is_ack(self._send_dict(req))

    def shutter_teach_encoder(self):
        """Start the shutter encoder teach procedure. (Only needed on installation or maintenance)

        - Shutter must be in "CLOSED" state.
        - The teaching of the encoder start position takes 5s. (state: "ENC_TEACH_MIN")
        - The shutter will then open automatically until the "FULLY_OPEN" endstop. (state: "ENC_TEACH_GO_MAX")
        - The teaching of the "FULLY_OPEN" position takes another 5s. (state: "ENC_TEACH_MAX")
        - The shutter will then remain in state "FULLY_OPEN"
        """
        req = {'req': 'shutter_teach_encoder'}
        return self._is_ack(self._send_dict(req))

    @return_threaded
    def _random_test_thread_func(self, random_azi_speed:bool = False, shutter:bool=False):
        """Go to random azimuth positions."""
        print('Random Test start...')

        while not self._do_stop_random_test_flag:
            try:
                azi_target = round(random() * 360.0, 1)

                rand_dir = random();
                if rand_dir < 0.33:
                    azi_direction = DIR.CLOCKWISE
                elif (0.33 <= rand_dir < 0.67):
                    azi_direction = DIR.COUNTER_CLOCKWISE
                else:
                    azi_direction = DIR.NONE

                if random_azi_speed:
                    azi_speed_limit = round(0.1 + random()*0.9, 2)
                else:
                    azi_speed_limit = 1.0

                print(f'AZIMUTH_GOTO: POS: {azi_target:.1f} DIR: {azi_direction} SPEED: {azi_speed_limit:.1f}')
                self.azi_goto(azi_target, azi_direction, azi_speed_limit)

                if shutter == True:
                    shutter_target = round(random() * 100.0, 1)
                    print(f'SHUTTER_GOTO: POS: {shutter_target:.1f}')
                    self.shutter_goto(position=shutter_target)

                    time.sleep(0.5)
                    self.get_status()

                    while ((self._status_dict.get("AdvancedBase").get("AzimuthDrive").get("target_pos") != None) or
                    (self._status_dict.get("AdvancedDome").get("ShutterDrive").get("target_pos") != None)):
                        self.get_status()
                        time.sleep(0.5)

                else:
                    while (self._status_dict.get("AdvancedBase").get("AzimuthDrive").get("target_pos") != None):
                        self.get_status()
                        time.sleep(0.5)

                time.sleep(2.0)
            except Exception as e:
                print(f'ERROR: {e}')

        self.azi_stop()
        self.shutter_stop()
        print('Random test stop')
        return


class AdvancedDomeShield(AdvancedDome):
    """
    Advanced SlitDome featuring Shutter encoder for shutter_goto positioning
    and SolarShield with encoder for shield_goto positioning
    """
    def __init__(self, ip:str=DEFAULT_IP_ADDR, port:int = TCP_CMD_PORT):
        super().__init__(ip, port)
        self._window = 30.0
        self._shield_follow_shutter = False

    def enable_shield_follow_shutter(self, window:float=30.0):
        """Enable the sun shield following the shutter on subsequent shutter_goto() commands with a specific offset (window for the telescope)"""
        if window <= 0.0 or window >= 100.0:
            print('ERROR: shield-shutter window must be >=0.0 and <=100.0.')
            return False

        self._shield_follow_shutter = True
        self._window = window
        return True

    def disable_shield_follow_shutter(self):
        """Disable the sun-shield following the shutter"""
        self._shield_follow_shutter = False
        return

    def shield_extend(self):
        """Fully extend the sun-shield (until endstop)"""
        req = {'req': 'shield_extend'}
        return self._is_ack(self._send_dict(req))

    def shield_retract(self):
        """Fully retract the sun-shield (until endstop)"""
        req = {'req': 'shield_retract'}
        return self._is_ack(self._send_dict(req))

    def shield_goto(self, position:float):
        """Move the sun-shield to a specific position 0-100% """
        if position < 0.0:      position = 0.0
        elif position > 100.0:  position = 100.0

        req = {'req': 'shield_goto', 'pos': position}
        return self._is_ack(self._send_dict(req))

    def shield_stop(self):
        """Stop the sun-shield drive"""
        req = {'req': 'shield_stop'}
        return self._is_ack(self._send_dict(req))

    def shield_teach_encoder(self):
        """Start the sun-shield encoder teach procedure. (Only needed on installation or maintenance)

        - Shield must be in "CLOSED" state (==fully retracted).
        - The teaching of the encoder start position takes 5s. (state: "ENC_TEACH_MIN")
        - The shutter will extend automatically until the "FULLY_OPEN" endstop. (state: "ENC_TEACH_GO_MAX")
        - The teaching of the "FULLY_OPEN" position takes another 5s. (state: "ENC_TEACH_MAX")
        - The shutter will then remain in state "FULLY_OPEN" (==fully extended)"""
        req = {'req': 'shield_teach_encoder'}
        return self._is_ack(self._send_dict(req))

    def shutter_goto(self, position:float):
        """Move shutter to desired position. (If "shield_follow_shutter" is enabled, also move shield with offset=SHIELD_SHUTTER_BASE_OFFSET)"""

        if position < 0.0:      position = 0.0
        elif position > 100.0:  position = 100.0

        req = {'req': 'shutter_goto', 'pos': position}
        ret = self._is_ack(self._send_dict(req))

        if self._shield_follow_shutter:
            shield_pos = position + SHIELD_SHUTTER_BASE_OFFSET - self._window
            ret &= self.shield_goto(position=shield_pos)
        return ret

    def shutter_stop(self):
        if self._shield_follow_shutter:
            return super().shutter_stop() and self.shield_stop()
        else:
            return super().shutter_stop()


class AllSkyDome(Dome):
    """"AllSkyDome class"""

    def open_left(self):
        """Open the left half of the dome, seen from door (segments 1 & 2)"""
        req = {'req': 'open_left'}
        return self._is_ack(self._send_dict(req))

    def close_left(self):
        """Close the left half of the dome, seen from door (segments 1 & 2)"""
        req = {'req': 'close_left'}
        return self._is_ack(self._send_dict(req))

    def open_right(self):
        """Open the right half of the dome, seen from door (segments 3 & 4)"""
        req = {'req': 'open_right'}
        return self._is_ack(self._send_dict(req))

    def close_right(self):
        """Close the right half of the dome, seen from door (segments 3 & 4)"""
        req = {'req': 'close_right'}
        return self._is_ack(self._send_dict(req))

    def left_half(self):
        """Open left side of the dome half way. (Open segment 1, 2 is closed)"""
        req = {'req': 'left_half'}
        return self._is_ack(self._send_dict(req))

    def right_half(self):
        """Open right side of the dome half way. (Open segment 4, 3 is closed)"""
        req = {'req': 'right_half'}
        return self._is_ack(self._send_dict(req))

    def open_top(self):
        """Open the top segments of the dome. (segments 2 & 3 open, 1 & 4 closed)"""
        req = {'req': 'open_top'}
        return self._is_ack(self._send_dict(req))

    def open_seg1(self):
        """Open segment 1, lower left seen from door."""
        req = {'req': 'open_seg1'}
        return self._is_ack(self._send_dict(req))

    def close_seg1(self):
        """Close segment 1, lower left seen from door."""
        req = {'req': 'close_seg1'}
        return self._is_ack(self._send_dict(req))

    def open_seg2(self):
        """Open segment 2, upper left seen from door."""
        req = {'req': 'open_seg2'}
        return self._is_ack(self._send_dict(req))

    def close_seg2(self):
        """Close segment 2, upper left seen from door."""
        req = {'req': 'close_seg2'}
        return self._is_ack(self._send_dict(req))

    def open_seg3(self):
        """Open segment 3, upper right seen from door."""
        req = {'req': 'open_seg3'}
        return self._is_ack(self._send_dict(req))

    def close_seg3(self):
        """Close segment 3, upper right seen from door."""
        req = {'req': 'close_seg3'}
        return self._is_ack(self._send_dict(req))

    def open_seg4(self):
        """Open segment 4, lower right seen from door."""
        req = {'req': 'open_seg4'}
        return self._is_ack(self._send_dict(req))

    def close_seg4(self):
        """Close segment 4, lower right seen from door."""
        req = {'req': 'close_seg4'}
        return self._is_ack(self._send_dict(req))

    def teach_encoders(self):
        """Teach segment encoders (if encoders are mounted).
        All segments must be closed first in order to start teaching.
        Teach minimum position (5s).
        Dome segments will open fully (approx. 14s depending on dome size).
        maximum position is teached (2s).
        """
        req = {'req': 'teach_enc'}
        return self._is_ack(self._send_dict(req))

    def goto(self, seg:int, position: float):
        """move segment X to position"""
        seg_goto = f'seg{seg}_goto'
        req = {'req': seg_goto, 'pos': position}
        return self._is_ack(self._send_dict(req))

    def left_goto(self, position:float):
        """move left side of dome (segment 1 and 2) to position"""
        req = {'req': 'left_goto', 'pos': position}
        return self._is_ack(self._send_dict(req))

    def right_goto(self, position:float):
        """move right side of dome (segment 3 and 4) to position"""
        req = {'req': 'right_goto', 'pos': position}
        return self._is_ack(self._send_dict(req))

    def hydrlock_lock(self):
        """Lock hydraulic segment lock. All Segments must be closed"""
        req = {'req': 'lock_lock'}
        return self._is_ack(self._send_dict(req))

    def hydrlock_unlock(self):
        """Unlock hydraulic lock."""
        req = {'req': 'lock_unlock'}
        return self._is_ack(self._send_dict(req))

    def hydrlock_disable(self):
        """Disable hydraulic lock until next reboot.
        If interlocked, segments cannot move until unlocked."""
        req = {'req': 'lock_disable'}
        return self._is_ack(self._send_dict(req))

    def hydrlock_enable(self):
        """Enable hydraulic lock until next reboot.
        If locked, segments cannot move until unlocked."""
        req = {'req': 'lock_enable'}
        return self._is_ack(self._send_dict(req))

    def hydrlock_stop(self):
        """Stop hydraulic lock"""
        req = {'req': 'lock_stop'}
        return self._is_ack(self._send_dict(req))

    def unlock_segs(self):
        """Unlock hydraulic lock and release segments"""
        req = {'req': 'unlock_segs'}
        return self._is_ack(self._send_dict(req))


