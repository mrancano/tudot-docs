import bp_dome
import atexit
import time

def save_exit(dome:bp_dome.Dome):
    if dome.stop_all():
        print("Stopped all drives...")
    if dome.close():
        print("Close dome...")
    return

dome=bp_dome.AdvancedDome("10.11.20.205")
dome.get_status()

atexit.register(save_exit, dome)

print("Sync to PWI4 connected mount...")
dome.pwi4_sync_enable()

time.sleep(0.5)

print("""

USE CTRL+C to stop programm and close the dome!

DOME METHODS:

Stop all drives:   dome.stop_all()
Open dome:         dome.open()
Close dome:        dome.close()
Open Shutter:      dome.shutter_open()
Close Shutter:     dome.shutter_close()
Stop Shutter:      dome.shutter_stop()
Open Flap:         dome.flap_open()
Close Flap:        dome.flap_close()
Stop Flap:         dome.flap_stop()
Azimuth Goto:      dome.azi_goto(position)
Sync to PWI4:      dome.pwi4_sync_enable()
Stop PWI4 Sync:    dome.pwi4_sync_disable()
Close and park:    dome.park(position)        default=0.0
""")
