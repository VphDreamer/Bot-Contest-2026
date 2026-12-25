import argparse
import socket
import struct
import threading
import time
from time import sleep
heart = 0
parser = argparse.ArgumentParser()
parser.add_argument("--ip", required=True)
parser.add_argument("--token", required=True)
args = parser.parse_args()
token = args.token.encode("ascii")
if len(token) != 5:
    raise ValueError("Use the five-character token from the bot screen")
bot_address = (socket.gethostbyname(args.ip), 24642)
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
heartbeat_stop = threading.Event()
heartbeat_failed = threading.Event()
heartbeat_thread = None
registration_attempted = False
registered = False
continuous_channels = set()


def request(frame, *, cleanup=False):
    if heartbeat_failed.is_set() and not cleanup:
        raise RuntimeError("Heartbeat sender failed; stop the session")
    sock.sendto(frame, bot_address)
    deadline = time.monotonic() + 0.5
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("No matching reply; command outcome is uncertain")
        sock.settimeout(remaining)
        reply, sender = sock.recvfrom(2048)
        if sender != bot_address or len(reply) < 10:
            continue
        protocol_reply = reply[:-8]
        if len(protocol_reply) < 2 or protocol_reply[0] != frame[0]:
            continue
        if protocol_reply[1] != 0:
            raise RuntimeError(f"Command 0x{frame[0]:02x}: status 0x{protocol_reply[1]:02x}")
        return protocol_reply



def heartbeat_loop():
    global heart
    while not heartbeat_stop.is_set():
        try:
            sock.sendto(b"\x43", bot_address)
            # print("Heartbeat" + str(heart))
            # heart = heart + 1
        except OSError:
            heartbeat_failed.set()
            print("Heartbeat sender failed; stop the session")
            return
        heartbeat_stop.wait(0.015)


def set_servo_type(mask, servo_type):
    if not 1 <= mask <= 0x3F or servo_type not in (0, 1, 2):
        raise ValueError("Invalid servo mask/type")
    request(bytes([0x22, mask, servo_type]))
    for channel in range(6):
        if mask & (1 << channel):
            if servo_type == 2:
                continuous_channels.add(channel)
            else:
                continuous_channels.discard(channel)


def set_servo_angle(mask, angle, maximum=270):
    if not 1 <= mask <= 0x3F or not 0 <= angle <= maximum:
        raise ValueError("Invalid positional servo mask/angle")
    request(bytes([0x24, mask]) + struct.pack(">h", angle))


try:
    registration_attempted = True
    request(b"\x41" + token)
    registered = True
    heartbeat_thread = threading.Thread(target=heartbeat_loop, daemon=True)
    heartbeat_thread.start()
    ################ Continuous servo test ################
    mask2 = (1 << 2)
    mask3 = (1 << 3)
    set_servo_type(mask2, 2) # Configure as continuous rotation
    set_servo_type(mask3, 2)
    request(bytes([0x23, mask2, 50]))    # positive speed
    request(bytes([0x23, mask3, 0xCE]))    # negative speed
    # time.sleep(30)
    end = time.monotonic() + 4
    while time.monotonic() < end:
        request(bytes([0x23, mask2, 50]))
        request(bytes([0x23, mask3, 0xCE]))
        time.sleep(0.1)

    # Turn
    print("Turning")
    request(bytes([0x23, mask2, 50]))
    request(bytes([0x23, mask3, 50]))
    time.sleep(1)

    # Walk again
    end = time.monotonic() + 1
    while time.monotonic() < end:
        request(bytes([0x23, mask2, 50]))
        request(bytes([0x23, mask3, 0xCE]))
        time.sleep(0.1)

    print("Turning")
    request(bytes([0x23, mask2, 50]))
    request(bytes([0x23, mask3, 50]))
    time.sleep(1)
    end = time.monotonic() + 4
    while time.monotonic() < end:
        request(bytes([0x23, mask2, 50]))
        request(bytes([0x23, mask3, 0xCE]))
        time.sleep(0.1)
    print("stoping")
    request(bytes([0x23, mask2, 0]))     # Stop
    request(bytes([0x23, mask3, 0]))     # Stop
    time.sleep(0.2)
    ################# Two positional servos test ################
    # servo_mask = (1 << 0) | (1 << 1)  # Channels 0 and 1
    # set_servo_type(servo_mask, 1)
    # set_servo_angle(servo_mask, 180)
    ############################################################
    time.sleep(0.2)
    if heartbeat_failed.is_set():
        raise RuntimeError("Heartbeat sender failed")
finally:
    if registered:
        stop_frames = [bytes([0x23, 1 << channel, 0]) for channel in sorted(continuous_channels)]
        stop_frames.extend((b"\x28", b"\x42"))
        for frame in stop_frames:
            try:
                request(frame, cleanup=True)
            except (OSError, RuntimeError) as error:
                print(f"Cleanup not confirmed for 0x{frame[0]:02x}: {error}")
    elif registration_attempted:
        try:
            request(b"\x42", cleanup=True)
        except (OSError, RuntimeError) as error:
            print(f"Unregister not confirmed after registration timeout: {error}")
    heartbeat_stop.set()
    try:
        if heartbeat_thread is not None:
            heartbeat_thread.join(timeout=1)
    finally:
        sock.close()