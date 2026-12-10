"""Local TCP fixture for test_telemetry_ui; no hardware connection is made."""

import argparse
import json
import socket
import time
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("port_file", type=Path)
    args = parser.parse_args()
    packet = dict(
        type="telemetry", velocity_mps=0, motor_speed_rpm=0,
        displacement_mm=0, payload_mass_kg=0, wsensor_adc=123,
        camera_lamp_on=0, line_error_mm=12.5, controller_k2=70,
        controller_k3=0.2, line_detected=True, state="IDLE",
        line_vector=dict(valid=True, units="mm", x0=12.5, y0=-30,
                         x1=12.5, y1=60, index=1),
    )

    def encode():
        return (json.dumps(packet) + "\n").encode("ascii")

    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        listener.settimeout(120)
        args.port_file.write_text(str(listener.getsockname()[1]), encoding="ascii")
        with listener.accept()[0] as client:
            client.settimeout(0.02)
            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            buffered = b""
            next_packet = 0
            count = 0
            while True:
                try:
                    received = client.recv(4096)
                    if not received:
                        return
                    buffered += received
                except socket.timeout:
                    pass
                while b"\n" in buffered:
                    line, buffered = buffered.split(b"\n", 1)
                    command = json.loads(line)
                    name = command["cmd"]
                    old_frames = encode() * 40
                    if name == "RESET":
                        packet.update(state="IDLE", velocity_mps=0, line_error_mm=12.5)
                    elif name == "START":
                        packet.update(state="RUNNING", velocity_mps=0.5, line_error_mm=-8.75)
                    elif name == "TUNE":
                        packet.update(controller_k2=command["k2"], controller_k3=command["k3"])
                    elif name == "MANUAL":
                        packet.update(state="MANUAL", velocity_mps=command["velocity_mps"])
                    else:
                        raise AssertionError(f"Unexpected command: {command}")
                    # Coalesced frames followed by a malformed message exercise
                    # draining the backlog and finding the newest valid JSON.
                    client.sendall(old_frames + encode() + b'{invalid json}\n')
                    next_packet = time.monotonic() + 0.2
                if time.monotonic() >= next_packet:
                    message = encode()
                    count += 1
                    if count % 3 == 0:
                        # A complete line plus an incomplete line in one read.
                        cut = len(message) // 2
                        client.sendall(message + message[:cut])
                        time.sleep(0.03)
                        client.sendall(message[cut:])
                    else:
                        client.sendall(message)
                    next_packet = time.monotonic() + 0.2


if __name__ == "__main__":
    main()
