import argparse
import math
import time

from NatNetClient import NatNetClient

try:
    import msvcrt
except ImportError:
    msvcrt = None


TELLO_RIGID_BODY_ID = 1

# Zadnja dejansko veljavna OptiTrack meritev.
last_valid_position = None
last_valid_rotation = None
last_valid_yaw_deg = None
last_valid_pose_time = None

# Trenutno stanje sledenja. Ob zakritju markerjev postane False,
# zadnja veljavna poza pa ostane shranjena.
tracking_valid = False
last_packet_time = None

# Referenca za kasnejši ročno napisan regulator.
desired_position = None


def quaternion_to_yaw_y_up(rotation):
    """Quaternion (qx, qy, qz, qw) pretvori v yaw okoli Motive Y-osi."""
    qx, qy, qz, qw = rotation

    numerator = 2.0 * (qw * qy + qx * qz)
    denominator = 1.0 - 2.0 * (qy * qy + qz * qz)

    return math.degrees(math.atan2(numerator, denominator))


def receive_rigid_body_frame(
    rigid_body_id,
    position,
    rotation,
    is_tracking_valid,
):
    """
    Callback iz NatNetClient.py.

    Pomembno:
    - ob Tracking Valid=True shrani novo pozo;
    - ob Tracking Valid=False ne prepiše zadnje veljavne poze.
    """
    global last_valid_position
    global last_valid_rotation
    global last_valid_yaw_deg
    global last_valid_pose_time
    global tracking_valid
    global last_packet_time

    if rigid_body_id != TELLO_RIGID_BODY_ID:
        return

    now = time.perf_counter()
    last_packet_time = now
    tracking_valid = bool(is_tracking_valid)

    if not tracking_valid:
        return

    last_valid_position = tuple(position)
    last_valid_rotation = tuple(rotation)
    last_valid_yaw_deg = quaternion_to_yaw_y_up(last_valid_rotation)
    last_valid_pose_time = now


def set_reference():
    """Trenutno svežo veljavno pozo shrani kot želeno pozicijo."""
    global desired_position

    if (
        not tracking_valid
        or last_valid_position is None
        or last_valid_pose_time is None
    ):
        print("Reference ni mogoče nastaviti: TELLO_RB ni veljavno zaznan.")
        return

    pose_age = time.perf_counter() - last_valid_pose_time

    if pose_age > 0.10:
        print("Reference ni mogoče nastaviti: poza je prestara.")
        return

    desired_position = tuple(last_valid_position)
    print(f"Referenca nastavljena: {desired_position}")


def clear_reference():
    global desired_position

    desired_position = None
    print("Referenca počiščena.")


def poll_keyboard():
    if msvcrt is None or not msvcrt.kbhit():
        return None

    return msvcrt.getwch().lower()


def print_pose():
    now = time.perf_counter()

    if last_packet_time is None:
        packet_age = math.inf
    else:
        packet_age = now - last_packet_time

    if last_valid_pose_time is None:
        pose_age = math.inf
    else:
        pose_age = now - last_valid_pose_time

    if tracking_valid and last_valid_position is not None:
        x, y, z = last_valid_position

        text = (
            f"TRACKED | x={x:+.3f} y={y:+.3f} z={z:+.3f} m "
            f"yaw={last_valid_yaw_deg:+7.2f} deg "
            f"pose_age={pose_age * 1000.0:5.1f} ms"
        )

        if desired_position is not None:
            x_ref, y_ref, z_ref = desired_position

            error_x = x_ref - x
            error_y = y_ref - y
            error_z = z_ref - z

            text += (
                f" | e=({error_x:+.3f}, "
                f"{error_y:+.3f}, "
                f"{error_z:+.3f}) m"
            )
        else:
            text += " | referenca ni nastavljena"

        print(text)
        return

    if last_valid_position is None:
        print(
            "WAITING | čakam na prvo veljavno TELLO_RB pozo "
            f"| packet_age={packet_age:.3f} s"
        )
        return

    x, y, z = last_valid_position

    print(
        f"LOST    | zadnja veljavna poza: "
        f"x={x:+.3f} y={y:+.3f} z={z:+.3f} m "
        f"| valid_pose_age={pose_age:.3f} s "
        f"| packet_age={packet_age:.3f} s"
    )


def parse_args():
    parser = argparse.ArgumentParser(
        description="Minimalni OptiTrack TELLO_RB pose test"
    )
    parser.add_argument("--server-ip", default="127.0.0.1")
    parser.add_argument("--client-ip", default="127.0.0.1")
    parser.add_argument(
        "--unicast",
        action="store_true",
        help="Uporabi unicast namesto multicast.",
    )
    parser.add_argument("--print-hz", type=float, default=10.0)
    return parser.parse_args()


def main():
    args = parse_args()

    client = NatNetClient()

    client.set_server_address(args.server_ip)
    client.set_client_address(args.client_ip)
    client.set_use_multicast(not args.unicast)

    # Po možnosti izklopi dolg izpis celotnega MoCap frame-a.
    set_print_level = getattr(client, "set_print_level", None)
    if callable(set_print_level):
        set_print_level(0)

    client.rigid_body_listener = receive_rigid_body_frame

    print("Zaganjam TELLO_RB pose test.")
    print("Ta skripta ne povezuje in ne krmili Tella.")
    print("Tipke: r = nastavi referenco, c = počisti referenco, q = konec")

    if client.run() is False:
        print("NatNet klienta ni bilo mogoče zagnati.")
        return

    period = 1.0 / args.print_hz

    try:
        while True:
            key = poll_keyboard()

            if key == "q":
                break
            if key == "r":
                set_reference()
            if key == "c":
                clear_reference()

            print_pose()
            time.sleep(period)

    except KeyboardInterrupt:
        pass
    finally:
        shutdown = getattr(client, "shutdown", None)

        if callable(shutdown):
            shutdown()

    print("Pose test ustavljen.")


if __name__ == "__main__":
    main()
