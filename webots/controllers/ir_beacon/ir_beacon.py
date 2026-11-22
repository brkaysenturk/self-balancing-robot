"""38 kHz dual-LED IR dock station beacon controller (Left/Right septum beams on Channel 1)."""

from controller import Robot


def main() -> None:
    robot = Robot()
    timestep = int(robot.getBasicTimeStep()) or 10
    emitter_center = robot.getDevice("ir_emitter")
    emitter_left = robot.getDevice("ir_emitter_left")
    emitter_right = robot.getDevice("ir_emitter_right")
    while robot.step(timestep) != -1:
        if emitter_center is not None:
            emitter_center.send(b"IR38KHZ_BURST")
        if emitter_left is not None:
            emitter_left.send(b"IR38_LEFT_12")
        if emitter_right is not None:
            emitter_right.send(b"IR38_RIGHT_28")


if __name__ == "__main__":
    main()
