"""38 kHz dual-LED IR dock station beacon controller (Left/Right septum beams on Channel 1)."""

from controller import Robot


def main() -> None:
    robot = Robot()
    timestep = int(robot.getBasicTimeStep()) or 10
    emitter_left = robot.getDevice("ir_emitter_left")
    emitter_right = robot.getDevice("ir_emitter_right")
    while robot.step(timestep) != -1:
        if emitter_left is not None:
            emitter_left.send(b"L")
        if emitter_right is not None:
            emitter_right.send(b"R")


if __name__ == "__main__":
    main()
