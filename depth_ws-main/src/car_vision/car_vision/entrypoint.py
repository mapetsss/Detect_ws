"""Lightweight console entry point that handles shutdown during native imports."""


def main() -> None:
    try:
        from car_vision.car_vision_node import main as run_node

        run_node()
    except KeyboardInterrupt:
        pass
