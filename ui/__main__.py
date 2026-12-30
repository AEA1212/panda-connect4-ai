"""
    python3 -m ui --play [--difficulty 1|2|3] [--first human|ai]   play against the solver
    python3 -m ui --show [--difficulty 1|2|3] [--first human|ai]   robot vs human view (simulated demo of BoardView)
"""
import argparse


def main() -> None:

    parser = argparse.ArgumentParser(prog="python3 -m ui",
                                     description="Connect 4 window (play against the solver, or robot view)")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--play", action="store_true", help="play against the solver in the window (no robot)")
    mode.add_argument("--show", action="store_true",
                      help="robot vs human view; runs a simulated game through BoardView")
    parser.add_argument("-d", "--difficulty", type=int, choices=(1, 2, 3), default=3,
                        help="1 easy, 2 middle, 3 perfect (default 3)")
    parser.add_argument("--first", choices=("human", "ai"), default="human", help="who plays first (default human)")
    args = parser.parse_args()

    if args.play:
        from ui.play import run_play
        run_play(args.difficulty, human_first=args.first == "human")
    else:
        from ui.board_view import run_show_demo
        run_show_demo(args.difficulty, robot_first=args.first == "ai")


if __name__ == "__main__":  # not when the window process (spawn) imports this module
    main()
