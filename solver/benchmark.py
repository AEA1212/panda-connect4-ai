import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # else `solver` is solver.py when run as a file

from solver import position_array, position_bitboard
from solver.python_solvers.nm import nm
from solver.python_solvers.nm_ab import nm_ab
from solver.python_solvers.nm_ab_ord import nm_ab_ord
from solver.python_solvers.nm_ab_ord_tt import nm_ab_ord_tt, reset_trans_table
from solver.python_solvers import nm_ab_ord_tt_id as id_solver
from solver.python_solvers.nm_ab_ord_tt_id import nm_ab_ord_tt_id
from solver.python_solvers import nm_ab_ord_tt_id_ant as anticipate_solver
from solver.python_solvers.nm_ab_ord_tt_id_ant import nm_ab_ord_tt_id_ant
from solver.python_solvers import nm_ab_ord2_tt_id_ant as bo_solver
from solver.python_solvers.nm_ab_ord2_tt_id_ant import nm_ab_ord2_tt_id_ant
from solver.python_solvers import nm_ab_ord2_tt2_id_ant as tt2_solver
from solver.python_solvers.nm_ab_ord2_tt2_id_ant import nm_ab_ord2_tt2_id_ant
from solver.python_solvers import nm_ab_ord2_tt2_lb_id_ant as lb_solver
from solver.python_solvers.nm_ab_ord2_tt2_lb_id_ant import nm_ab_ord2_tt2_lb_id_ant
from solver.python_solvers import nm_ab_ord2_tt2_lb_etc_id_ant as etc_solver
from solver.python_solvers.nm_ab_ord2_tt2_lb_etc_id_ant import nm_ab_ord2_tt2_lb_etc_id_ant
from solver import solver as best_solver  # compiled (C) search + shared table
from solver.solver import search  # the search only (not the opening book)

HERE = Path(__file__).parent
DATASET = HERE / "dataset"
RESULTS = HERE / "results"

# Pons test, L = moves played: 3 end, 2 middle, 1 beginning; R = difficulty
Test_L3_R1 = DATASET / "Test_L3_R1"  # end-easy
Test_L2_R1 = DATASET / "Test_L2_R1"  # middle-easy
Test_L2_R2 = DATASET / "Test_L2_R2"  # middle-medium
Test_L1_R1 = DATASET / "Test_L1_R1"  # begin-easy
Test_L1_R2 = DATASET / "Test_L1_R2"  # begin-medium
Test_L1_R3 = DATASET / "Test_L1_R3"  # begin-hard
Test_All = [Test_L3_R1, Test_L2_R1, Test_L2_R2, Test_L1_R1, Test_L1_R2, Test_L1_R3]

Benchmark_Files = Test_All
Benchmark_Methods = [search]
Bitboard_Only = {nm_ab_ord_tt, nm_ab_ord_tt_id,
                 nm_ab_ord_tt_id_ant,
                 nm_ab_ord2_tt_id_ant,
                 nm_ab_ord2_tt2_id_ant,
                 nm_ab_ord2_tt2_lb_id_ant,
                 nm_ab_ord2_tt2_lb_etc_id_ant,
                 search}  # need Position.key(), so skipped for array impl
Method_Reset = {nm_ab_ord_tt: reset_trans_table,
                nm_ab_ord_tt_id: id_solver.reset_trans_table,
                nm_ab_ord_tt_id_ant: anticipate_solver.reset_trans_table,
                nm_ab_ord2_tt_id_ant: bo_solver.reset_trans_table,
                nm_ab_ord2_tt2_id_ant: tt2_solver.reset_trans_table,
                nm_ab_ord2_tt2_lb_id_ant: lb_solver.reset_trans_table,
                nm_ab_ord2_tt2_lb_etc_id_ant: etc_solver.reset_trans_table,
                search: best_solver.reset}  # run before each position, not timed (as Pons)
Benchmark_Impls = {"array": position_array.Position, "bitboard": position_bitboard.Position}  # Position classes to compare
Max_Positions = None  # None for all
Timeout = None  # seconds per position, None for no limit


def _on_timeout(signum, frame):
    raise TimeoutError


signal.signal(signal.SIGALRM, _on_timeout)


def solve(method, pos, timeout: int | None) -> int | None:
    signal.alarm(timeout or 0)  # 0 = no alarm
    try:
        return method(pos)
    except TimeoutError:
        return None
    finally:
        signal.alarm(0)


def load(file: Path, limit: int | None = None) -> list[tuple[str, int]]:
    file_lines = file.read_text().splitlines()
    if limit is None:
        limit = len(file_lines)

    positions = []
    for line in file_lines[:limit]:
        seq, score = line.split()
        positions.append((seq, int(score)))
    return positions


# one csv and a summary file for each implementation and method
def main(timeout: int | None = Timeout) -> None:
    RESULTS.mkdir(exist_ok=True)
    for impl, Position in Benchmark_Impls.items():
        for method in Benchmark_Methods:
            if method in Bitboard_Only and not hasattr(Position, "key"):
                continue
            log_time = time.strftime('%Y%m%d_%H%M%S')
            result_out_path = RESULTS / f"benchmark_{impl}_{method.__name__}_{log_time}.csv"
            summary_out_path = RESULTS / f"benchmark_summary_{impl}_{method.__name__}_{log_time}.txt"

            with open(result_out_path, "w") as result_out, open(summary_out_path, "w") as summary_out:
                result_out.write("impl,method,file,position,expected,score,correct,time_s,visited,kpos_s\n")

                for file in Benchmark_Files:
                    positions = load(file, Max_Positions)
                    n_correct, n_timeout, total_time, total_visited = 0, 0, 0.0, 0
                    for seq, expected in positions:
                        pos = Position()
                        pos.sequence_encode(seq)

                        if method in Method_Reset:
                            Method_Reset[method]()  # empty the transposition table, outside the timing

                        played_before = pos.num_played
                        start = time.perf_counter()
                        score = solve(method, pos, timeout)
                        elapsed = time.perf_counter() - start
                        visited = pos.num_played - played_before + 1  # +1 for the root position
                        kpos_s = visited / elapsed / 1e3 if elapsed > 0 else float("nan")

                        if score is None:
                            n_timeout += 1
                            result_out.write(
                                f"{impl},{method.__name__},{file.name},{seq},{expected},timeout,False,{elapsed:.9f},{visited},{kpos_s:.1f}\n")
                            continue

                        correct = (score == expected)
                        n_correct += correct
                        total_time += elapsed
                        total_visited += visited
                        result_out.write(
                            f"{impl},{method.__name__},{file.name},{seq},{expected},{score},{correct},{elapsed:.9f},{visited},{kpos_s:.1f}\n")

                    n = len(positions)
                    n_solved = n - n_timeout
                    mean_time = total_time / n_solved if n_solved else float("nan")
                    mean_visited = total_visited / n_solved if n_solved else float("nan")
                    kpos_s = total_visited / total_time / 1e3 if total_time > 0 else float("nan")
                    summary = (f"{impl} {method.__name__} {file.name}: {n_correct}/{n} correct, "
                               f"{n_timeout} timeout (>{timeout}s), mean time {mean_time:.9f}, mean visited {mean_visited:.1f}, {kpos_s:.1f} K pos/s (solved only)")
                    print(summary)
                    summary_out.write(f"# {summary}\n")

            print(f"results written to {result_out_path}, and summary to {summary_out_path}")


if __name__ == "__main__":
    main()
