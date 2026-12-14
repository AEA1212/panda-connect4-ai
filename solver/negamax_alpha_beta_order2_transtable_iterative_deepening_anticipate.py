from solver.connect4_bitboard import Position
from solver.transposition_table import TranspositionTable

TRANS_TABLE = None


def reset_trans_table() -> None:
    global TRANS_TABLE
    if TRANS_TABLE is None:
        TRANS_TABLE = TranspositionTable()
    else:
        TRANS_TABLE.reset()


def negamax_alpha_beta_order2_transtable_iterative_deepening_anticipate(p: Position) -> int:
    # the table is not emptied here (64 MB takes ~35 ms): the caller decides with reset_trans_table()
    if TRANS_TABLE is None:
        reset_trans_table()

    # _search assumes we cannot win with this move: check it once here
    if p.can_win_next():
        return p.get_discs_left()

    # bounds of the score
    lo = - (p.get_discs_left() - p.get_num_moves() % 2)  # immediate lose
    hi = p.get_discs_left()  # immediate win

    # null window searches (Binary-Search combined with Alpha-Beta)
    while lo < hi:
        med = lo + (hi - lo) // 2
        # most scores are near 0, so move to lo / 2 or hi / 2
        if int(lo / 2) < med <= 0:
            med = int(lo / 2)
        elif 0 <= med < int(hi / 2):
            med = int(hi / 2)
        score = _search(p, med, med + 1)  # use a null window to know if the score is greater or smaller than med
        if score <= med:
            hi = score
        else:
            lo = score
    return lo


def _search(p: Position, alpha: int, beta: int) -> int:
    # we cannot win with this move (the caller only plays non losing moves, and the root is checked in solve)
    next_moves = p.possible_non_losing_moves()
    if next_moves == 0:
        return - (p.get_discs_left() - p.get_num_moves() % 2)  # immediate lose

    # draw: 2 discs left and none of them wins
    if p.get_num_moves() >= p.WIDTH * p.HEIGHT - 2:
        return 0

    # lower bound -> the opponent cannot win with their next disc, so the worst is losing to their disc after
    min_score = - (p.get_discs_left() - p.get_num_moves() % 2)
    if alpha < min_score:
        alpha = min_score  # shrink the window, no need to search below the min
        if alpha >= beta:
            return alpha  # window is empty -> prune

    # upper bound -> we cannot win immediately, so the best possible is winning with our next move
    max_score = p.get_discs_left() - 1

    # keep the tighter upper bound
    val = TRANS_TABLE.get(p.key())
    if val != 0:
        max_score = min(max_score, val + p.MIN_SCORE - 1)

    if beta > max_score:
        beta = max_score  # shrink the window, no need to search above the max
        if alpha >= beta:
            return beta  # window is empty -> prune

    # try only the non losing moves
    # begin form the columns in the middle of the board, as they have often better chance
    column_order = [p.WIDTH // 2 + (1 - 2 * (i % 2)) * (i + 1) // 2 for i in range(p.WIDTH)]
    # begin with high score moves (that leads to the highest number of winning possiblities)
    moves = [(i, p.move_score(next_moves & p.COLUMN[i])) for i in column_order if next_moves & p.COLUMN[i]]
    moves.sort(key=lambda m: m[1], reverse=True)
    for i,_ in moves:
        if next_moves & p.COLUMN[i]:
            p.play(i)
            score = - _search(p, -beta, -alpha)
            p.undo()
            if score >= beta:
                return score  # prune if we find a possible move better than what we were looking for
            if score > alpha:
                alpha = score  # reduce the [alpha;beta] window for next exploration

    # no move reached beta -> alpha is an upper bound of the position's score; store it (> 0, 0 = missing)
    TRANS_TABLE.put(p.key(), alpha - p.MIN_SCORE + 1)
    return alpha
