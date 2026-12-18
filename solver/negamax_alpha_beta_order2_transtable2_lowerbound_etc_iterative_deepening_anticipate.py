from operator import itemgetter

from solver.connect4_bitboard import Position
from solver.transposition_table2 import TranspositionTable

TRANS_TABLE = None
# lower bounds are stored as score + LOWER_OFFSET, so they come after the upper bounds (1 .. MAX - MIN + 1)
# and are never 0: MIN + LOWER_OFFSET = MAX - MIN + 2 (38) .. MAX + LOWER_OFFSET = 2 MAX - 2 MIN + 2 (74), fits 8 bits
LOWER_OFFSET = Position.MAX_SCORE - 2 * Position.MIN_SCORE + 2
UPPER_LIMIT = Position.MAX_SCORE - Position.MIN_SCORE + 1  # largest stored upper bound
# begin form the columns in the middle of the board, as they have often better chance (computed once, not at each node)
COLUMN_ORDER = [Position.WIDTH // 2 + (1 - 2 * (i % 2)) * (i + 1) // 2 for i in range(Position.WIDTH)]


def reset_trans_table() -> None:
    global TRANS_TABLE
    if TRANS_TABLE is None:
        TRANS_TABLE = TranspositionTable()
    else:
        TRANS_TABLE.reset()


def negamax_alpha_beta_order2_transtable2_lowerbound_etc_iterative_deepening_anticipate(p: Position) -> int:
    # the table is not emptied here (40 MB): the caller decides with reset_trans_table()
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
    num_moves = p.num_moves  # read once (attributes instead of getters: fewer calls at each node)
    discs_left = (p.WIDTH * p.HEIGHT + 1 - num_moves) // 2
    if next_moves == 0:
        return - (discs_left - num_moves % 2)  # immediate lose

    # draw: 2 discs left and none of them wins
    if num_moves >= p.WIDTH * p.HEIGHT - 2:
        return 0

    # lower bound -> the opponent cannot win with their next disc, so the worst is losing to their disc after
    min_score = - (discs_left - num_moves % 2)
    if alpha < min_score:
        alpha = min_score  # shrink the window, no need to search below the min
        if alpha >= beta:
            return alpha  # window is empty -> prune

    # upper bound -> we cannot win immediately, so the best possible is winning with our next move
    max_score = discs_left - 1

    # the table stores an upper bound (1 .. MAX - MIN + 1) or a lower bound (above, see LOWER_OFFSET)
    tt = TRANS_TABLE
    key = p.key()  # computed once, used for get and put
    val = tt.get(key)
    if val > UPPER_LIMIT:
        # lower bound -> shrink the window from below
        min_score = val - LOWER_OFFSET
        if alpha < min_score:
            alpha = min_score
            if alpha >= beta:
                return alpha  # window is empty -> prune
    elif val != 0:
        # keep the tighter upper bound
        max_score = min(max_score, val + p.MIN_SCORE - 1)

    if beta > max_score:
        beta = max_score  # shrink the window, no need to search above the max
        if alpha >= beta:
            return beta  # window is empty -> prune

    # try only the non losing moves
    column = p.COLUMN
    if next_moves & (next_moves - 1) == 0:
        moves = [i for i in COLUMN_ORDER if next_moves & column[i]]  # only one move: nothing to sort
    else:
        # begin with high score moves (that leads to the highest number of winning possiblities)
        # (move_score inlined: one call less per move)
        cur, mask, winning = p.current_position, p.mask, p.compute_winning_position
        moves = [(i, winning(cur | (next_moves & column[i]), mask).bit_count()) for i in COLUMN_ORDER if next_moves & column[i]]
        moves.sort(key=itemgetter(1), reverse=True)
        moves = [i for i, _ in moves]

    # enhanced transposition cutoff: a child already in the table may prove score >= beta without searching it
    # child key (after playing move m): the opponent becomes current (cur ^ mask), mask | m
    child_base = (p.current_position ^ p.mask) + p.BOTTOM_MASK
    mask = p.mask
    for i in moves:
        v = tt.get(child_base + (mask | (next_moves & column[i])))
        if 0 < v <= UPPER_LIMIT:  # upper bound of the child -> lower bound for us
            score = - (v + p.MIN_SCORE - 1)
            if score >= beta:
                tt.put(key, score + LOWER_OFFSET)  # store the lower bound (as after a searched cutoff)
                return score

    # play / undo inlined: next_moves already has the new disc cell, and undo only restores the 3 saved values
    # (no history, no full column check: the moves are always valid here)
    cur, mask = p.current_position, p.mask
    for i in moves:
        p.current_position = cur ^ mask  # switch players
        p.mask = mask | (next_moves & column[i])  # add the new disc
        p.num_moves = num_moves + 1
        p.num_played += 1
        score = - _search(p, -beta, -alpha)
        p.current_position, p.mask, p.num_moves = cur, mask, num_moves  # undo
        if score >= beta:
            # score is a lower bound of the position's score; store it after the upper bounds range
            tt.put(key, score + LOWER_OFFSET)
            return score  # prune if we find a possible move better than what we were looking for
        if score > alpha:
            alpha = score  # reduce the [alpha;beta] window for next exploration

    # no move reached beta -> alpha is an upper bound of the position's score; store it (> 0, 0 = missing)
    tt.put(key, alpha - p.MIN_SCORE + 1)
    return alpha
