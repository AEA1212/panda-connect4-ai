from solver.connect4 import Position


def negamax_alpha_beta_order(p: Position, alpha: int = Position.MIN_SCORE, beta: int = Position.MAX_SCORE) -> int:
    # full board without returning from winning condition (draw)
    if p.get_num_moves() == p.WIDTH * p.HEIGHT:
        return 0  # draw

    # winning move
    for i in range(p.WIDTH):
        if not p.is_col_full(i) and p.is_winning_move(i):
            return p.get_stones_left()

    # upper bound -> we cannot win immediately, so the best possible is winning with our next move
    my_stones_left = (p.WIDTH * p.HEIGHT + 1 - p.get_num_moves()) // 2
    max_score = my_stones_left + 1
    if beta > max_score:
        beta = max_score  # shrink the window, no need to search above the max
        if alpha >= beta:
            return beta  # window is empty -> prune

    # try all possible moves
    # begin form the columns in the middle of the board, as they have often better chance
    column_order = [p.WIDTH // 2 + (1 - 2 * (i % 2)) * (i + 1) // 2 for i in range(p.WIDTH)]
    for i in column_order:
        if not p.is_col_full(i):
            p.play(i)
            score = - negamax_alpha_beta_order(p, -beta, -alpha)
            p.undo()
            if score >= beta:
                return score  # prune if we find a possible move better than what we were looking for
            if score > alpha:
                alpha = score  # reduce the [alpha;beta] window for next exploration

    return alpha
