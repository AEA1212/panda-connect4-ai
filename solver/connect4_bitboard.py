import matplotlib.pyplot as plt

WIDTH = 7
HEIGHT = 6


class Position:
    """Connect Four position as two bitboards (Pascal Pons, part 6).

    Each column uses HEIGHT + 1 bits (one extra bit on top, so a full column never overflows
    into the next one); bit col * (HEIGHT + 1) + row is the cell (col, row), row 0 = bottom:

        .  .  .  .  .  .  .
        5 12 19 26 33 40 47
        4 11 18 25 32 39 46
        3 10 17 24 31 38 45
        2  9 16 23 30 37 44
        1  8 15 22 29 36 43
        0  7 14 21 28 35 42

    current_position: discs of the player to move, mask: all discs.
    """
    WIDTH = 7
    HEIGHT = 6

    MAX_SCORE = (WIDTH * HEIGHT + 1) // 2 - 3  # (18 is the highest score, at least 4 disc needed to win)
    MIN_SCORE = - MAX_SCORE

    def __init__(self):
        self.current_position = 0  # current player disc places (represented as bitboard)
        self.mask = 0  # non-empty cells for both players

        self.TOP = [(1 << (HEIGHT - 1)) << c * (HEIGHT + 1) for c in range(WIDTH)]
        self.BOTTOM = [1 << c * (HEIGHT + 1) for c in range(WIDTH)]
        self.COLUMN = [((1 << HEIGHT) - 1) << c * (HEIGHT + 1) for c in range(WIDTH)]
        self.BOARD = sum(self.BOTTOM) * ((1 << HEIGHT) - 1)  # all playable cells (without top bit)

        self.num_moves = 0
        self.history = []  # (col, bit of the new disc) of each move, in play order
        self.num_played = 0  # total play() calls, not decreased by undo (for benchmarking)

    def key(self) -> int:
        return self.current_position + self.mask + sum(self.BOTTOM)

    def is_col_full(self, col: int) -> bool:
        return (self.mask & self.TOP[col]) != 0

    def get_num_moves(self) -> int:
        return self.num_moves

    def play(self, col: int) -> None:
        if not self.is_col_full(col):
            self.current_position ^= self.mask  # (XOR) switch players: the opponent's discs become the current ones
            new = (self.mask + self.BOTTOM[col]) & self.COLUMN[col]  # & COLUMN keeps only the new (without other cols)
            self.mask |= new  # (OR) add the new bit to the mask

            self.history.append((col, new))  # append only the mask of the new disc position
            self.num_moves += 1
            self.num_played += 1
        else:
            raise ValueError(f"Invalid move, col {col} is full.")

    def undo(self) -> None:
        if len(self.history) and self.get_num_moves() > 0:
            col, new = self.history.pop()
            self.num_moves -= 1

            self.mask ^= new  # (XOR: the new is 1&1 will be 0) remove the new
            self.current_position ^= self.mask  # switch players
        else:
            raise ValueError(f"Invalid undo, num_moves <= 0 or history is empty.")

    def is_winning_move(self, col: int) -> bool:
        new = (self.mask + self.BOTTOM[col]) & self.COLUMN[col]
        pos = self.current_position | new  # my discs + the new one

        # horizontal (fold the board horizontally twice, once the col i+1 to i, and then col i+2 to i)
        # if there is one in any place after folding twice -> 4 horizontal adjacent discs in original pos
        m = pos & (pos >> (HEIGHT + 1))
        if m & (m >> (2 * (HEIGHT + 1))):
            return True

        # vertical (fold vertically twice, row j+1 to j, then row j+2 to j)
        m = pos & (pos >> 1)
        if m & (m >> 2):
            return True

        # diagonal 1 (135) (fold the board and shift (i+1,j-1) to (i,j) and (i+2,j-2) to (i,j))
        m = pos & (pos >> HEIGHT)
        if m & (m >> (2 * HEIGHT)):
            return True

        # diagonal 2 (45) (fold the board and shift (i+1,j+1) to (i,j) and (i+2,j+2) to (i,j))
        m = pos & (pos >> (HEIGHT + 2))
        if m & (m >> (2 * (HEIGHT + 2))):
            return True

        return False

    def possible_cells(self) -> int:
        return (self.mask + sum(self.BOTTOM)) & self.BOARD  # the lowest free cell of each non-full column

    def compute_winning_position(self, position: int, mask: int) -> int:
        # vertical
        r = (position << 1) & (position << 2) & (position << 3)

        # horizontal (check right)
        p = (position << (HEIGHT + 1)) & (position << 2 * (HEIGHT + 1))  # 2 discs on one side
        r |= p & (position << 3 * (HEIGHT + 1))  # and a third on the same side
        r |= p & (position >> (HEIGHT + 1))  # or one on the other side
        # horizontal (check left)
        p = (position >> (HEIGHT + 1)) & (position >> 2 * (HEIGHT + 1))  # 2 discs on the other side
        r |= p & (position << (HEIGHT + 1))  # and a third on the same side
        r |= p & (position >> 3 * (HEIGHT + 1))  # or one on the other side

        # diagonal 1 (135) (check down-right)
        p = (position << HEIGHT) & (position << 2 * HEIGHT)  # 2 discs on one side (down-right)
        r |= p & (position << 3 * HEIGHT)  # and a third on the same side
        r |= p & (position >> HEIGHT)  # or one on the other side
        # horizontal (check up-left)
        p = (position >> HEIGHT) & (position >> 2 * HEIGHT)  # 2 discs on the other side (up-left)
        r |= p & (position << HEIGHT)  # and a third on the same side
        r |= p & (position >> 3 * HEIGHT)  # or one on the other side

        # diagonal 2 (45) (check up-right)
        p = (position << (HEIGHT + 2)) & (position << 2 * (HEIGHT + 2))  # 2 discs on one side (up-right)
        r |= p & (position << 3 * (HEIGHT + 2))  # and a third on the same side
        r |= p & (position >> (HEIGHT + 2))  # or one on the other side
        # horizontal (check down-left)
        p = (position >> (HEIGHT + 2)) & (position >> 2 * (HEIGHT + 2))  # 2 discs on the other side (down-left)
        r |= p & (position << (HEIGHT + 2))  # and a third on the same side
        r |= p & (position >> 3 * (HEIGHT + 2))  # or one on the other side

        return r & (self.BOARD ^ mask)  # only empty cells

    def winning_position(self) -> int:
        return self.compute_winning_position(self.current_position, self.mask)

    def opponent_winning_position(self) -> int:
        return self.compute_winning_position(self.current_position ^ self.mask, self.mask)

    def can_win_next(self) -> bool:
        return (self.winning_position() & self.possible_cells()) != 0

    def possible_non_losing_moves(self) -> int:
        possible_mask = self.possible_cells()
        opponent_win = self.opponent_winning_position()
        forced_moves = possible_mask & opponent_win  # the opponent would win there next: we must play it
        if forced_moves:
            if forced_moves & (forced_moves - 1):  # more than one bit: 2 ways to win -> not possible to anticipate
                return 0
            possible_mask = forced_moves  # the only move that does not lose
        return possible_mask & ~(opponent_win >> 1)  # never play just below an opponent winning cell

    def move_score(self, move: int) -> int:
        return self.compute_winning_position(self.current_position | move, self.mask).bit_count()

    def sequence_encode(self, seq: str) -> int:
        for i, ch in enumerate(seq):
            col = ord(ch) - ord("1")

            if col < 0 or col >= WIDTH:
                raise ValueError(f"Out of range (i = {i}), col {col} is invalid.")
            elif self.is_col_full(col):
                raise ValueError(f"col full (i = {i}),col {col} is already full.")
            elif self.is_winning_move(col):
                raise ValueError(f"Winning move (i = {i}), This move is the winning move -> no score.")

            self.play(col)
        return len(seq)

    def get_discs_left(self):
        return (WIDTH * HEIGHT + 1 - self.get_num_moves()) // 2

    def cell(self, col: int, row: int) -> int:
        bit = self.BOTTOM[col] << row  # bit of the cell
        if not self.mask & bit:  # not in mask -> no disc of either player
            return 0
        current = 1 + self.num_moves % 2  # player to move
        return current if self.current_position & bit else 3 - current  # current_position: discs of the player to move

    def __str__(self) -> str:
        symbols = {0: ".", 1: "X", 2: "O"}

        rows = []
        for y in reversed(range(HEIGHT)):
            row_y = [chr(ord("A") + y)]
            for x in range(WIDTH):
                cell_x_y = self.cell(x, y)
                row_y.append(symbols[cell_x_y])
            row_y_str = " ".join(row_y)
            rows.append(row_y_str)

        index_row = " ".join([" "] + [str(x + 1) for x in range(WIDTH)])
        rows.append(index_row)
        board_str = "\n".join(rows)
        return board_str

    def show(self) -> None:
        colors = {0: "white", 1: "red", 2: "gold"}
        plt.gca().set_facecolor("blue")
        for x in range(WIDTH):
            for y in range(HEIGHT):
                plt.scatter(x, y, s=1800, c=colors[self.cell(x, y)])
        for i, (x, bit) in enumerate(self.history):
            y = bit.bit_length() - 1 - x * (HEIGHT + 1)  # row of the disc
            plt.text(x, y, i + 1, ha="center", va="center")
        plt.xlim(-0.6, WIDTH - 0.4)
        plt.ylim(-0.6, HEIGHT - 0.4)
        plt.gca().set_aspect("equal")
        plt.xticks(range(WIDTH), [str(x + 1) for x in range(WIDTH)])
        plt.yticks(range(HEIGHT), [chr(ord("A") + y) for y in range(HEIGHT)])
        plt.tight_layout()
        plt.show()

# pos = Position()
# pos.sequence_encode("112211221122556655665566")
# pos.show()
