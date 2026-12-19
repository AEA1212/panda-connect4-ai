/* Compiled search of connect4_solver.py: the same algorithm as python_solvers/nm_ab_ord2_tt2_lb_etc_id_ant.py, line by line
 * (same move order -> same visited positions), loaded with ctypes (no package to install).
 *
 * build: make -C solver
 *
 * The transposition table is a global: it is shared between all the searches (only c4_reset empties it).
 */
#include <stdint.h>
#include <string.h>

#define WIDTH 7
#define HEIGHT 6
#define H1 (HEIGHT + 1)  /* bits per column (one extra bit on top) */
#define MAX_SCORE ((WIDTH * HEIGHT + 1) / 2 - 3)
#define MIN_SCORE (-MAX_SCORE)

/* transposition table: 32-bit partial keys + prime size (Chinese remainder theorem), 8-bit values */
#define TT_SIZE 8388593u  /* largest prime < 2^23 -> 8388593 * 5 bytes = 40 MB */
/* upper bounds are stored as 1 .. MAX - MIN + 1, lower bounds as score + LOWER_OFFSET (after them), 0 = missing */
#define UPPER_LIMIT (MAX_SCORE - MIN_SCORE + 1)
#define LOWER_OFFSET (MAX_SCORE - 2 * MIN_SCORE + 2)

static uint32_t tt_keys[TT_SIZE];
static uint8_t tt_vals[TT_SIZE];

static uint64_t BOTTOM_MASK;  /* bottom cell of every column */
static uint64_t BOARD_MASK;   /* all playable cells (without the top bits) */
static uint64_t COLUMN_MASK[WIDTH];
static int COLUMN_ORDER[WIDTH];  /* center columns first */
static uint64_t nodes;  /* played moves (visited positions - 1) of the last c4_solve */

__attribute__((constructor)) static void init(void) {
    BOTTOM_MASK = 0;
    for (int c = 0; c < WIDTH; c++) {
        BOTTOM_MASK |= 1ULL << (c * H1);
        COLUMN_MASK[c] = ((1ULL << HEIGHT) - 1) << (c * H1);
        COLUMN_ORDER[c] = WIDTH / 2 + (1 - 2 * (c % 2)) * (c + 1) / 2;
    }
    BOARD_MASK = BOTTOM_MASK * ((1ULL << HEIGHT) - 1);
}

static inline unsigned tt_get(uint64_t key) {
    uint32_t i = (uint32_t)(key % TT_SIZE);
    return tt_keys[i] == (uint32_t)key ? tt_vals[i] : 0;  /* same index + same 32 lower bits -> same key */
}

static inline void tt_put(uint64_t key, unsigned val) {
    uint32_t i = (uint32_t)(key % TT_SIZE);
    tt_keys[i] = (uint32_t)key;
    tt_vals[i] = (uint8_t)val;
}

/* empty cells that would complete an alignment of 4 for position (bits shifted past 64 are off the board anyway) */
static inline uint64_t winning_cells(uint64_t p, uint64_t mask) {
    uint64_t r = (p << 1) & (p << 2) & (p << 3);  /* vertical */
    uint64_t a, b;
    /* horizontal, diagonal 1 (135), diagonal 2 (45): 3 on one side, or 2 on one side and 1 on the other */
    a = p << H1; b = p >> H1;
    r |= a & (p << 2 * H1) & ((p << 3 * H1) | b);
    r |= b & (p >> 2 * H1) & (a | (p >> 3 * H1));
    a = p << HEIGHT; b = p >> HEIGHT;
    r |= a & (p << 2 * HEIGHT) & ((p << 3 * HEIGHT) | b);
    r |= b & (p >> 2 * HEIGHT) & (a | (p >> 3 * HEIGHT));
    a = p << (HEIGHT + 2); b = p >> (HEIGHT + 2);
    r |= a & (p << 2 * (HEIGHT + 2)) & ((p << 3 * (HEIGHT + 2)) | b);
    r |= b & (p >> 2 * (HEIGHT + 2)) & (a | (p >> 3 * (HEIGHT + 2)));
    return r & (BOARD_MASK ^ mask);  /* only empty cells */
}

static inline uint64_t possible(uint64_t mask) {
    return (mask + BOTTOM_MASK) & BOARD_MASK;  /* the lowest free cell of each non-full column */
}

static inline uint64_t non_losing_moves(uint64_t cur, uint64_t mask) {
    uint64_t possible_mask = possible(mask);
    uint64_t opponent_win = winning_cells(cur ^ mask, mask);
    uint64_t forced = possible_mask & opponent_win;  /* the opponent would win there next: we must play it */
    if (forced) {
        if (forced & (forced - 1)) return 0;  /* 2 ways to win -> cannot be stopped */
        possible_mask = forced;
    }
    return possible_mask & ~(opponent_win >> 1);  /* never play just below an opponent winning cell */
}

static int search(uint64_t cur, uint64_t mask, int num_moves, int alpha, int beta) {
    /* we cannot win with this move (the caller only plays non losing moves, and the root is checked in solve) */
    uint64_t next = non_losing_moves(cur, mask);
    int discs_left = (WIDTH * HEIGHT + 1 - num_moves) / 2;
    if (next == 0) return -(discs_left - num_moves % 2);  /* immediate lose */
    if (num_moves >= WIDTH * HEIGHT - 2) return 0;  /* draw */

    int min = -(discs_left - num_moves % 2);  /* worst: losing to the opponent's disc after next */
    if (alpha < min) {
        alpha = min;
        if (alpha >= beta) return alpha;
    }
    int max = discs_left - 1;  /* best: winning with our next move */

    uint64_t key = cur + mask + BOTTOM_MASK;
    int val = (int)tt_get(key);
    if (val > UPPER_LIMIT) {  /* lower bound */
        min = val - LOWER_OFFSET;
        if (alpha < min) {
            alpha = min;
            if (alpha >= beta) return alpha;
        }
    } else if (val != 0) {  /* upper bound */
        int m = val + MIN_SCORE - 1;
        if (m < max) max = m;
    }
    if (beta > max) {
        beta = max;
        if (alpha >= beta) return beta;
    }

    /* moves: center first, then sorted by move score (stable, so equal scores keep the center first order) */
    int cols[WIDTH], scores[WIDTH], n = 0;
    int single = (next & (next - 1)) == 0;
    for (int k = 0; k < WIDTH; k++) {
        int c = COLUMN_ORDER[k];
        uint64_t move = next & COLUMN_MASK[c];
        if (!move) continue;
        int s = single ? 0 : __builtin_popcountll(winning_cells(cur | move, mask));
        int j = n++;
        while (j > 0 && scores[j - 1] < s) {  /* insertion sort, descending */
            cols[j] = cols[j - 1]; scores[j] = scores[j - 1]; j--;
        }
        cols[j] = c; scores[j] = s;
    }

    /* enhanced transposition cutoff: a child upper bound in the table may already prove score >= beta */
    uint64_t child_base = (cur ^ mask) + BOTTOM_MASK;
    for (int k = 0; k < n; k++) {
        int v = (int)tt_get(child_base + (mask | (next & COLUMN_MASK[cols[k]])));
        if (v > 0 && v <= UPPER_LIMIT) {
            int score = -(v + MIN_SCORE - 1);
            if (score >= beta) {
                tt_put(key, score + LOWER_OFFSET);
                return score;
            }
        }
    }

    for (int k = 0; k < n; k++) {
        nodes++;
        int score = -search(cur ^ mask, mask | (next & COLUMN_MASK[cols[k]]), num_moves + 1, -beta, -alpha);
        if (score >= beta) {
            tt_put(key, score + LOWER_OFFSET);  /* lower bound */
            return score;
        }
        if (score > alpha) alpha = score;
    }
    tt_put(key, alpha - MIN_SCORE + 1);  /* upper bound */
    return alpha;
}

/* score of the position (cur: discs of the player to move, mask: all discs); *played = moves played by the search */
int c4_solve(uint64_t cur, uint64_t mask, int num_moves, uint64_t *played) {
    nodes = 0;
    int discs_left = (WIDTH * HEIGHT + 1 - num_moves) / 2;
    if (winning_cells(cur, mask) & possible(mask)) {  /* search assumes we cannot win with this move */
        *played = 0;
        return discs_left;
    }
    int lo = -(discs_left - num_moves % 2), hi = discs_left;
    while (lo < hi) {  /* null window searches */
        int med = lo + (hi - lo) / 2;
        if (lo / 2 < med && med <= 0) med = lo / 2;  /* most scores are near 0 */
        else if (0 <= med && med < hi / 2) med = hi / 2;
        int score = search(cur, mask, num_moves, med, med + 1);
        if (score <= med) hi = score;
        else lo = score;
    }
    *played = nodes;
    return lo;
}

void c4_reset(void) {
    memset(tt_keys, 0, sizeof tt_keys);
    memset(tt_vals, 0, sizeof tt_vals);
}
