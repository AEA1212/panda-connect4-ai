from array import array

KEY_BITS = 56
KEY_LIMIT = 1 << KEY_BITS
VAL_MASK = 0xFF  # values on 8 bits
PARTIAL_KEY_MASK = 0xFFFFFFFF  # keep only the 32 lower bits of the key

# num_entries (8388593) * (5 := partial key(4) + value(1)) = 40 MB (instead of 64 MB).
# the size must be a prime (8388593 is the largest prime < 2^23), see put().
DEFAULT_SIZE = 8388593


class TranspositionTable:
    """Optimized transposition table (Pascal Pons, part 11).

    Chinese remainder theorem: size and 2^32 are coprime (size is an odd prime), so a key < size * 2^32
    is uniquely defined by (key % size, key % 2^32). key % size is the index of the entry, so storing
    only key % 2^32 (the 32 lower bits) is enough to recognise the key.
    The 7x6 key uses 49 bits < 55 bits (23 for the index + 32 stored).
    """

    def __init__(self, size: int = DEFAULT_SIZE):
        assert size > 0
        self._size = size
        # 2 separate arrays, so there is no padding between a 4 bytes key and a 1 byte value
        self._k = array("I", bytes(4 * size))  # I: unsigned int (4 bytes), truncated keys
        self._v = array("B", bytes(size))  # B: unsigned char (1 byte), values

    def __len__(self) -> int:
        return self._size

    def _index(self, key: int) -> int:
        return key % self._size

    def reset(self) -> None:
        self._k = array("I", bytes(4 * self._size))
        self._v = array("B", bytes(self._size))

    def put(self, key: int, val: int) -> None:
        assert 0 <= key < KEY_LIMIT
        assert 0 < val <= VAL_MASK
        # naive multi to one map using % operator -> overwrite the old entry that have the same % size
        i = key % self._size
        self._k[i] = key & PARTIAL_KEY_MASK  # same index + same 32 lower bits -> same key (CRT)
        self._v[i] = val

    def get(self, key: int) -> int:
        assert 0 <= key < KEY_LIMIT
        i = key % self._size
        # check whether not overwritten (by another key with the same index)
        if self._k[i] == key & PARTIAL_KEY_MASK:
            return self._v[i]
        return 0
