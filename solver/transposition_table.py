from array import array

KEY_BITS = 56
KEY_LIMIT = 1 << KEY_BITS
VAL_MASK = 0xFF # zero the 8 bytes

# num_interies (8388593) * (8 := key(7) + value(1)) = 64 MB.
DEFAULT_SIZE = 8388593

class TranspositionTable:
    def __init__(self, size: int = DEFAULT_SIZE):
        assert size > 0
        self._size = size
        self._t = array("Q", bytes(8 * size)) # Q: unsigned ll (8 bytes)

    def __len__(self) -> int:
        return self._size

    def _index(self, key: int) -> int:
        return key % self._size

    def reset(self) -> None:
        self._t = array("Q", bytes(8 * self._size))

    def put(self, key: int, val: int) -> None:
        assert 0 <= key < KEY_LIMIT
        assert 0 < val <= VAL_MASK
        # naive multi to one map using % operator -> overwrite the old entry that have the same % size
        self._t[key % self._size] = (key << 8) | val

    def get(self, key: int) -> int:
        assert 0 <= key < KEY_LIMIT
        entry = self._t[key % self._size]
        # check whether not overwritten
        if entry >> 8 == key:
            return entry & VAL_MASK
        return 0
