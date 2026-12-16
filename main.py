"""32 Road Networks: multi-source Dijkstra over up to 32 directed maps.

Tuned for CPU time, since the fastest correct entry wins:

* Parsing: the input is plain integers separated by single spaces and
  newlines, so translating both separators to commas turns it into a
  JSON array, which the standard library's C scanner (_json, the same
  scanner the json module uses, without importing and compiling the
  json package itself) reads in one pass.  That is roughly a third
  faster than splitting and converting token by token.
* Packed integers: node ids fit in 13 bits (N <= 5000 < 8192), so a
  road is one int, (weight << 13) | target, and a heap entry is one
  int, (distance << 13) | node.  Relaxing a road is then a single
  addition, heap_entry + road - node, and the best-known packed
  distance per node compares directly against it.  No tuples are
  built or compared anywhere in the hot loop.
* Dense maps (more roads than node pairs, so parallel roads abound)
  first collapse to the cheapest road per ordered pair through a
  matrix; a 20-node map with 20,000 roads drops to at most 400.
* Small-weight maps (every road at most 100, checked on a sample
  first so large-weight maps never pay for the full scan) use Dial's
  bucket queue instead of a heap: buckets in a power-of-two ring,
  indexed by masking, which beats heap pushes when distances are
  dense.  Everything else uses the C heap from _heapq.
* A map with no roads, or with every node a hub, is answered without
  building anything, and Dijkstra stops as soon as every node has
  settled instead of draining stale heap entries.
"""

import os
from _heapq import heapify, heappop, heappush
from _json import make_scanner

_NODE_BITS = 13
_NODE_MASK = (1 << _NODE_BITS) - 1
_INF_PACKED = 1 << 62
_DIAL_MAX_WEIGHT = 100


class _ScannerContext:
    """The attributes _json.make_scanner reads, with plain defaults."""

    object_hook = None
    object_pairs_hook = None
    parse_int = int
    parse_float = float
    parse_constant = int
    strict = True
    memo = {}


def parse_numbers(payload):
    """Read every integer in the input with the C JSON scanner."""
    if payload.endswith(b"\n"):
        payload = payload[:-1]
    table = bytes.maketrans(b" \n", b",,")
    text = (b"[" + payload.translate(table) + b"]").decode()
    scan = make_scanner(_ScannerContext())
    return scan(text, 0)[0]


def solve_map(n, m, hubs, us, vs, ws):
    """Return (reachable count, distance sum) for one map."""
    if m == 0:
        return len(hubs), 0
    if len(hubs) == n:
        return n, 0

    adjacency = [[] for _ in range(n)]
    if m > n * n:
        # Dense: keep only the cheapest road per ordered pair.
        unreachable = 1 << 30
        matrix = [[unreachable] * n for _ in range(n)]
        for u, v, w in zip(us, vs, ws):
            row = matrix[u]
            if w < row[v]:
                row[v] = w
        for u, row in enumerate(matrix):
            adjacency[u] = [
                (w << _NODE_BITS) | v
                for v, w in enumerate(row)
                if w < unreachable
            ]
    else:
        for u, v, w in zip(us, vs, ws):
            adjacency[u].append((w << _NODE_BITS) | v)

    # Packed best distance per node: (distance << 13) | node.
    best = [_INF_PACKED] * n
    count = 0
    total = 0

    # Dial's algorithm only pays when there are enough nodes for heap
    # pushes to dominate; sample the weights before scanning them all.
    max_weight = None
    if n >= 500 and max(ws[::64]) <= _DIAL_MAX_WEIGHT:
        max_weight = max(ws)

    if max_weight is not None and max_weight <= _DIAL_MAX_WEIGHT:
        size = 1
        while size <= max_weight:
            size <<= 1
        mask = size - 1
        buckets = [[] for _ in range(size)]
        for hub in hubs:
            best[hub] = hub
            buckets[0].append(hub)
        distance = 0
        index = 0
        pending = len(hubs)
        while pending:
            bucket = buckets[index]
            while bucket:
                entry = bucket.pop()
                pending -= 1
                node = entry & _NODE_MASK
                if entry != best[node]:
                    continue
                count += 1
                total += distance
                if count == n:
                    return count, total
                for road in adjacency[node]:
                    target = road & _NODE_MASK
                    candidate = entry + road - node
                    if candidate < best[target]:
                        best[target] = candidate
                        buckets[(index + (road >> _NODE_BITS)) & mask] \
                            .append(candidate)
                        pending += 1
            index = (index + 1) & mask
            distance += 1
        return count, total

    heap = []
    for hub in hubs:
        best[hub] = hub
        heap.append(hub)
    heapify(heap)
    push = heappush
    pop = heappop
    while heap:
        entry = pop(heap)
        node = entry & _NODE_MASK
        if entry != best[node]:
            continue
        count += 1
        total += entry >> _NODE_BITS
        if count == n:
            break
        for road in adjacency[node]:
            target = road & _NODE_MASK
            candidate = entry + road - node
            if candidate < best[target]:
                best[target] = candidate
                push(heap, candidate)
    return count, total


def solve(numbers):
    """Answer every map in the flat integer list."""
    answers = []
    index = 1
    for _ in range(numbers[0]):
        n, m, s = numbers[index], numbers[index + 1], numbers[index + 2]
        index += 3
        hubs = numbers[index:index + s]
        index += s
        segment = numbers[index:index + 3 * m]
        index += 3 * m
        count, total = solve_map(
            n, m, hubs, segment[0::3], segment[1::3], segment[2::3]
        )
        answers.append(f"{count} {total}")
    return answers


def main():
    input_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    output_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    try:
        inputs = [name for name in os.listdir(input_dir)
                  if name.endswith(".in")]
    except OSError:
        inputs = []
    if inputs:
        with open(os.path.join(input_dir, inputs[0]), "rb") as handle:
            payload = handle.read()
    else:
        import sys

        payload = sys.stdin.buffer.read()
    if not payload.strip():
        return
    text = "\n".join(solve(parse_numbers(payload))) + "\n"
    if inputs:
        os.makedirs(output_dir, exist_ok=True)
        with open(os.path.join(output_dir, inputs[0][:-3] + ".out"),
                  "w") as handle:
            handle.write(text)
    else:
        import sys

        sys.stdout.write(text)


if __name__ == "__main__":
    main()
