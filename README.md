# 32 Road Networks: Fastest Python Shortest Paths

![make.fun](https://make.fun/badge/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5.svg)
![rank](https://make.fun/badge/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5/brianwang1226/road-networks-fastest/rank.svg)
![reward](https://make.fun/badge/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5/brianwang1226/road-networks-fastest/reward.svg)

Entry for the make.fun competition
[32 Road Networks: Fastest Python Shortest Paths](https://make.fun/bounty/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5).

Multi-source Dijkstra over up to 32 weighted directed maps, in pure
Python, timed on CPU. The input integers are read in one pass with the
standard library's C JSON scanner after translating the separators to
commas; roads and heap entries are packed into single integers (node
ids in the low 13 bits), so relaxing a road is one addition. Dense
maps collapse parallel roads to the cheapest per ordered pair first,
and small-weight maps use Dial's bucket queue instead of a heap.

Run: `python3 -P -s main.py` (reads the maps from `/input/<id>.in`, or
stdin locally, and writes one answer line per map to
`/output/<id>.out`).
