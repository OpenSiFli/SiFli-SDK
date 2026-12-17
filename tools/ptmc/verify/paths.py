# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Path lengths on the control flow graph of an image, with the loops whose rounds are known.

The structure check (:mod:`ptmc.verify.structure`) builds the graph: its
vertices are the addresses of an image, the start and the ends of the task,
a vertex for each statement that takes no word and one for the head of each
loop; each arc carries the cycles from the start of the instruction it
leaves to the start of the next, ``(lo, hi)`` with ``hi`` None when it has no
bound.  :meth:`Paths.lengths` gives, for every vertex, the shortest and the
longest path to it from a source.  These lengths let the verifier recompute
the time assertions and the listing's time record from the image.

A path does not pass the source again, nor any vertex of ``stops``, which
end it: an instant captured again, or another action.  The rounds a loop
runs are known when the instructions keep a counter that proves them
(:attr:`ptmc.kernel.ir.Loop.rounds`, checked by :mod:`ptmc.verify.selection`)
and only its condition leads out of it:

* a path that enters such a loop and leaves it goes back to its head
  exactly ``rounds - 1`` times;
* a path that starts or ends inside it goes back at most ``rounds - 1``
  times, as the round it starts in is any of them.

Every other cycle can be taken any number of times: the longest path through
it has no bound.  The lengths are worked out region by region from the
innermost known loop out, each loop as a summary of one round from its head
(:meth:`Paths.summary`): the lengths to its vertices, to the arc back to the
head and to each exit.  None of it depends on how the statements of the
kernel are counted (:mod:`ptmc.kernel.timing`, :mod:`ptmc.kernel.cycles`).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import AbstractSet
from typing import Dict
from typing import FrozenSet
from typing import Hashable
from typing import List
from typing import Mapping
from typing import Optional
from typing import Sequence
from typing import Tuple

Vertex = Hashable
#: Cycles ``(lo, hi)``; ``hi`` None when there is no bound.
Span = Tuple[int, Optional[int]]


@dataclass(frozen=True)
class Loop:
    """A loop of the image: the vertex of its head and every vertex inside it, nested loops included."""

    anchor: Vertex
    members: FrozenSet[Vertex]
    #: The rounds it runs, None when they are not known.
    rounds: Optional[int]


@dataclass(frozen=True)
class Graph:
    """Arcs ``(from, to, cycles)`` and the loops."""

    arcs: Tuple[Tuple[Vertex, Vertex, Span], ...]
    loops: Tuple[Loop, ...]


class PathError(Exception):
    """The graph is not one whose known loops can be summarised: control enters one elsewhere than its head."""


def _plus(one: Optional[Span], other: Optional[Span]) -> Optional[Span]:
    if one is None or other is None:
        return None
    return one[0] + other[0], None if one[1] is None or other[1] is None else one[1] + other[1]


def hull(one: Optional[Span], other: Optional[Span]) -> Optional[Span]:
    """The smallest span holding both; None stands for no span."""
    if one is None:
        return other
    if other is None:
        return one
    return min(one[0], other[0]), None if one[1] is None or other[1] is None else max(one[1], other[1])


def _repeated(span: Optional[Span], least: int, most: int) -> Optional[Span]:
    """The union of ``n`` times ``span`` for ``n`` from ``least`` to ``most``.

    None when it takes at least one ``span`` and there is none.
    """
    if most == 0:
        return 0, 0
    if span is None:
        return (0, 0) if least == 0 else None
    return span[0] * least, None if span[1] is None else span[1] * most


@dataclass
class _Flow:
    """Lengths from the injections of a region: to its vertices, to its head again, and out of it."""

    values: Dict[Vertex, Span]
    back: Optional[Span]
    exits: Dict[Vertex, Span]


class Paths:
    """Path lengths on ``graph``."""

    def __init__(self, graph: Graph) -> None:
        self.out: Dict[Vertex, List[Tuple[Vertex, Span]]] = {}
        vertices = set()
        for origin, to, cycles in graph.arcs:
            self.out.setdefault(origin, []).append((to, cycles))
            vertices |= {origin, to}
        known = sorted((loop for loop in graph.loops if loop.rounds is not None), key=lambda loop: len(loop.members))
        #: The innermost known loop each known loop is in; None for the outermost.
        self.parent: Dict[Loop, Optional[Loop]] = {}
        for index, loop in enumerate(known):
            self.parent[loop] = next((other for other in known[index + 1:] if loop.anchor in other.members), None)
        #: The innermost known loop a vertex is inside; the head of a loop is in the one around it.
        self.inner: Dict[Vertex, Optional[Loop]] = {
            vertex: next((loop for loop in known if vertex in loop.members), None) for vertex in vertices}
        self.known = known
        self._summaries: Dict[Tuple[Loop, FrozenSet[Vertex]], _Flow] = {}

    def lengths(self, source: Vertex, start: Span, leaving: bool, stops: AbstractSet[Vertex] = frozenset()
                ) -> Dict[Vertex, Span]:
        """The shortest and the longest path from ``source`` to every vertex it reaches.

        :param start: the length at the source; with ``leaving``, the length at the end of every arc out
            of it in place of the cycles of the arc
        :param stops: vertices a path ends at; their lengths are given, and so is that of the source
            when a path comes back to it
        """
        stops = frozenset(stops) | {source}
        seeds: Dict[Vertex, Span] = {}
        for to, cycles in self.out.get(source, []):
            loop = self.inner.get(to)
            if loop is not None and to == loop.anchor and source in loop.members:
                raise PathError(f"an arc from {source} back to the head of a known loop")
            seeds[to] = hull(seeds.get(to), start if leaving else _plus(start, cycles))
        return self.flow(None, seeds, stops).values

    def summary(self, loop: Loop, stops: FrozenSet[Vertex]) -> _Flow:
        """One round of ``loop`` from its head, the head at length 0."""
        key = (loop, stops)
        if key not in self._summaries:
            self._summaries[key] = self.flow(loop, {loop.anchor: (0, 0)}, stops)
        return self._summaries[key]

    def child(self, region: Optional[Loop], vertex: Vertex) -> Optional[Loop]:
        """The known loop right inside ``region`` that ``vertex`` is inside, None when it is in none."""
        loop = self.inner.get(vertex)
        while loop is not None and self.parent[loop] is not region:
            loop = self.parent[loop]
        return loop

    def inside(self, region: Optional[Loop], vertex: Vertex) -> bool:
        return region is None or vertex in region.members or vertex == region.anchor

    def flow(self, region: Optional[Loop], inject: Mapping[Vertex, Span], stops: FrozenSet[Vertex]) -> _Flow:
        """Lengths from ``inject`` (lengths at vertices of ``region``) along the paths that stay in one round of it.

        A length injected at the head of ``region`` starts a round; one that comes from inside a loop
        within leaves that loop by its exits after the rounds it has left.
        """
        result = _Flow({}, None, {})
        level: Dict[Vertex, Span] = {}

        def arrive(to: Vertex, span: Optional[Span]) -> None:
            if span is None:
                return
            if region is not None and to == region.anchor:
                result.back = hull(result.back, span)
            elif not self.inside(region, to):
                result.exits[to] = hull(result.exits.get(to), span)
            elif self.child(region, to) is not None:
                raise PathError(f"an arc into the known loop at {self.child(region, to).anchor} at {to}")
            else:
                level[to] = hull(level.get(to), span)

        deeper: Dict[Loop, Dict[Vertex, Span]] = {}
        for vertex, span in inject.items():
            loop = self.child(region, vertex)
            if loop is None:
                level[vertex] = hull(level.get(vertex), span)
            else:
                deeper.setdefault(loop, {})[vertex] = span
        for loop, spans in deeper.items():
            inner = self.flow(loop, spans, stops)
            self.keep(result.values, inner.values)
            exits = dict(inner.exits)
            if inner.back is not None and loop.rounds >= 2:
                # the round it starts in is any but the last: one to rounds - 1 more go back to the head
                once = self.summary(loop, stops)
                again = _plus(inner.back, _repeated(once.back, 0, loop.rounds - 2))
                self.keep(result.values, {vertex: _plus(again, span) for vertex, span in once.values.items()})
                for to, span in once.exits.items():
                    exits[to] = hull(exits.get(to), _plus(again, span))
            for to, span in exits.items():
                arrive(to, span)
        self.settle(region, level, stops, arrive)
        self.keep(result.values, level)
        # the loops within that control enters from this region: every round, from the head
        for vertex, span in level.items():
            loop = self.entered(region, vertex)
            if loop is None:
                continue
            once = self.summary(loop, stops)
            spread = _plus(span, _repeated(once.back, 0, loop.rounds - 1))
            self.keep(result.values, {inner: _plus(spread, length) for inner, length in once.values.items()})
        return result

    def entered(self, region: Optional[Loop], vertex: Vertex) -> Optional[Loop]:
        """The known loop right inside ``region`` whose head is ``vertex``."""
        return next((loop for loop in self.known if loop.anchor == vertex and self.parent[loop] is region), None)

    def moves(self, region: Optional[Loop], vertex: Vertex, stops: FrozenSet[Vertex]) -> List[Tuple[Vertex, Span]]:
        """Where a path at ``vertex`` goes on to in ``region``, and the cycles it takes.

        From the head of a known loop within, it goes through all the rounds of that loop to each exit.
        """
        loop = self.entered(region, vertex)
        if loop is None:
            return self.out.get(vertex, [])
        once = self.summary(loop, stops)
        rounds = _repeated(once.back, loop.rounds - 1, loop.rounds - 1)
        return [(to, through) for to, span in once.exits.items()
                for through in (_plus(rounds, span),) if through is not None]

    def settle(self, region: Optional[Loop], level: Dict[Vertex, Span], stops: FrozenSet[Vertex], arrive) -> None:
        """Relax the arcs of ``region`` until nothing changes.

        A length that still changes once every path without a cycle has been counted lies behind a
        cycle: its upper end has no bound.
        """
        bound = len(self.inner) + 1
        for number in range(2 * bound + 1):
            before = dict(level)
            for vertex, span in before.items():
                if vertex in stops:
                    continue
                for to, cycles in self.moves(region, vertex, stops):
                    arrive(to, _plus(span, cycles))
            if level == before:
                return
            if number >= bound:
                for vertex in level:
                    if level[vertex] != before.get(vertex):
                        level[vertex] = (level[vertex][0], None)
        raise PathError("the lengths do not settle")

    @staticmethod
    def keep(values: Dict[Vertex, Span], found: Mapping[Vertex, Optional[Span]]) -> None:
        for vertex, span in found.items():
            if span is not None:
                values[vertex] = hull(values.get(vertex), span)


def back_arcs(graph: Graph, loop: Loop) -> List[Tuple[Vertex, Span]]:
    """The arcs back to the head of ``loop``: their origins and cycles."""
    return [(origin, cycles) for origin, to, cycles in graph.arcs if to == loop.anchor and origin in loop.members]


def through(values: Mapping[Vertex, Span], arcs: Sequence[Tuple[Vertex, Span]]) -> Optional[Span]:
    """The lengths at the end of ``arcs``, from the lengths at their origins."""
    found: Optional[Span] = None
    for origin, cycles in arcs:
        if origin in values:
            found = hull(found, _plus(values[origin], cycles))
    return found
