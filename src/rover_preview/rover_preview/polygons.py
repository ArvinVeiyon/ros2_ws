"""Planar polygon geometry in map metres (after projection). Pure Python.

Rings are lists of (x, y) with IMPLICIT closure (first point not repeated). Used for the
QGC boundary / exclusion validation and for the continuous footprint-vs-polygon check.
Touching counts as intersecting everywhere: conservative.
"""

EPS = 1e-9


def _orient(a, b, c):
    v = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    return 0 if abs(v) < EPS else (1 if v > 0 else -1)


def _on_segment(a, b, p):
    return (min(a[0], b[0]) - EPS <= p[0] <= max(a[0], b[0]) + EPS and
            min(a[1], b[1]) - EPS <= p[1] <= max(a[1], b[1]) + EPS)


def segments_intersect(p1, p2, q1, q2):
    """True if the closed segments touch or cross."""
    o1, o2, o3, o4 = _orient(p1, p2, q1), _orient(p1, p2, q2), _orient(q1, q2, p1), _orient(q1, q2, p2)
    if o1 != o2 and o3 != o4:
        return True
    return ((o1 == 0 and _on_segment(p1, p2, q1)) or (o2 == 0 and _on_segment(p1, p2, q2)) or
            (o3 == 0 and _on_segment(q1, q2, p1)) or (o4 == 0 and _on_segment(q1, q2, p2)))


def edges(ring):
    n = len(ring)
    return [(ring[i], ring[(i + 1) % n]) for i in range(n)]


def area(ring):
    return 0.5 * sum(a[0] * b[1] - b[0] * a[1] for a, b in edges(ring))


def simple_ring_problem(ring):
    """None if `ring` is a valid simple polygon, else a short reason."""
    if len(ring) < 3:
        return 'fewer than 3 vertices'
    if len({(round(x, 6), round(y, 6)) for x, y in ring}) != len(ring):
        return 'duplicate vertex'
    if abs(area(ring)) < 1e-6:
        return 'zero area'
    es = edges(ring)
    n = len(es)
    for i in range(n):
        for j in range(i + 1, n):
            if j == i + 1 or (i == 0 and j == n - 1):
                continue                     # neighbours share a vertex by construction
            if segments_intersect(*es[i], *es[j]):
                return f'edges {i} and {j} intersect'
    return None


def point_in_ring(p, ring):
    """Strictly inside (on the edge counts as NOT inside)."""
    for a, b in edges(ring):
        if _orient(a, b, p) == 0 and _on_segment(a, b, p):
            return False
    inside = False
    for (x1, y1), (x2, y2) in edges(ring):
        if (y1 > p[1]) != (y2 > p[1]) and p[0] < x1 + (p[1] - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def rings_intersect(r1, r2):
    """True if the two polygons overlap or touch (edges, or one inside the other)."""
    for a in edges(r1):
        for b in edges(r2):
            if segments_intersect(*a, *b):
                return True
    return point_in_ring(r1[0], r2) or point_in_ring(r2[0], r1)


def ring_inside(inner, outer):
    """inner strictly inside outer: every vertex inside and no edge contact."""
    if not all(point_in_ring(p, outer) for p in inner):
        return False
    return not any(segments_intersect(*a, *b) for a in edges(inner) for b in edges(outer))
