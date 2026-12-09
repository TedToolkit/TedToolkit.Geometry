// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar WR-667 / SolidCraft #545 shell case from offset/offset_executive/{cavity,p2}.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static class RingCutFloorShell
    {
        public static Brep? TryCreate(Brep stock, BrepFaceId opening, double wall, double tolerance,
            CancellationToken cancellationToken)
        {
            if (wall != .5 || !(tolerance > 0 && tolerance < wall / 32) || !(stock.Tolerance > 0) ||
                stock.GetFace(opening).Plane is null || !CanRebuildUnattributedBoundary(stock))
                return null;

            try
            {
                cancellationToken.ThrowIfCancellationRequested();
                return Build(stock, opening, wall, tolerance, cancellationToken);
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
            {
                return null;
            }
        }

        private static bool CanRebuildUnattributedBoundary(Brep stock)
        {
            // This construction regenerates the boundary. Only ordinary geometry with inherited
            // zones, or explicit edge and vertex zones equal to the body zone, can enter it.
            return stock._vertices.All(vertex => vertex.MassAttribute is null && UsesNominalZone(vertex.Tolerance)) &&
                stock._edges.All(edge => edge.MassAttribute is null && UsesNominalZone(edge.Tolerance) &&
                    edge.CurveLabel is null && edge.IsNativeBareLine is null) &&
                stock._faces.All(face => face.MassAttribute is null && face.Tolerance == 0 &&
                    face.Plane is { DefiningPoints: null } && face.SurfaceLabel is null && face.ProceduralBlend is null &&
                    face.ProceduralSweep is null && face.ScrewSweepDefinition is null && face.DraftedSurface is null &&
                    face.NativeScrewProvenance is null) &&
                stock._shells.All(shell => shell.Vertex is null && shell.WireEdges.IsEmpty);

            bool UsesNominalZone(double zone) => zone == 0 || zone == stock.Tolerance;
        }

        private static Brep? Build(Brep stock, BrepFaceId opening, double wall, double tolerance,
            CancellationToken cancellationToken)
        {
            var source = ReadCartesianSource(stock, tolerance, cancellationToken);
            var (x, y, z) = (source.Levels[0], source.Levels[1], source.Levels[2]);
            if (x.Length != 8 || y.Length != 8 || z.Length != 4 ||
                source.Planes[opening.Index] != new CartesianPlane(0, x[6]))
                return null;
            var floor = z[2] - z[1];
            if (floor != wall && floor != 2 * wall || z[1] + floor != z[2])
                return null;

            var outer = new Box(new(x[0], y[0], z[0]), new(x[7], y[7], z[3]));
            var recess = new Box(new(x[2], y[2], z[2]), new(x[5], y[5], z[3]));
            var ring = new Box(new(x[1], y[1], z[0]), new(x[6], y[6], z[1]));
            var core = new Box(new(x[3], y[3], z[0]), new(x[4], y[4], z[1]));

            var original = new Arrangement(x, y, z, Original, static _ => false, tolerance, cancellationToken);
            ProveSource(stock, source, original, original.Faces(), opening, x[6], cancellationToken);

            var join = Shift(z[1], wall);
            var envelope = new Box(new(Shift(x[0], wall), Shift(y[0], wall), Shift(z[0], wall)),
                new(Shift(x[7], -wall), Shift(y[7], -wall), Shift(z[3], -wall)));
            // The lower obstruction stops at the authored opening. The upper obstruction
            // expands across the recessed floor, and cannot reach the sealed core.
            var lower = new Box(new(Shift(x[1], -wall), Shift(y[1], -wall), z[0]), new(x[6], Shift(y[6], wall), join));
            var upper = new Box(new(Shift(x[2], -wall), Shift(y[2], -wall), join),
                new(Shift(x[5], wall), Shift(y[5], wall), z[3]));
            var closed = new Box(new(Shift(x[3], wall), Shift(y[3], wall), Shift(z[0], wall)),
                new(Shift(x[4], -wall), Shift(y[4], -wall), Shift(z[2], -wall)));
            if (!envelope.Valid || !lower.Valid || !upper.Valid || !closed.Valid ||
                lower.Min.X >= upper.Min.X || lower.Max.X <= upper.Max.X ||
                lower.Min.Y >= upper.Min.Y || lower.Max.Y <= upper.Max.Y || closed.Max.Z > join)
                return null;

            var grid = new Arrangement(Levels(x.Concat([envelope.Min.X, envelope.Max.X, lower.Min.X, lower.Max.X,
                    upper.Min.X, upper.Max.X, closed.Min.X, closed.Max.X])),
                Levels(y.Concat([envelope.Min.Y, envelope.Max.Y, lower.Min.Y, lower.Max.Y, upper.Min.Y, upper.Max.Y,
                    closed.Min.Y, closed.Max.Y])), Levels(z.Concat([envelope.Min.Z, envelope.Max.Z, join, closed.Min.Z, closed.Max.Z])),
                Wall, closed.Contains, tolerance, cancellationToken);
            if (grid.Cells().Where(cell => Vented(grid.Middle(cell))).Any(cell => grid.Air(cell) != 1))
                return null;

            var discharged = grid.Cells().Where(cell =>
            {
                var point = grid.Middle(cell);
                return Original(point) && Vented(point);
            }).ToArray();
            if (discharged.Length == 0 || !discharged.Any(cell => grid.TouchesPortal(cell, x[6], ring.Min, ring.Max)))
                return null;

            var unit = new ParameterInterval(0, 1);
            var retained = stock._edges.Any(edge => edge.RayTraversalIsReversed || edge.Interval != unit) ||
                stock._loops.Any(loop => loop.Edges.ToArray().Any(use => use.ParameterCurve is BoundedUvCurve ||
                    use.ParameterCurve.DomainStart != unit.Min || use.ParameterCurve.DomainEnd != unit.Max))
                ? new RetainedBoundary(stock, source) : null;
            var result = BuildWall(grid, grid.Faces(), tolerance, retained, cancellationToken);
            if (result.GetMaterialCensus() != (1, 1) || !result.CheckBrep(BrepValidationLevel.Full,
                    cancellationToken: cancellationToken).IsValid ||
                !result.HasValidShellOrientation(allowCurvedProof: false, cancellationToken))
                return null;
            cancellationToken.ThrowIfCancellationRequested();
            return result;

            bool Original(Point3d p) => outer.Contains(p) && !(recess.Contains(p) || ring.Contains(p) && !core.Contains(p));
            bool Vented(Point3d p) => envelope.Contains(p) && !lower.Contains(p) && !upper.Contains(p);
            bool Wall(Point3d p) => Original(p) && !Vented(p) && !closed.Contains(p);

            static double Shift(double value, double delta)
            {
                var shifted = value + delta;
                Require(double.IsFinite(shifted) && shifted - value == delta && shifted - delta == value,
                    "An offset support cannot hold the exact wall gauge.");
                return shifted;
            }
        }

        private static CartesianSource ReadCartesianSource(Brep stock, double tolerance, CancellationToken cancellationToken)
        {
            var planes = new CartesianPlane[stock._faces.Length];
            var coordinates = new double?[stock._vertices.Length, 3];
            for (var index = 0; index < planes.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = stock._faces[index];
                var plane = face.Plane!;
                var normal = plane.AxisU.Cross(plane.AxisV);
                var axis = normal switch
                {
                    { X: 1 or -1, Y: 0, Z: 0 } => 0,
                    { X: 0, Y: 1 or -1, Z: 0 } => 1,
                    { X: 0, Y: 0, Z: 1 or -1 } => 2,
                    _ => throw new NotSupportedException("Each source face requires an exact Cartesian support."),
                };
                var station = Axis(plane.Origin, axis);
                Require(double.IsFinite(station), "A source station is nonfinite.");
                planes[index] = new(axis, station);
                foreach (var loop in face.Loops)
                foreach (var use in stock.GetLoop(loop).Edges)
                {
                    var edge = stock.GetEdge(use.Edge);
                    if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                        throw new NotSupportedException("Each source station needs edge endpoints.");
                    AddStation(start);
                    AddStation(end);
                }

                void AddStation(BrepVertexId vertex)
                {
                    var previous = coordinates[vertex.Index, axis];
                    Require(previous is null || previous.Value == station, "Incident planes disagree on a Cartesian station.");
                    coordinates[vertex.Index, axis] = station;
                }
            }

            var corners = new Point3d[stock._vertices.Length];
            var scale = Math.Max(1, planes.Max(plane => Math.Abs(plane.Station)));
            var room = Math.Min(tolerance, stock.Tolerance) / 8;
            var roundoff = Math.Min(room, 4 * (Math.BitIncrement(scale) - scale));
            Require(double.IsFinite(roundoff) && roundoff > 0, "Source coordinate resolution is unavailable.");
            for (var index = 0; index < corners.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (coordinates[index, 0] is not { } x || coordinates[index, 1] is not { } y || coordinates[index, 2] is not { } z)
                    throw new NotSupportedException("Each Cartesian corner must be fixed by its own three incident planes.");
                var corner = new Point3d(x, y, z);
                Require(Distance(stock._vertices[index].Point, corner) <= roundoff, "A held corner differs from its incident planes.");
                corners[index] = corner;
            }

            return new(Enumerable.Range(0, 3).Select(axis =>
                Levels(planes.Where(plane => plane.Axis == axis).Select(plane => plane.Station))).ToArray(),
                planes, corners, roundoff, room);
        }

        private static Brep BuildWall(Arrangement grid, FacePatch[] patches, double tolerance, RetainedBoundary? retained,
            CancellationToken cancellationToken)
        {
            var vertices = new List<BrepVertex>();
            var vertexIds = new Dictionary<Node, int>();
            var edges = new List<BrepEdge>();
            var edgeIds = new Dictionary<(int, int), int>();
            var loops = new List<BrepLoop>();
            var faces = new List<BrepFace>();
            var exterior = new List<BrepFaceUse>();
            var cavity = new List<BrepFaceUse>();
            foreach (var patch in patches)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var plane = patch.Plane;
                var u = (plane.Axis + 1) % 3;
                var v = (plane.Axis + 2) % 3;
                var level = grid.Coordinate(plane.Axis, plane.Station);
                var owner = retained?.FaceFor(grid, patch, level);
                var sourceFace = owner is { } faceUse ? retained!.Source.GetFace(faceUse.Face) : null;
                var origin = plane.Axis == 0 ? new Point3d(level, 0, 0) : plane.Axis == 1 ? new(0, level, 0) : new(0, 0, level);
                var chart = sourceFace?.Plane ?? new PlanarSurface3d(origin, Direction(u, 1), Direction(v, plane.Sign));
                var reversedFace = owner?.IsReversed ?? false;
                var ids = new List<BrepLoopId>();
                var domain = sourceFace?.ModeledDomain ?? Bounds2d.Empty;
                foreach (var ring in patch.Loops)
                {
                    var trims = new List<BrepEdgeUse>();
                    for (var i = 0; i < ring.Length; i++)
                    {
                        var a = ring[reversedFace ? ring.Length - 1 - i : i];
                        var b = ring[reversedFace ? (2 * ring.Length - 2 - i) % ring.Length : (i + 1) % ring.Length];
                        var start = Vertex(a);
                        var end = Vertex(b);
                        var key = start > end ? (end, start) : (start, end);
                        var lineage = retained?.EdgeFor(grid.Point(a), grid.Point(b));
                        if (!edgeIds.TryGetValue(key, out var edge))
                        {
                            edgeIds.Add(key, edge = edges.Count);
                            if (lineage is { } inherited)
                            {
                                var original = retained!.Source.GetEdge(inherited.Edge);
                                var originalForward = inherited.IsForward(grid.Point(a), grid.Point(b));
                                edges.Add(original with
                                {
                                    Interval = inherited.Active,
                                    StartVertex = new(originalForward ? start : end),
                                    EndVertex = new(originalForward ? end : start),
                                    Tolerance = Math.Max(original.Tolerance, inherited.ClipEndpointGap),
                                });
                            }
                            else
                            {
                                edges.Add(new(new LineSegment3d(vertices[key.Item1].Point, vertices[key.Item2].Point),
                                    new(0, 1), new(key.Item1), new(key.Item2)));
                            }
                        }
                        var held = edges[edge];
                        var aa = chart.GetParameters(vertices[held.StartVertex!.Value.Index].Point);
                        var bb = chart.GetParameters(vertices[held.EndVertex!.Value.Index].Point);
                        domain = domain.Include(aa).Include(bb);
                        var trim = lineage is { } carried && owner is { } previous
                            ? retained!.TrimFor(carried, previous.Face) : null;
                        trims.Add(new(new(edge), held.StartVertex.Value.Index != start,
                            trim ?? AffineTrim(aa, bb, held.Interval)));
                    }
                    ids.Add(new(loops.Count));
                    loops.Add(new(trims.ToArray()));
                }
                (plane.Air == 1 ? exterior : cavity).Add(new(new(faces.Count), reversedFace));
                faces.Add(new(chart, domain, ids.ToArray(), sourceFace?.FirstSideIsReversed ?? false));
            }

            Require(exterior.Count > 0 && cavity.Count == 6, "The boundary must contain one sealed six-sided core.");
            return new(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(),
                [new(new(0), exterior.ToArray()), new(new(1), exterior.Select(Reverse).ToArray()),
                 new(new(1), cavity.Select(Reverse).ToArray()), new(new(2), cavity.ToArray())],
                [new(true, [new(0)]), new(false, [new(1), new(2)]), new(false, [new(3)], isVoid: true)], tolerance);

            int Vertex(Node point)
            {
                if (vertexIds.TryGetValue(point, out var id))
                    return id;
                vertexIds.Add(point, id = vertices.Count);
                vertices.Add(new(grid.Point(point)));
                return id;
            }

            static BrepFaceUse Reverse(BrepFaceUse use) => use with { IsReversed = !use.IsReversed };

            static ICurve3d AffineTrim(Point2d first, Point2d last, ParameterInterval interval) =>
                interval == new ParameterInterval(0, 1)
                    ? new LineSegment3d(new(first.X, first.Y, 0), new(last.X, last.Y, 0))
                    : new BSplineCurve2d(1, [first, last], [interval.Min, interval.Min, interval.Max, interval.Max]);
        }

        private static void ProveSource(Brep stock, CartesianSource source, Arrangement grid, FacePatch[] expected,
            BrepFaceId opening, double openingX, CancellationToken cancellationToken)
        {
            Require(stock.IsManifoldSolid && stock.GetMaterialCensus() == (1, 0) &&
                stock.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid && stock.Faces.Length == expected.Length, "source topology");
            for (var index = 0; index < stock.Edges.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepEdgeId(index);
                var edge = stock.GetEdge(id);
                var radial = stock.GetRadialEdgeUses(id);
                if (edge.Curve is not LineSegment3d line ||
                    !(edge.Interval.Min >= 0 && edge.Interval.Min < edge.Interval.Max && edge.Interval.Max <= 1) ||
                    edge.StartVertex is not { } a || edge.EndVertex is not { } b || radial.Length != 2)
                    throw new NotSupportedException($"source affine line and radial pair {index}");

                var first = source.Corners[a.Index];
                var last = source.Corners[b.Index];
                var movingAxis = Enumerable.Range(0, 3).Where(axis => Axis(first, axis) != Axis(last, axis)).ToArray();
                var firstPlane = source.Planes[radial[0].Face.Index];
                var secondPlane = source.Planes[radial[1].Face.Index];
                Require(movingAxis.Length == 1 && firstPlane.Axis != secondPlane.Axis && firstPlane.Axis != movingAxis[0] &&
                    secondPlane.Axis != movingAxis[0] && Axis(first, firstPlane.Axis) == firstPlane.Station &&
                    Axis(first, secondPlane.Axis) == secondPlane.Station, $"same Cartesian carrier {index}");

                // The reconstructed chord and held line share the active edge clock. Their affine
                // difference is bounded on the entire interval by its endpoint norms.
                var endpointGap = Math.Max(Distance(first, line.Evaluate(edge.Interval.Min)), Distance(last, line.Evaluate(edge.Interval.Max)));
                var room = Math.BitDecrement(source.LiftBudget - endpointGap);
                Require(endpointGap <= source.Roundoff && room > 0 &&
                    Math.Abs(Axis(last, movingAxis[0]) - Axis(first, movingAxis[0])) > 4 * source.Roundoff,
                    $"roundoff-only endpoint debit {index}");
                Require(stock.TryBoundEdgeTrimGap(id, room, out _, cancellationToken), $"source whole lift after endpoint debit {index}");
            }

            var exterior = stock.Regions.ToArray().Single(region => region.IsExterior);
            var uses = exterior.Shells.ToArray().SelectMany(id => stock.GetShell(id).Faces.ToArray()).ToArray();
            Require(uses.Length == expected.Length, "one exterior face use per source patch");
            var matched = new HashSet<int>();
            var portals = 0;
            foreach (var use in uses)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = stock.GetFace(use.Face);
                var plane = face.Plane ?? throw new NotSupportedException("source is not an authored plane");
                var basisNormal = plane.AxisU.Cross(plane.AxisV);
                var normal = use.IsReversed ? new Vector3d(-basisNormal.X, -basisNormal.Y, -basisNormal.Z) : basisNormal;
                var loops = face.Loops.ToArray().Select(ReadLoop).ToArray();
                var candidates = Enumerable.Range(0, expected.Length).Where(id => Matches(expected[id])).ToArray();
                Require(candidates.Length == 1 && matched.Add(candidates[0]), $"unique source face {use.Face.Index}");
                var key = expected[candidates[0]].Plane;
                if (key.Axis == 0 && key.Sign == -1 && grid.Coordinate(0, key.Station) == openingX)
                {
                    Require(use.Face == opening, "The authored positive-X outer ring wall must be selected.");
                    portals++;
                }

                bool Matches(FacePatch patch) => loops.Length == patch.Loops.Length &&
                    normal == Direction(patch.Plane.Axis, patch.Plane.Sign) &&
                    Axis(plane.Origin, patch.Plane.Axis) == grid.Coordinate(patch.Plane.Axis, patch.Plane.Station) &&
                    patch.Loops.All(ring => loops.Count(loop => loop.SetEquals(LoopEdges(ring.Select(grid.Point).ToArray()))) == 1);
            }
            Require(portals == 1, "exactly one outer-ring portal");

            HashSet<(Point3d, Point3d)> ReadLoop(BrepLoopId loop)
            {
                var boundary = stock.GetLoop(loop);
                var edges = boundary.Edges.ToArray();
                Require(boundary.TrimCount == edges.Length && edges.All(use =>
                    IsOrdinaryTrim(use.ParameterCurve, stock.GetEdge(use.Edge).Interval)),
                    "Every radial use must have a plain affine trim on the active edge clock.");
                return edges.Select(use =>
                {
                    var edge = stock.GetEdge(use.Edge);
                    return Segment(source.Corners[edge.StartVertex!.Value.Index], source.Corners[edge.EndVertex!.Value.Index]);
                }).ToHashSet();
            }

            static bool IsOrdinaryTrim(ICurve3d trim, ParameterInterval active)
            {
                if (trim.DomainStart > active.Min || trim.DomainEnd < active.Max)
                    return false;
                if (trim is BoundedUvCurve bounded)
                {
                    if (bounded.Interval != active)
                        return false;
                    trim = bounded.Source;
                }

                return trim is LineSegment3d or BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 } or
                    BSplineCurve { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true };
            }
        }

        private sealed class RetainedBoundary(Brep stock, CartesianSource source)
        {
            private readonly Dictionary<(Point3d, Point3d), CarriedEdge?> _edges = [];
            private readonly bool?[] _outwardSides = stock.ReadOutwardSides();

            public Brep Source => stock;

            public CarriedEdge? EdgeFor(Point3d first, Point3d last)
            {
                var key = Segment(first, last);
                if (_edges.TryGetValue(key, out var cached))
                    return cached;
                var axis = Axis(first, 0) != Axis(last, 0) ? 0 : Axis(first, 1) != Axis(last, 1) ? 1 : 2;
                var low = Axis(key.Item1, axis);
                var high = Axis(key.Item2, axis);
                CarriedEdge? match = null;
                for (var i = 0; i < stock._edges.Length; i++)
                {
                    var edge = stock._edges[i];
                    var a = source.Corners[edge.StartVertex!.Value.Index];
                    var b = source.Corners[edge.EndVertex!.Value.Index];
                    var aa = Axis(a, axis);
                    var bb = Axis(b, axis);
                    if (aa == bb || Enumerable.Range(0, 3).Any(other => other != axis &&
                            (Axis(a, other) != Axis(first, other) || Axis(b, other) != Axis(first, other))))
                        continue;
                    var min = Math.Min(aa, bb);
                    var max = Math.Max(aa, bb);
                    if (Math.Min(high, max) <= Math.Max(low, min))
                        continue;
                    Require(match is null && low >= min && high <= max,
                        "An output edge straddles a retained carrier or has several source carriers.");

                    var forward = bb > aa;
                    var start = Parameter(forward ? low : high);
                    var end = Parameter(forward ? high : low);
                    Require(start >= edge.Interval.Min && start < end && end <= edge.Interval.Max,
                        "A retained edge cannot keep its source clock at the clipped stations.");
                    var endpointGap = Math.Max(Distance(edge.Curve.Evaluate(start), forward ? key.Item1 : key.Item2),
                        Distance(edge.Curve.Evaluate(end, SplineKnotSide.Left), forward ? key.Item2 : key.Item1));
                    Require(endpointGap <= source.Roundoff,
                        "A retained edge cannot keep its source clock at the clipped stations.");
                    var active = new ParameterInterval(start, end);
                    // A clipped carrier can round off its new endpoint in the old clock.
                    // Keep the exact Cartesian vertex and charge only that proved gap to the clipped edge.
                    match = new(new(i), active, axis, forward, active != edge.Interval ? endpointGap : 0);

                    double Parameter(double value) => value == aa ? edge.Interval.Min : value == bb ? edge.Interval.Max :
                        edge.Interval.Evaluate((value - aa) / (bb - aa));
                }
                _edges.Add(key, match);
                return match;
            }

            public BrepFaceUse? FaceFor(Arrangement grid, FacePatch patch, double station)
            {
                if (patch.Plane.Air != 1)
                    return null;
                BrepFaceUse? found = null;
                foreach (var ring in patch.Loops)
                for (var i = 0; i < ring.Length; i++)
                {
                    if (EdgeFor(grid.Point(ring[i]), grid.Point(ring[(i + 1) % ring.Length])) is not { } edge)
                        continue;
                    foreach (var radial in stock.GetRadialEdgeUses(edge.Edge))
                    {
                        var face = radial.Face;
                        if (source.Planes[face.Index] != new CartesianPlane(patch.Plane.Axis, station) ||
                            _outwardSides[face.Index] is not { } reversed)
                            continue;
                        var plane = stock.GetFace(face).Plane!;
                        var direction = plane.AxisU.Cross(plane.AxisV).Scale(reversed ? -1 : 1);
                        if (direction != Direction(patch.Plane.Axis, patch.Plane.Sign))
                            continue;
                        Require(found is null || found.Value.Face == face, "A retained planar patch has multiple source charts.");
                        found = new(face, reversed);
                    }
                }
                return found;
            }

            public ICurve3d? TrimFor(CarriedEdge retained, BrepFaceId owner)
            {
                foreach (var radial in stock.GetRadialEdgeUses(retained.Edge))
                {
                    if (radial.Face != owner)
                        continue;
                    var source = stock.GetLoop(stock.GetFace(owner).Loops[radial.LoopIndex]).GetTrim(radial.TrimIndex).ParameterCurve;
                    if (source.DomainStart == retained.Active.Min && source.DomainEnd == retained.Active.Max)
                        return source;
                    return new BoundedUvCurve(source is BoundedUvCurve bounded ? bounded.Source : source, retained.Active);
                }
                return null;
            }
        }

        private readonly record struct CarriedEdge(BrepEdgeId Edge, ParameterInterval Active, int AxisIndex, bool Forward,
            double ClipEndpointGap)
        {
            public bool IsForward(Point3d first, Point3d last) => (Axis(first, AxisIndex) < Axis(last, AxisIndex)) == Forward;
        }

        private sealed class Arrangement
        {
            private readonly double[][] _strips;
            private readonly Dictionary<Node, int> _cells;
            private readonly CancellationToken _cancellationToken;

            public Arrangement(double[] x, double[] y, double[] z, Func<Point3d, bool> solid,
                Func<Point3d, bool> bounded, double tolerance, CancellationToken cancellationToken)
            {
                _cancellationToken = cancellationToken;
                _strips = [x, y, z];
                foreach (var levels in _strips)
                for (var i = 1; i < levels.Length; i++)
                    Require(levels[i] - levels[i - 1] > 8 * tolerance, "resolved grid intervals");
                _cells = new();
                for (var i = 0; i + 1 < x.Length; i++)
                for (var j = 0; j + 1 < y.Length; j++)
                for (var k = 0; k + 1 < z.Length; k++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var key = new Node(i, j, k);
                    var middle = Middle(key);
                    var minimum = Point(key);
                    Require(minimum.X < middle.X && middle.X < Coordinate(0, i + 1) &&
                        minimum.Y < middle.Y && middle.Y < Coordinate(1, j + 1) &&
                        minimum.Z < middle.Z && middle.Z < Coordinate(2, k + 1), "Unresolved grid midpoint.");
                    _cells.Add(key, solid(middle) ? 0 : -1);
                }
                var seeds = _cells.Keys.Where(cell => _cells[cell] == -1 && Around(cell).Any(n => !_cells.ContainsKey(n))).ToArray();
                var pending = new Queue<Node>(seeds);
                foreach (var cell in seeds)
                    _cells[cell] = 1;
                while (pending.TryDequeue(out var airCell))
                foreach (var n in Around(airCell))
                    if (_cells.TryGetValue(n, out var state) && state == -1)
                    {
                        _cells[n] = 1;
                        pending.Enqueue(n);
                    }
                foreach (var cell in _cells.Keys.ToArray())
                {
                    Require((_cells[cell] == -1) == bounded(Middle(cell)), "only the authored core can be enclosed air");
                    if (_cells[cell] == -1)
                        _cells[cell] = 2;
                }
                var occupied = _cells.Keys.Where(cell => _cells[cell] == 0).ToHashSet();
                Require(occupied.Count > 0, "positive material");
                pending.Enqueue(occupied.First());
                occupied.Remove(pending.Peek());
                while (pending.TryDequeue(out var solidCell))
                    foreach (var n in Around(solidCell))
                        if (occupied.Remove(n)) pending.Enqueue(n);
                Require(occupied.Count == 0, "one face-connected material component");
            }

            public IEnumerable<Node> Cells() => _cells.Keys;
            public int Air(Node node) => _cells.GetValueOrDefault(node, 1);

            public bool TouchesPortal(Node cell, double x, Point3d low, Point3d high)
            {
                var point = Middle(cell);
                return Coordinate(0, cell.X) == x && Air(cell.Shift(0, -1)) == 1 &&
                    low.Y < point.Y && point.Y < high.Y && low.Z < point.Z && point.Z < high.Z;
            }
            public double Coordinate(int axis, int index) => _strips[axis][index];
            public Point3d Point(Node node) => new(Coordinate(0, node.X), Coordinate(1, node.Y), Coordinate(2, node.Z));
            public Point3d Middle(Node node) => new(Middle(0, node.X), Middle(1, node.Y), Middle(2, node.Z));
            private double Middle(int axis, int index) => Coordinate(axis, index) + .5 * (Coordinate(axis, index + 1) - Coordinate(axis, index));
            public FacePatch[] Faces()
            {
                var planes = new Dictionary<FacePlane, HashSet<(int U, int V)>>();
                foreach (var cell in _cells.Keys.Where(cell => Air(cell) == 0))
                for (var axis = 0; axis < 3; axis++)
                for (var sign = -1; sign <= 1; sign += 2)
                {
                    _cancellationToken.ThrowIfCancellationRequested();
                    var state = Air(cell.Shift(axis, sign));
                    if (state == 0)
                        continue;
                    var plane = new FacePlane(axis, cell[axis] + (sign > 0 ? 1 : 0), sign, state);
                    if (!planes.TryGetValue(plane, out var tiles))
                        planes.Add(plane, tiles = []);
                    tiles.Add((cell[(axis + 1) % 3], cell[(axis + 2) % 3]));
                }
                var patches = new List<FacePatch>();
                foreach (var (plane, tiles) in planes)
                    while (tiles.Count > 0)
                        patches.Add(new(plane, Rings(plane, tiles)));

                // Remove collinear subdivision vertices only if no incident patch turns there.
                var corners = patches.SelectMany(patch => patch.Loops).SelectMany(loop => loop.Where((vertex, i) =>
                    !Collinear(loop[(i - 1 + loop.Length) % loop.Length], vertex, loop[(i + 1) % loop.Length]))).ToHashSet();
                return patches.Select(patch => patch with
                    { Loops = patch.Loops.Select(loop => loop.Where(corners.Contains).ToArray()).ToArray() }).ToArray();
            }

            private static Node[][] Rings(FacePlane plane, HashSet<(int U, int V)> tiles)
            {
                var seed = tiles.First();
                var pending = new Queue<(int U, int V)>();
                var edges = new HashSet<(Node A, Node B)>();
                tiles.Remove(seed);
                pending.Enqueue(seed);
                while (pending.TryDequeue(out var tile))
                {
                    var (u, v) = tile;
                    Node[] corners = [At(u, v), At(u + 1, v), At(u + 1, v + 1), At(u, v + 1)];
                    for (var i = 0; i < 4; i++)
                    {
                        var a = corners[i];
                        var b = corners[(i + 1) % 4];
                        if (!edges.Remove((b, a)))
                            Require(edges.Add((a, b)), "duplicate tiled face edge");
                    }
                    foreach (var next in new[] { (u - 1, v), (u + 1, v), (u, v - 1), (u, v + 1) })
                        if (tiles.Remove(next)) pending.Enqueue(next);
                }
                Require(edges.Select(edge => edge.B).Distinct().Count() == edges.Count, "nonbranching ring entrances");
                var successors = edges.ToDictionary(edge => edge.A, edge => edge.B);
                var rings = new List<(int Area, Node[] Ring)>();
                while (successors.Count > 0)
                {
                    var first = successors.Keys.First();
                    var current = first;
                    var ring = new List<Node>();
                    var area = 0;
                    do
                    {
                        Require(successors.Remove(current, out var next), "closed ring");
                        ring.Add(current);
                        var u = (plane.Axis + 1) % 3;
                        var v = (plane.Axis + 2) % 3;
                        area += current[u] * next[v] - current[v] * next[u];
                        current = next;
                    } while (current != first);
                    Require(ring.Count >= 4 && area != 0, "positive ring span");
                    if (plane.Sign < 0)
                        ring.Reverse();
                    rings.Add((area, ring.ToArray()));
                }
                Require(rings.Count(ring => ring.Area > 0) == 1, "one outline per connected planar patch");
                return rings.OrderByDescending(ring => ring.Area).Select(ring => ring.Ring).ToArray();

                Node At(int u, int v) => default(Node).Shift(plane.Axis, plane.Station)
                    .Shift((plane.Axis + 1) % 3, u).Shift((plane.Axis + 2) % 3, v);
            }
        }

        private static IEnumerable<Node> Around(Node node)
        {
            for (var axis = 0; axis < 3; axis++)
            {
                yield return node.Shift(axis, -1);
                yield return node.Shift(axis, 1);
            }
        }

        private static (Point3d, Point3d) Segment(Point3d a, Point3d b) =>
            a.X < b.X || a.X == b.X && (a.Y < b.Y || a.Y == b.Y && a.Z < b.Z) ? (a, b) : (b, a);
        private static HashSet<(Point3d, Point3d)> LoopEdges(Point3d[] loop) =>
            loop.Select((a, i) => Segment(a, loop[(i + 1) % loop.Length])).ToHashSet();
        private static bool Collinear(Node a, Node m, Node b) =>
            (a.X == m.X && m.X == b.X ? 1 : 0) + (a.Y == m.Y && m.Y == b.Y ? 1 : 0) + (a.Z == m.Z && m.Z == b.Z ? 1 : 0) == 2;
        private static double[] Levels(IEnumerable<double> points) => points.Distinct().OrderBy(value => value).ToArray();
        private static double Axis(Point3d point, int axis) => axis == 0 ? point.X : axis == 1 ? point.Y : point.Z;
        private static Vector3d Direction(int axis, int sign) => new(axis == 0 ? sign : 0, axis == 1 ? sign : 0, axis == 2 ? sign : 0);
        private static double Distance(Point3d first, Point3d last) => first == last ? 0 : first.TryGetDistance(last, out var measured)
            ? Math.BitIncrement(measured.Value + measured.ErrorBound) : double.PositiveInfinity;

        private static void Require(bool condition, string description)
        {
            if (!condition) throw new NotSupportedException(description);
        }

        private readonly record struct Node(int X, int Y, int Z)
        {
            public int this[int axis] => axis == 0 ? X : axis == 1 ? Y : Z;
            public Node Shift(int axis, int step) => axis == 0 ? this with { X = X + step } : axis == 1 ? this with { Y = Y + step } : this with { Z = Z + step };
        }
        private readonly record struct FacePlane(int Axis, int Station, int Sign, int Air);
        private readonly record struct CartesianPlane(int Axis, double Station);
        private sealed record CartesianSource(double[][] Levels, CartesianPlane[] Planes, Point3d[] Corners, double Roundoff,
            double LiftBudget);
        private sealed record FacePatch(FacePlane Plane, Node[][] Loops);
        private readonly record struct Box(Point3d Min, Point3d Max)
        {
            public bool Valid => Min.X < Max.X && Min.Y < Max.Y && Min.Z < Max.Z;
            public bool Contains(Point3d point) => point.X > Min.X && point.X < Max.X && point.Y > Min.Y && point.Y < Max.Y &&
                point.Z > Min.Z && point.Z < Max.Z;
        }
    }
}
