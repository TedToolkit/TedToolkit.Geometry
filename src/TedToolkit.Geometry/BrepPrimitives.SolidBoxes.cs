// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmPrimitiveCreation::CreateBox and CreateCylindricalBox, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private const double SolidEffectiveZero = 1e-12;
    private const double FullTurnToleranceDegrees = 1e-4;

    /// <summary>Creates a rectangular solid with six planar faces and shared edges.</summary>
    /// <param name="frame">The minimum corner and the orthonormal axes of the box.</param>
    /// <param name="length">The extent along X in model units.</param>
    /// <param name="width">The extent along Y in model units.</param>
    /// <param name="height">The extent along Z in model units.</param>
    /// <returns>A closed B-rep with one bounded region.</returns>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An extent is nonfinite or at most 1e-12.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be represented in double precision.</exception>
    public static Brep CreateBox(Frame3d frame, double length, double width, double height)
    {
        ValidateFrame(frame);
        RequireSolidDimension(length, nameof(length));
        RequireSolidDimension(width, nameof(width));
        RequireSolidDimension(height, nameof(height));

        var boundary = new SolidBoundary();
        foreach (var z in new[] { 0d, height })
        {
            boundary.AddVertex(frame.ToWorld(new Point3d(0, 0, z)));
            boundary.AddVertex(frame.ToWorld(new Point3d(length, 0, z)));
            boundary.AddVertex(frame.ToWorld(new Point3d(length, width, z)));
            boundary.AddVertex(frame.ToWorld(new Point3d(0, width, z)));
        }

        var (x, y, zAxis) = (frame.XAxis, frame.YAxis, frame.ZAxis);
        // The native box stitches these supports before swapping its inward-facing charts.
        boundary.AddRectangle(y, x, new(0, 0, width, length), new(0), new(3), new(2), new(1), firstSideIsReversed: true);
        boundary.AddRectangle(x, y, new(0, 0, length, width), new(4), new(5), new(6), new(7));
        boundary.AddRectangle(zAxis, y, new(0, 0, height, width), new(0), new(4), new(7), new(3), firstSideIsReversed: true);
        boundary.AddRectangle(y, zAxis, new(0, 0, width, height), new(1), new(2), new(6), new(5));
        boundary.AddRectangle(x, zAxis, new(0, 0, length, height), new(0), new(1), new(5), new(4));
        boundary.AddRectangle(zAxis, x, new(0, 0, height, length), new(3), new(7), new(6), new(2), firstSideIsReversed: true);
        boundary.SetRayTraversal(x.Add(y).Add(zAxis));
        boundary.SetBoxEdgeOrder();
        return boundary.Build();
    }

    /// <summary>Creates a hollow cylinder or a sector of one with planar caps.</summary>
    /// <param name="frame">The bottom center, axial Z direction, and X and Y directions for measuring angles.</param>
    /// <param name="height">The axial extent in model units, greater than 1e-12.</param>
    /// <param name="innerRadius">The bore radius in model units, greater than 1e-12.</param>
    /// <param name="outerRadius">The outside radius in model units, more than 1e-12 above the bore radius.</param>
    /// <param name="startAngleDegrees">The angle from X toward Y in the inclusive range −360 to 360 degrees.</param>
    /// <param name="endAngleDegrees">The angle above the start by more than 1e-12 degrees and at most 360.0001 degrees.</param>
    /// <returns>A closed B-rep with one bounded region.</returns>
    /// <remarks>A sweep within 0.0001 degrees of a full turn has a seam along the frame's X direction and two annular caps.</remarks>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A dimension or angle is nonfinite or outside its valid range.</exception>
    /// <exception cref="ArithmeticException">The geometry cannot be represented in double precision.</exception>
    public static Brep CreateCylindricalBox(Frame3d frame, double height, double innerRadius, double outerRadius,
        double startAngleDegrees, double endAngleDegrees)
    {
        ValidateFrame(frame);
        RequireSolidDimension(height, nameof(height));
        RequireSolidDimension(innerRadius, nameof(innerRadius));
        if (!(outerRadius > innerRadius + SolidEffectiveZero && double.IsFinite(outerRadius)))
            throw new ArgumentOutOfRangeException(nameof(outerRadius));
        if (!(startAngleDegrees >= -360 && startAngleDegrees <= 360))
            throw new ArgumentOutOfRangeException(nameof(startAngleDegrees));
        var sweepDegrees = endAngleDegrees - startAngleDegrees;
        if (!(endAngleDegrees > startAngleDegrees + SolidEffectiveZero && sweepDegrees <= 360 + FullTurnToleranceDegrees))
            throw new ArgumentOutOfRangeException(nameof(endAngleDegrees));

        var fullTurn = Math.Abs(sweepDegrees - 360) <= FullTurnToleranceDegrees;
        var start = fullTurn ? 0 : (startAngleDegrees % 360) * (Math.PI / 180);
        var sweep = fullTurn ? Math.Tau : sweepDegrees * (Math.PI / 180);
        var boundary = new SolidBoundary();
        var outer = AddCylindricalWall(boundary, frame, height, outerRadius, start, sweep, fullTurn, inner: false);
        var inner = AddCylindricalWall(boundary, frame, height, innerRadius, start, sweep, fullTurn, inner: true);
        AddCylinderCap(boundary, frame, outerRadius, outer.Profile, inner.Profile, outer.Bottom, inner.Bottom, fullTurn, bottom: true);
        var top = frame.Translate(frame.ZAxis.Scale(height));
        AddCylinderCap(boundary, top, outerRadius, outer.Profile, inner.Profile, outer.Top, inner.Top, fullTurn, bottom: false);
        if (!fullTurn)
        {
            var radialStart = frame.ToWorld(outer.Profile.ControlPoints[0].OffsetFrom(default).Divide(outerRadius));
            var radialEnd = frame.ToWorld(outer.Profile.ControlPoints[^1].OffsetFrom(default).Divide(outerRadius));
            boundary.AddRectangle(radialStart, frame.ZAxis, new(innerRadius, 0, outerRadius, height),
                boundary.Start(inner.Bottom), boundary.Start(outer.Bottom), boundary.Start(outer.Top), boundary.Start(inner.Top),
                frame.Origin);
            boundary.AddRectangle(frame.ZAxis, radialEnd, new(0, innerRadius, height, outerRadius),
                boundary.End(inner.Bottom), boundary.End(inner.Top), boundary.End(outer.Top), boundary.End(outer.Bottom),
                frame.Origin);
        }

        return boundary.Build();
    }

    private static (BrepEdgeId Bottom, BrepEdgeId Top, BSplineCurve Profile) AddCylindricalWall(
        SolidBoundary boundary, Frame3d frame, double height, double radius, double start, double sweep, bool fullTurn, bool inner,
        BrepEdgeId? sharedTop = null)
        => AddAxialWallBand(boundary, frame, height, radius, radius, start, sweep, fullTurn, inner, sharedTop);

    private static (BrepEdgeId Bottom, BrepEdgeId Top, BSplineCurve Profile) AddAxialWallBand(
        SolidBoundary boundary, Frame3d frame, double height, double radius, double topRadius, double start, double sweep,
        bool fullTurn, bool inner, BrepEdgeId? sharedTop)
    {
        var length = radius * sweep;
        if (!(length > 0 && double.IsFinite(length)))
            throw new ArithmeticException("The circular parameter range exceeds double precision.");
        var angular = sharedTop is { } shared ? boundary.GetEdge(shared).Interval : new ParameterInterval(0, length);
        var local = new CircularArc3d(new(Frame3d.Identity, radius), start, start + sweep).ToBSplineCurve().Reparameterize(angular);
        var profile = MapProfile(local, frame.ToWorld);
        var cylindrical = topRadius == radius;
        var wall = cylindrical ? BSplineSurface.CreateParameterizedExtrusion(profile, frame.ZAxis, new(0, height))
            : SurfaceOfRevolution3d.CreateCone(frame, radius, topRadius, height).ToBSplineSurface()
                .Reparameterize(new Bounds2d(angular, new(0, height)));
        var bottomRim = boundary.AddRim(profile, fullTurn, new Circle3d(frame, radius));
        var topRim = sharedTop ?? boundary.AddRim(wall.CreateIsoCurveAtV(height), fullTurn,
            new Circle3d(frame.Translate(frame.ZAxis.Scale(height)), topRadius));
        Point3d a = new(angular.Min, 0, 0), b = new(angular.Max, 0, 0), c = new(angular.Max, height, 0), d = new(angular.Min, height, 0);
        if (inner)
        {
            (a, b, c, d) = (SwapCoordinates(a), SwapCoordinates(b), SwapCoordinates(c), SwapCoordinates(d));
        }
        BrepEdgeUse[] loop =
        [
            new(bottomRim, false, ProfileLine(a, b).Reparameterize(angular)),
            boundary.LineUse(boundary.End(bottomRim), boundary.End(topRim), b, c),
            new(topRim, true, ProfileLine(d, c).Reparameterize(angular)),
            boundary.LineUse(boundary.Start(topRim), boundary.Start(bottomRim), d, a)
        ];
        if (inner)
            ReverseLoop(loop);
        IBrepFaceLabel label = cylindrical ? new CylinderFaceLabel(frame, radius)
            : new ConeFaceLabel(frame, radius, Math.Atan2(topRadius - radius, height));
        boundary.AddLabeledFace(inner ? wall.SwapUV() : wall, label, loop);
        return (bottomRim, topRim, local);
    }

    private static void AddCylinderCap(SolidBoundary boundary, Frame3d frame, double outerRadius,
        BSplineCurve outerProfile, BSplineCurve innerProfile, BrepEdgeId outer, BrepEdgeId inner, bool fullTurn, bool bottom)
    {
        var capFrame = bottom ? MakeFrame(frame.Origin, frame.YAxis, frame.XAxis) : frame;
        var surface = CreatePlane(capFrame, new(-outerRadius, -outerRadius, outerRadius, outerRadius));
        var outerTrim = bottom ? MapProfile(outerProfile, SwapCoordinates) : outerProfile;
        var innerTrim = bottom ? MapProfile(innerProfile, SwapCoordinates) : innerProfile;
        if (fullTurn)
        {
            boundary.AddFace(surface, [new(outer, bottom, outerTrim)], [new(inner, !bottom, innerTrim)]);
            return;
        }

        BrepEdgeUse[] loop =
        [
            boundary.LineUse(boundary.Start(inner), boundary.Start(outer), innerTrim.ControlPoints[0], outerTrim.ControlPoints[0]),
            new(outer, false, outerTrim),
            boundary.LineUse(boundary.End(outer), boundary.End(inner), outerTrim.ControlPoints[^1], innerTrim.ControlPoints[^1]),
            new(inner, true, innerTrim)
        ];
        if (bottom)
            ReverseLoop(loop);
        boundary.AddFace(surface, loop);
    }

    private static BSplineCurve MapProfile(BSplineCurve source, Func<Point3d, Point3d> map)
    {
        var points = new Point3d[source.ControlPoints.Length];
        for (var i = 0; i < points.Length; i++)
        {
            points[i] = map(source.ControlPoints[i]);
            if (!points[i].IsFinite)
                throw new ArithmeticException("A circular control exceeds the finite coordinate range.");
        }
        return new(source.Degree, points, source.Knots, source.Weights);
    }

    private static Point3d SwapCoordinates(Point3d point) => new(point.Y, point.X, 0);

    private static Frame3d MakeFrame(Point3d origin, Vector3d x, Vector3d y) =>
        Frame3d.TryCreate(origin, x, y, out var frame) ? frame :
            throw new ArithmeticException("The face frame cannot be represented.");

    private static void ReverseLoop(BrepEdgeUse[] loop)
    {
        Array.Reverse(loop);
        for (var i = 0; i < loop.Length; i++)
            loop[i] = loop[i] with { IsReversed = !loop[i].IsReversed };
    }

    private static void RequireSolidDimension(double value, string name)
    {
        if (!(value > SolidEffectiveZero && double.IsFinite(value)))
            throw new ArgumentOutOfRangeException(name);
    }

    private sealed class SolidBoundary
    {
        private readonly List<BrepVertex> _vertices = [];
        private readonly List<BrepEdge> _edges = [];
        private readonly List<BrepLoop> _loops = [];
        private readonly List<BrepFace> _faces = [];
        private readonly Dictionary<(BrepVertexId, BrepVertexId), BrepEdgeId> _lines = [];
        private readonly double _bodyTolerance = Brep.DefaultTolerance;

        public int FaceCount => _faces.Count;
        public int EdgeCount => _edges.Count;
        public int VertexCount => _vertices.Count;

        public SolidBoundary() { }

        public SolidBoundary(double tolerance) => _bodyTolerance = tolerance;

        public SolidBoundary(Brep source)
        {
            _bodyTolerance = source.Tolerance;
            _vertices.AddRange(source.Vertices);
            _edges.AddRange(source.Edges);
            _loops.AddRange(source.Loops);
            _faces.AddRange(source.Faces);
        }

        public BrepVertexId AddVertex(Point3d point, bool allowCoincident = false)
        {
            var vertex = new BrepVertex(point);
            if (!point.IsFinite || (!allowCoincident && _vertices.Contains(vertex)))
                throw new ArithmeticException("A solid corner is nonfinite or collapses at the available coordinate precision.");
            var id = new BrepVertexId(_vertices.Count);
            _vertices.Add(vertex);
            return id;
        }

        public BrepEdgeId AddRim(BSplineCurve curve, bool closed, ICurve3d? label = null)
        {
            var start = AddVertex(curve.ControlPoints[0]);
            var end = closed ? start : AddVertex(curve.ControlPoints[^1]);
            return AddEdge(curve, new(curve.DomainStart, curve.DomainEnd), start, end, label);
        }

        public BrepEdgeId AddSplineEdge(BSplineCurve curve, BrepVertexId start, BrepVertexId end) =>
            AddEdge(curve, new(curve.DomainStart, curve.DomainEnd), start, end);

        public BrepEdgeId AddEdge(ICurve3d curve, ParameterInterval interval, BrepVertexId start, BrepVertexId end, ICurve3d? label = null)
        {
            var id = new BrepEdgeId(_edges.Count);
            _edges.Add(new(curve, interval, start, end) { CurveLabel = label });
            return id;
        }

        public BrepEdge GetEdge(BrepEdgeId edge) => _edges[edge.Index];
        public Point3d GetPoint(BrepVertexId vertex) => _vertices[vertex.Index].Point;
        public BrepVertexId Start(BrepEdgeId edge) => _edges[edge.Index].StartVertex!.Value;

        public BrepVertexId End(BrepEdgeId edge) => _edges[edge.Index].EndVertex!.Value;

        public BSplineCurve GetSplineEdge(BrepEdgeId edge) => (BSplineCurve)_edges[edge.Index].Curve;

        public void SetRayTraversal(Vector3d direction)
        {
            // Native box edges run along the positive frame axes. The managed curve direction follows its first trim.
            for (var i = 0; i < _edges.Count; i++)
            {
                var edge = _edges[i];
                var chord = GetPoint(edge.EndVertex!.Value).OffsetFrom(GetPoint(edge.StartVertex!.Value));
                if (chord.TryNormalizeDirection(out var tangent))
                    _edges[i] = edge with { RayTraversalIsReversed = tangent.Dot(direction) < 0 };
            }
        }

        public void SetBoxEdgeOrder()
        {
            // box_faces stitches distinct face boundaries. Record the surviving
            // edge order and primary coedges while retaining the managed edge IDs.
            ReadOnlySpan<(int From, int To, int Face, bool Same)> stitched =
            [
                (5, 6, 1, true), (7, 6, 1, false),
                (0, 3, 2, true), (4, 7, 2, false),
                (1, 2, 3, true), (2, 6, 3, true),
                (0, 4, 4, false), (0, 1, 4, true),
                (1, 5, 4, true), (4, 5, 4, false),
                (3, 7, 5, false), (3, 2, 5, true),
            ];
            for (var i = 0; i < stitched.Length; i++)
            {
                var (from, to, face, same) = stitched[i];
                var forward = _lines.TryGetValue((new(from), new(to)), out var id);
                if (!forward)
                    id = _lines[(new(to), new(from))];
                _edges[id.Index] = _edges[id.Index] with { HeldEdgeOrder = new(i, new(face), same == forward) };
            }
        }

        public BrepEdgeId SplitEdge(BrepEdgeId id, BrepVertexId vertex, double fraction)
        {
            var edge = _edges[id.Index];
            var parameter = edge.Interval.Evaluate(fraction);
            _edges[id.Index] = edge with { Interval = new(edge.Interval.Min, parameter), EndVertex = vertex };
            var second = AddEdge(edge.Curve, new(parameter, edge.Interval.Max), vertex, edge.EndVertex!.Value, edge.CurveLabel);
            _edges[second.Index] = _edges[second.Index] with { MassAttribute = edge.MassAttribute };
            for (var i = 0; i < _loops.Count; i++)
            {
                var loop = _loops[i];
                if (!loop.Edges.ToArray().Any(use => use.Edge == id))
                    continue;
                var trims = new List<BrepTrim>();
                for (var j = 0; j < loop.TrimCount; j++)
                {
                    var trim = loop.GetTrim(j);
                    if (trim.Edge != id)
                    {
                        trims.Add(trim);
                        continue;
                    }
                    var a = trim with { ParameterCurve = new NormalizedCurveSpan(trim.ParameterCurve, 0, fraction) };
                    var b = trim with { Edge = second, ParameterCurve = new NormalizedCurveSpan(trim.ParameterCurve, fraction, 1) };
                    trims.Add(trim.IsReversed ? b : a);
                    trims.Add(trim.IsReversed ? a : b);
                }
                _loops[i] = new(trims.ToArray());
            }
            return second;
        }

        public BrepEdgeUse LineUse(BrepVertexId start, BrepVertexId end, Point3d uvStart, Point3d uvEnd)
        {
            if (_lines.TryGetValue((start, end), out var id))
                return new(id, false, new LineSegment3d(uvStart, uvEnd));
            if (_lines.TryGetValue((end, start), out id))
                return new(id, true, new LineSegment3d(uvEnd, uvStart));
            id = new(_edges.Count);
            _lines.Add((start, end), id);
            _edges.Add(new(new LineSegment3d(_vertices[start.Index].Point, _vertices[end.Index].Point), new(0, 1), start, end));
            return new(id, false, new LineSegment3d(uvStart, uvEnd));
        }

        public void AddRectangle(Vector3d x, Vector3d y, Bounds2d bounds, BrepVertexId a, BrepVertexId b,
            BrepVertexId c, BrepVertexId d, Point3d? origin = null, bool firstSideIsReversed = false)
        {
            var frame = MakeFrame(origin ?? _vertices[a.Index].Point, x, y);
            var plane = new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis);
            Point3d uvA = new(bounds.Min.X, bounds.Min.Y, 0), uvB = new(bounds.Max.X, bounds.Min.Y, 0);
            Point3d uvC = new(bounds.Max.X, bounds.Max.Y, 0), uvD = new(bounds.Min.X, bounds.Max.Y, 0);
            AddPlanarFace(plane, bounds,
                [[LineUse(a, b, uvA, uvB), LineUse(b, c, uvB, uvC), LineUse(c, d, uvC, uvD), LineUse(d, a, uvD, uvA)]],
                firstSideIsReversed);
        }

        public void AddFace(BSplineSurface surface, params BrepEdgeUse[][] loops) => AddFace(surface, false, loops);

        public void AddLabeledFace(BSplineSurface surface, IBrepFaceLabel? label, params BrepEdgeUse[][] loops) =>
            AddFaceCore(surface, false, loops, label);

        private void AddFace(BSplineSurface surface, bool firstSideIsReversed, params BrepEdgeUse[][] loops) =>
            AddFaceCore(surface, firstSideIsReversed, loops, null);

        private void AddFaceCore(BSplineSurface surface, bool firstSideIsReversed, BrepEdgeUse[][] loops, IBrepFaceLabel? label)
            => _faces.Add(new(surface, AddBoundaryLoops(loops), firstSideIsReversed, surfaceLabel: label));

        public void AddPlanarFace(PlanarSurface3d plane, Bounds2d domain, BrepEdgeUse[][] loops, bool firstSideIsReversed = false) =>
            _faces.Add(new(plane, domain, AddBoundaryLoops(loops), firstSideIsReversed));

        private BrepLoopId[] AddBoundaryLoops(BrepEdgeUse[][] loops)
        {
            var ids = new BrepLoopId[loops.Length];
            for (var i = 0; i < loops.Length; i++)
            {
                ids[i] = new(_loops.Count);
                _loops.Add(new(loops[i]));
            }
            return ids;
        }

        public void AddTrimmedFace(BSplineSurface surface, BrepTrim[] trims, IBrepFaceLabel? label = null,
            BrepSweepSurface3d? sweep = null)
        {
            var id = new BrepLoopId(_loops.Count);
            _loops.Add(new(trims));
            var face = new BrepFace(surface, [id], firstSideIsReversed: false, surfaceLabel: label);
            _faces.Add(sweep is null ? face : face.WithProceduralSweep(sweep));
        }

        public BrepFaceId AddTrimmedFaceLoops(BSplineSurface surface, BrepTrim[][] loops) =>
            AddTrimmedFaceLoops(surface, Array.ConvertAll(loops, trims => new BrepLoop(trims)));

        public BrepFaceId AddTrimmedFaceLoops(BSplineSurface surface, BrepLoop[] loops) =>
            AddTrimmedFaceLoops(new BrepFace(surface, []), loops);

        public BrepFaceId AddTrimmedFaceLoops(BrepFace support, BrepLoop[] loops)
        {
            var ids = new BrepLoopId[loops.Length];
            for (var i = 0; i < loops.Length; i++)
            {
                ids[i] = new(_loops.Count);
                _loops.Add(loops[i]);
            }
            var face = new BrepFaceId(_faces.Count);
            _faces.Add(support.WithLoops(ids, firstSideIsReversed: false));
            return face;
        }

        public Brep BuildWithShells(BrepShell[] shells, BrepRegion[] regions) =>
            new(_vertices.ToArray(), _edges.ToArray(), _loops.ToArray(), _faces.ToArray(), shells, regions, tolerance: _bodyTolerance);

        public Brep Build(bool reverseExterior = false, bool closed = true)
        {
            var exterior = new BrepFaceUse[_faces.Count];
            var interior = new BrepFaceUse[_faces.Count];
            for (var i = 0; i < _faces.Count; i++)
            {
                exterior[i] = new(new(i), reverseExterior);
                interior[i] = new(new(i), !reverseExterior);
            }
            if (!closed)
                return new(_vertices.ToArray(), _edges.ToArray(), _loops.ToArray(), _faces.ToArray(),
                    [new(new(0), [.. exterior, .. interior])], [new(true, [new(0)])], tolerance: _bodyTolerance);
            return new(_vertices.ToArray(), _edges.ToArray(), _loops.ToArray(), _faces.ToArray(),
                [new(new(0), exterior), new(new(1), interior)], [new(true, [new(0)]), new(false, [new(1)])], tolerance: _bodyTolerance);
        }

        public Brep BuildSweep(bool orientClosedRegions = false)
        {
            var vertices = _vertices.ToArray();
            var boundaryEdges = _edges.ToArray();
            var loops = _loops.ToArray();
            var faces = _faces.ToArray();
            var geometry = orientClosedRegions
                ? new Brep(vertices, boundaryEdges, loops, faces, [], [], tolerance: _bodyTolerance)
                : null;
            var neighbors = new List<int>[_edges.Count];
            var faceEdges = new int[_faces.Count][];
            for (var i = 0; i < _faces.Count; i++)
            {
                var edges = new List<int>();
                foreach (var loop in _faces[i].Loops)
                    foreach (var use in _loops[loop.Index].Edges)
                    {
                        edges.Add(use.Edge.Index);
                        (neighbors[use.Edge.Index] ??= []).Add(i);
                    }
                faceEdges[i] = edges.ToArray();
            }

            var shells = new List<BrepShell>();
            var exterior = new List<BrepShellId>();
            var regions = new List<BrepRegion> { null! };
            var visited = new bool[_faces.Count];
            for (var seed = 0; seed < _faces.Count; seed++)
            {
                if (visited[seed])
                    continue;
                var connected = new List<int> { seed };
                visited[seed] = true;
                var closed = true;
                for (var i = 0; i < connected.Count; i++)
                    foreach (var edge in faceEdges[connected[i]])
                    {
                        closed &= neighbors[edge].Count == 2;
                        foreach (var face in neighbors[edge])
                            if (!visited[face])
                            {
                                visited[face] = true;
                                connected.Add(face);
                            }
                    }

                var front = connected.Select(index => new BrepFaceUse(new(index), false)).ToArray();
                var back = connected.Select(index => new BrepFaceUse(new(index), true)).ToArray();
                if (closed && geometry is not null && geometry.GetShellVolumeSign(front) < 0)
                    (front, back) = (back, front);
                exterior.Add(new(shells.Count));
                shells.Add(new(new(0), closed ? front : [.. front, .. back]));
                if (closed)
                {
                    shells.Add(new(new(regions.Count), back));
                    regions.Add(new(false, [new(shells.Count - 1)]));
                }
            }
            regions[0] = new(true, exterior.ToArray());
            return new(vertices, boundaryEdges, loops, faces, shells.ToArray(), regions.ToArray(), tolerance: _bodyTolerance);
        }

        public Brep BuildClosedPathSweep(SweepProfile profile, int bands)
        {
            var loopCount = profile.LoopSizes.Length;
            var shells = new BrepShell[2 * loopCount];
            var regionShells = Enumerable.Range(0, loopCount + 1).Select(_ => new List<BrepShellId>()).ToArray();
            var voidRegions = new bool[loopCount + 1];
            voidRegions[0] = true;
            var firstFace = 0;
            var loop = 0;
            foreach (var regionSize in profile.RegionSizes)
                for (var i = 0; i < regionSize; i++, loop++)
                {
                    var inner = loop + 1;
                    var outer = profile.LoopParents[loop] + 1;
                    var hole = i != 0;
                    voidRegions[inner] = hole;
                    var width = profile.LoopSizes[loop];
                    var front = new BrepFaceUse[bands * width];
                    var back = new BrepFaceUse[front.Length];
                    for (var band = 0; band < bands; band++)
                        for (var j = 0; j < width; j++)
                        {
                            var face = new BrepFaceId(band * profile.Edges.Length + firstFace + j);
                            front[band * width + j] = new(face, false);
                            back[band * width + j] = new(face, true);
                        }
                    AddShell(hole ? inner : outer, 2 * loop, front);
                    AddShell(hole ? outer : inner, 2 * loop + 1, back);
                    firstFace += width;
                }
            var regions = new BrepRegion[regionShells.Length];
            for (var i = 0; i < regions.Length; i++)
                regions[i] = new(i == 0, regionShells[i].ToArray(), voidRegions[i]);
            return new(_vertices.ToArray(), _edges.ToArray(), _loops.ToArray(), _faces.ToArray(), shells, regions, tolerance: _bodyTolerance);

            void AddShell(int region, int index, BrepFaceUse[] faces)
            {
                shells[index] = new(new(region), faces);
                regionShells[region].Add(new(index));
            }
        }
    }
}
