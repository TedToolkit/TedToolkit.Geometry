// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmStitch::UnifyNormals and SmEdgeuse::EvaluateBinormal in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The snapshot with unified face normals and the face IDs whose surface axes were exchanged.</summary>
public sealed class BrepNormalOrientationResult
{
    private readonly BrepFaceId[] _flippedFaces;

    internal BrepNormalOrientationResult(Brep body, BrepFaceId[] flippedFaces)
    {
        Body = body;
        _flippedFaces = flippedFaces;
    }

    /// <summary>Gets the result snapshot. The face IDs are the same as in the input.</summary>
    public Brep Body { get; }

    /// <summary>Gets the flipped faces in face-ID order.</summary>
    public ReadOnlySpan<BrepFaceId> FlippedFaces => _flippedFaces;
}

public static partial class BrepStitcher
{
    /// <summary>Orients face supports relative to the UV orientation of a seed face.</summary>
    /// <param name="source">The snapshot containing the seed and its neighbors.</param>
    /// <param name="seed">The face whose current UV orientation is used as the reference.</param>
    /// <param name="samplesPerEdge">The number of interior samples used to find unsewn neighbors. Zero follows shared edges.</param>
    /// <param name="tolerance">The finite nonnegative distance for matching separate boundaries in model units.</param>
    /// <returns>The snapshot and the face IDs whose surface axes were exchanged.</returns>
    /// <remarks>A flip swaps the support's U and V axes, swaps the trim coordinates,
    /// and reverses its loops. Shell uses retain their physical side. The operation
    /// can traverse separate adjacent sheets without joining their topology.</remarks>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The seed, sample count, or tolerance is invalid.</exception>
    public static BrepNormalOrientationResult UnifyNormals(Brep source, BrepFaceId seed,
        int samplesPerEdge = 10, double tolerance = 1e-5)
    {
        ArgumentNullException.ThrowIfNull(source);
        if ((uint)seed.Index >= (uint)source.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(seed));
        ArgumentOutOfRangeException.ThrowIfNegative(samplesPerEdge);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        return new NormalPropagation(source, samplesPerEdge, tolerance).Run(seed);
    }

    internal static Brep FlipFaces(Brep source, BrepFaceId[] flipped, bool preserveSpatialSides = true)
    {
        var faces = source.Faces.ToArray();
        var loops = source.Loops.ToArray();
        var changed = flipped.ToHashSet();
        foreach (var id in flipped)
        {
            var face = faces[id.Index];
            foreach (var loop in face.Loops)
            {
                var original = source.GetLoop(loop);
                var mapped = new BrepTrim[original.TrimCount];
                for (var i = 0; i < mapped.Length; i++)
                {
                    var trim = original.GetTrim(mapped.Length - 1 - i);
                    mapped[i] = trim with
                    {
                        IsReversed = !trim.IsReversed,
                        ParameterCurve = TransposeTrim(trim.ParameterCurve),
                    };
                }
                loops[loop.Index] = new(mapped, original.Vertex);
            }
            faces[id.Index] = face.SwapParameterAxes(preserveSpatialSides);
        }

        var shells = source.Shells.ToArray();
        // A turn changes the spatial meaning of each side in its existing slot.
        if (preserveSpatialSides)
        {
            for (var i = 0; i < shells.Length; i++)
            {
                var shell = shells[i];
                var sides = shell.Faces.ToArray();
                if (sides.Any(side => changed.Contains(side.Face)))
                    shells[i] = new(shell.Region, sides.Select(side =>
                        changed.Contains(side.Face) ? side with { IsReversed = !side.IsReversed } : side).ToArray(),
                        shell.WireEdges.ToArray(), shell.Vertex, shell.AuthoredFaces.Length);
            }
        }
        return new(source.Vertices.ToArray(), source.Edges.ToArray(), loops, faces, shells, source.Regions.ToArray(),
            tolerance: source.Tolerance);
    }

    private static ICurve3d TransposeTrim(ICurve3d curve) => curve switch
    {
        TransposedTrim transposed => transposed.Source,
        BoundedUvCurve bounded => new BoundedUvCurve(TransposeTrim(bounded.Source), bounded.Interval),
        NormalizedCurveSpan span => span.MapSource(TransposeTrim),
        LineSegment3d line => new LineSegment3d(SwapTrimPoint(line.Start), SwapTrimPoint(line.End)),
        Polyline3d polyline => new Polyline3d(Array.ConvertAll(polyline.Points.ToArray(), SwapTrimPoint)),
        Circle3d circle => new Circle3d(TransposeTrimFrame(circle.Frame), circle.Radius),
        Ellipse3d ellipse => new Ellipse3d(TransposeTrimFrame(ellipse.Frame), ellipse.XRadius, ellipse.YRadius),
        BSplineCurve spline => BSplineCurve.CreateUnclamped(spline.Degree, Array.ConvertAll(spline.ControlPoints.ToArray(), SwapTrimPoint),
            spline.Knots, spline.Weights),
        HomogeneousBSplineCurve spline => new HomogeneousBSplineCurve(spline.Degree,
            Array.ConvertAll(spline.ControlPoints.ToArray(), point => new HomogeneousPoint3d(SwapTrimVector(point.Numerator), point.Weight)),
            spline.Knots),
        BSplineCurve2d spline => new BSplineCurve2d(spline.Degree,
            Array.ConvertAll(spline.ControlPoints.ToArray(), point => new Point2d(point.Y, point.X)), spline.Knots),
        HomogeneousBSplineCurve2d spline => new HomogeneousBSplineCurve2d(spline.Degree,
            Array.ConvertAll(spline.ControlPoints.ToArray(), point => new HomogeneousPoint2d(new(point.Numerator.Y, point.Numerator.X), point.Weight)),
            spline.Knots),
        _ => new TransposedTrim(curve),
    };

    private static Point3d SwapTrimPoint(Point3d point) => new(point.Y, point.X, point.Z);

    private static Vector3d SwapTrimVector(Vector3d vector) => new(vector.Y, vector.X, vector.Z);

    private static Frame3d TransposeTrimFrame(Frame3d frame) =>
        Frame3d.TryReadOrthonormalAxes(SwapTrimPoint(frame.Origin), SwapTrimVector(frame.XAxis), SwapTrimVector(frame.YAxis), out var result)
            ? result : throw new ArithmeticException("The transposed trim frame is invalid.");

    private sealed class TransposedTrim(ICurve3d curve) : ICurve3d
    {
        public ICurve3d Source { get; } = curve;
        public double DomainStart => Source.DomainStart;
        public double DomainEnd => Source.DomainEnd;

        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
        {
            var jet = Source.EvaluateJet(parameter, side);
            return new(SwapTrimPoint(jet.Position), SwapTrimVector(jet.FirstDerivative), SwapTrimVector(jet.SecondDerivative),
                jet.ThirdDerivative is { } third ? SwapTrimVector(third) : null);
        }
    }

    private sealed class NormalPropagation
    {
        private static readonly double ParallelCosine = Math.Cos(5 * Math.PI / 180);
        private readonly Brep _source;
        private readonly int _samplesPerEdge;
        private readonly double _tolerance;
        private readonly OrientationUse[][][] _faceLoops;
        private readonly List<OrientationUse>?[] _edgeUses;
        private readonly bool?[] _flip;
        private readonly Stack<BrepFaceId> _pending = new();
        private readonly SpatialTree<OrientationUse>? _boundary;
        private readonly List<OrientationUse> _unindexed = [];

        public NormalPropagation(Brep source, int samplesPerEdge, double tolerance)
        {
            _source = source;
            _samplesPerEdge = samplesPerEdge;
            _tolerance = tolerance;
            _faceLoops = new OrientationUse[source.Faces.Length][][];
            _edgeUses = new List<OrientationUse>?[source.Edges.Length];
            _flip = new bool?[source.Faces.Length];
            for (var i = 0; i < _faceLoops.Length; i++)
            {
                var loops = source.Faces[i].Loops;
                var face = new OrientationUse[loops.Length][];
                for (var j = 0; j < loops.Length; j++)
                {
                    var uses = source.GetLoop(loops[j]).Edges;
                    var edges = new OrientationUse[uses.Length];
                    for (var k = 0; k < uses.Length; k++)
                    {
                        var use = uses[k];
                        var entry = new OrientationUse(new(i), use);
                        edges[k] = entry;
                        (_edgeUses[use.Edge.Index] ??= []).Add(entry);
                    }
                    face[j] = edges;
                }
                _faceLoops[i] = face;
            }
            if (samplesPerEdge > 0)
                _boundary = IndexBoundary();
        }

        public BrepNormalOrientationResult Run(BrepFaceId seed)
        {
            Propagate(seed);
            var flipped = FlippedFaces();
            return flipped.Length > 0 ? new(FlipFaces(_source, flipped), flipped) : new(_source, []);
        }

        private BrepFaceId[] FlippedFaces() => Enumerable.Range(0, _flip.Length).Where(i => _flip[i] == true)
            .Select(i => new BrepFaceId(i)).ToArray();

        private void Propagate(BrepFaceId seed)
        {
            Visit(seed, flip: false);
            while (_pending.TryPop(out var face))
            {
                var flip = _flip[face.Index]!.Value;
                foreach (var uses in _faceLoops[face.Index])
                    for (var i = 0; i < uses.Length; i++)
                    {
                        var use = uses[flip ? uses.Length - 1 - i : i];
                        var reverse = use.Use.IsReversed ^ flip;
                        var radial = _edgeUses[use.Use.Edge.Index]!;
                        if (radial.Count == 2)
                        {
                            var mate = ReferenceEquals(use, radial[0]) ? radial[1] : radial[0];
                            Visit(mate.Face, reverse == mate.Use.IsReversed);
                        }
                        else if (_samplesPerEdge > 0)
                            FindUnsewnNeighbors(use, reverse);
                    }
            }
        }

        private void Visit(BrepFaceId face, bool flip)
        {
            if (_flip[face.Index].HasValue)
                return;
            _flip[face.Index] = flip;
            _pending.Push(face);
        }

        private SpatialTree<OrientationUse>? IndexBoundary()
        {
            var entries = new List<(Bounds3d Bounds, OrientationUse Use)>();
            var bounds = Bounds3d.Empty;
            foreach (var uses in _edgeUses)
                if (uses is { Count: 1 })
                {
                    var use = uses[0];
                    var enclosure = EdgeBounds(_source.GetEdge(use.Use.Edge));
                    if (!enclosure.IsValid)
                    {
                        _unindexed.Add(use);
                        continue;
                    }
                    bounds = bounds.Union(enclosure);
                    entries.Add((enclosure, use));
                }
            if (entries.Count == 0)
                return null;
            var tree = new SpatialTree<OrientationUse>(bounds) { MaximumEntriesPerNode = Math.Max(500, entries.Count / 10) };
            foreach (var (enclosure, use) in entries)
                tree.Add(enclosure, use);
            return tree;
        }

        private void FindUnsewnNeighbors(OrientationUse from, bool reversed)
        {
            if (_boundary is null && _unindexed.Count == 0)
                return;
            var edge = _source.GetEdge(from.Use.Edge);
            for (var i = 0; i < _samplesPerEdge; i++)
            {
                var sample = (i + 1d) / (_samplesPerEdge + 2d);
                var fraction = reversed ? 1 - sample : sample;
                var jet = edge.Curve.EvaluateJet(edge.Interval.Evaluate(fraction), SplineKnotSide.Right);
                if (!jet.FirstDerivative.TryNormalizeDirection(out var direction))
                    continue;
                var tangent = reversed ? direction.Scale(-1) : direction;
                var box = new Bounds3d(jet.Position).Expand(_tolerance);
                var candidates = _boundary?.Query(box).Select(entry => entry.Item!) ?? [];
                Vector3d? interior = null;
                foreach (var candidate in candidates.Concat(_unindexed))
                {
                    if (_flip[candidate.Face.Index].HasValue)
                        continue;
                    var target = _source.GetEdge(candidate.Use.Edge);
                    if (FindDrop(target, jet.Position) is not { } drop ||
                        !target.Interval.TryInvert(drop.Parameters.Min, out var other) || other < .02 || other > .98)
                        continue;
                    var derivative = target.Curve.EvaluateJet(drop.Parameters.Min, drop.Side).FirstDerivative;
                    if (!derivative.TryNormalizeDirection(out var targetDirection))
                        continue;
                    var oriented = candidate.Use.IsReversed ? targetDirection.Scale(-1) : targetDirection;
                    var dot = tangent.Dot(oriented);
                    if (Math.Abs(dot) < ParallelCosine)
                        continue;
                    interior ??= Interior(from, fraction, direction);
                    var candidateInterior = Interior(candidate, other, targetDirection);
                    if (interior is { } sourceInward && candidateInterior is { } inward &&
                        sourceInward.Dot(inward) <= 1e-14)
                        Visit(candidate.Face, dot > 0);
                }
            }
        }

        private CurvePointSolution? FindDrop(BrepEdge edge, Point3d point)
        {
            var range = edge.Interval;
            try
            {
                return edge.Curve.DropPoint(point, new(CurvePointQuery.Intersect, _tolerance), range).Solution;
            }
            catch (NotSupportedException)
            {
                var options = new CurvePointSearchOptions(CurvePointQuery.Closest, SingleResult: true);
                CurvePointSolution? closest = null;
                for (var i = 0; i <= 8; i++)
                    if (BSplineCurve.SolveLocalPointExtremum(edge.Curve, point, range.Evaluate(i / 8d), options, range) is { } drop &&
                        drop.Distance <= _tolerance && (closest is null || drop.Distance < closest.Value.Distance))
                        closest = drop;
                return closest;
            }
        }

        private Vector3d? Interior(OrientationUse entry, double fraction, Vector3d intrinsicDirection)
        {
            var curve = entry.Use.ParameterCurve;
            var parameters = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, fraction));
            var surface = _source.GetFace(entry.Face).Surface;
            var u = Math.Clamp(parameters.X, surface.DomainU.Start, surface.DomainU.End);
            var v = Math.Clamp(parameters.Y, surface.DomainV.Start, surface.DomainV.End);
            var tangent = entry.Use.IsReversed ? intrinsicDirection.Scale(-1) : intrinsicDirection;
            return surface.TryEvaluateNormal(u, v, out var normal) && normal.Cross(tangent).TryNormalizeDirection(out var interior)
                ? interior : null;
        }

        private static Bounds3d EdgeBounds(BrepEdge edge)
        {
            switch (edge.Curve)
            {
                case LineSegment3d or Line3d:
                    return new(edge.Curve.Evaluate(edge.Interval.Min), edge.Curve.Evaluate(edge.Interval.Max));
                case BSplineCurve spline:
                    var bounds = Bounds3d.Empty;
                    foreach (var control in spline.ControlPoints)
                        bounds = bounds.Include(control);
                    return bounds;
                case Circle3d circle:
                    return EncloseEllipse(circle.Frame, circle.Radius, circle.Radius);
                case CircularArc3d arc:
                    return EncloseEllipse(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius);
                case Ellipse3d ellipse:
                    return EncloseEllipse(ellipse.Frame, ellipse.XRadius, ellipse.YRadius);
                case EllipticalArc3d arc:
                    return EncloseEllipse(arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius);
                case HermiteCurve3d hermite:
                    return hermite.GetBounds(edge.Interval);
                default:
                    return Bounds3d.Empty;
            }
        }

        private static Bounds3d EncloseEllipse(Frame3d frame, double a, double b)
        {
            var u = frame.XAxis.Scale(a);
            var v = frame.YAxis.Scale(b);
            var radius = new Vector3d(double.Hypot(u.X, v.X), double.Hypot(u.Y, v.Y), double.Hypot(u.Z, v.Z));
            return new(frame.Origin.Along(radius, -1), frame.Origin.Along(radius, 1));
        }

        private sealed record OrientationUse(BrepFaceId Face, BrepEdgeUse Use);
    }
}
