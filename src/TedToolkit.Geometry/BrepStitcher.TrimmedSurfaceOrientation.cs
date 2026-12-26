// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBrep::OrientTrimmedSurfaces and SmFaceuse::CollectAdjacentFaceuses, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The result of orienting trimmed surface charts.</summary>
/// <param name="Body">The snapshot with the selected support charts and their trims transposed.</param>
/// <param name="MaybeNotClosedSolid">Whether ray parity or face-side adjacency was inconclusive.
/// A false value is not a topological closure test.</param>
public sealed record BrepTrimmedSurfaceOrientationResult(Brep Body, bool MaybeNotClosedSolid);

public static partial class BrepStitcher
{
    /// <summary>Orients the trimmed surface charts of a B-rep without sewing its boundaries.</summary>
    /// <param name="source">The B-rep whose charts are considered.</param>
    /// <param name="normalsOutward">Whether a same-region component uses the outward side as its ray-vote reference.</param>
    /// <param name="unifyOnly">Whether to use oriented adjacency alone and skip parity and region tests.</param>
    /// <param name="modelTolerance">The positive finite model-space distance for grouping intersections.</param>
    /// <param name="preferredUvSwaps">Face IDs whose UV transposition is considered before orientation voting.</param>
    /// <returns>The oriented snapshot and whether evidence for closed-solid orientation was inconclusive.</returns>
    /// <remarks>In the geometric mode, different-region faces use the exterior rule. For same-region faces,
    /// ray parity chooses the reference side. Connected faces use a majority of chart orientations to select the flips.</remarks>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The model tolerance or a preferred face ID is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometric search exceeds available precision.</exception>
    public static BrepTrimmedSurfaceOrientationResult OrientTrimmedSurfaces(Brep source, bool normalsOutward = true,
        bool unifyOnly = false, double modelTolerance = 1e-5, ReadOnlySpan<BrepFaceId> preferredUvSwaps = default)
    {
        ArgumentNullException.ThrowIfNull(source);
        ValidateOrientationTolerance(modelTolerance);
        return new TrimmedSurfaceOrientation(source, normalsOutward, unifyOnly, modelTolerance,
            ReadPreferredUvSwaps(source, preferredUvSwaps)).Run();
    }

    /// <summary>Assembles B-rep snapshots and orients their trimmed surface charts without sewing the assembly.</summary>
    /// <param name="sources">The snapshots in assembly order.</param>
    /// <param name="normalsOutward">Whether a same-region component uses the outward side as its ray-vote reference.</param>
    /// <param name="unifyOnly">Whether to use oriented adjacency alone and skip parity and region tests.</param>
    /// <param name="modelTolerance">The positive finite model-space distance for grouping intersections.</param>
    /// <param name="preferredUvSwaps">Face IDs in the assembled order whose UV transposition is considered before orientation voting.</param>
    /// <returns>The assembled and oriented snapshot and its orientation diagnostic.</returns>
    /// <exception cref="ArgumentNullException">An input is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The model tolerance or a preferred face ID is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometric search exceeds available precision.</exception>
    public static BrepTrimmedSurfaceOrientationResult OrientTrimmedSurfaces(ReadOnlySpan<Brep> sources, bool normalsOutward = true,
        bool unifyOnly = false, double modelTolerance = 1e-5, ReadOnlySpan<BrepFaceId> preferredUvSwaps = default)
    {
        ValidateOrientationTolerance(modelTolerance);
        var source = Compose(sources);
        return new TrimmedSurfaceOrientation(source, normalsOutward, unifyOnly, modelTolerance,
            ReadPreferredUvSwaps(source, preferredUvSwaps)).Run();
    }

    private static void ValidateOrientationTolerance(double modelTolerance)
    {
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
    }

    private static HashSet<BrepFaceId>? ReadPreferredUvSwaps(Brep source, ReadOnlySpan<BrepFaceId> preferredUvSwaps)
    {
        if (preferredUvSwaps.IsEmpty)
            return null;
        var preferred = new HashSet<BrepFaceId>(preferredUvSwaps.Length);
        foreach (var face in preferredUvSwaps)
        {
            if ((uint)face.Index >= source.Faces.Length)
                throw new ArgumentOutOfRangeException(nameof(preferredUvSwaps));
            preferred.Add(face);
        }
        return preferred;
    }

    private sealed class TrimmedSurfaceOrientation(Brep source, bool outward, bool unifyOnly, double tolerance,
        HashSet<BrepFaceId>? preferredSwaps)
    {
        private static ReadOnlySpan<double> EdgeSamples => [.234567, .567891, .789123, .156789, .856789];
        private Brep _body = source;
        private readonly bool[] _processed = new bool[source.Faces.Length];
        private readonly List<BrepFaceId> _flipped = [];
        private readonly HashSet<BrepFaceId> _regionFlips = [];
        private FaceSideIncidence? _incidence;
        private double? _rayLength;
        private bool _maybeNotClosed;

        internal BrepTrimmedSurfaceOrientationResult Run()
        {
            var front = new BrepRegionId?[_body.Faces.Length];
            var back = new BrepRegionId?[front.Length];
            foreach (var shell in _body.Shells)
                foreach (var side in shell.Faces)
                    (side.IsReversed ? back : front)[side.Face.Index] = shell.Region;

            for (var i = 0; i < front.Length; i++)
            {
                if (_processed[i])
                    continue;
                _processed[i] = true;
                var face = new BrepFaceId(i);
                if (preferredSwaps?.Contains(face) == true)
                {
                    _body = FlipFaces(_body, [face]);
                    (front[i], back[i]) = (back[i], front[i]);
                    _incidence = null;
                }
                if (!unifyOnly && front[i] is { } positive && back[i] is { } negative && positive != negative)
                {
                    if (!_body.GetRegion(positive).IsExterior)
                    {
                        _flipped.Add(face);
                        _regionFlips.Add(face);
                    }
                    continue;
                }

                var reverse = unifyOnly ? false : VoteOnRayParity(face);
                if (reverse.HasValue)
                    OrientComponent(new(face, reverse.Value));
            }

            var result = _flipped.Count == 0 ? _body : FlipFaces(_body, _flipped.ToArray());
            return new(result, _maybeNotClosed);
        }

        private bool? VoteOnRayParity(BrepFaceId id)
        {
            var face = _body.GetFace(id);
            var region = new FaceUvRegion(_body, face);
            var length = _rayLength ??= CalculateRayLength();
            // Keep the input distinct from the output that normalization clears.
            _ = new Vector3d(1.23456, 2.34567, 3.45678).TryNormalizeDirection(out var oblique);
            var reverse = 0;
            var same = 0;
            var inconsistent = 0;
            foreach (var loop in face.Loops)
                foreach (var trim in _body.GetLoop(loop).Edges)
                    foreach (var at in EdgeSamples)
                    {
                        if (reverse + same == 2 || inconsistent >= 5)
                            goto Finish;
                        var curve = trim.ParameterCurve;
                        var t = double.Lerp(curve.DomainStart, curve.DomainEnd, trim.IsReversed ? 1 - at : at);
                        var jet = curve.EvaluateJet(t, SplineKnotSide.Right);
                        var fixedU = Math.Abs(jet.FirstDerivative.X) > Math.Abs(jet.FirstDerivative.Y);
                        var fixedCoordinate = fixedU ? jet.Position.X : jet.Position.Y;
                        var sample = region.FirstInteriorIsocurveSample(fixedU, fixedCoordinate, EdgeSamples[1]);
                        if (sample is not { } uv || !face.Surface.TryEvaluateNormal(uv.X, uv.Y, out var normal))
                            continue;

                        var point = face.Surface.Evaluate(uv.X, uv.Y);
                        var rayBias = normal.Dot(oblique) < 0 ? oblique.Scale(-1) : oblique;
                        if (!rayBias.Add(normal).TryNormalizeDirection(out var direction))
                            continue;
                        if (!outward)
                            direction = direction.Scale(-1);
                        var forward = CastParity(point, direction, length);
                        var backward = CastParity(point, direction.Scale(-1), length);
                        if (!forward.HasValue || !backward.HasValue || forward == backward)
                        {
                            inconsistent++;
                            continue;
                        }
                        if (forward.Value)
                            reverse++;
                        else
                            same++;
                    }

        Finish:
            _maybeNotClosed |= inconsistent > 0 || reverse == same || reverse > 0 && same > 0;
            return reverse == same ? null : reverse > same;
        }

        private double CalculateRayLength()
        {
            var bounds = Bounds3d.Empty;
            foreach (var face in _body.Faces)
                foreach (var point in face.Surface.ControlPoints)
                    bounds = bounds.Include(point);
            var length = 1.5 * bounds.Size.Length;
            return double.IsFinite(length) ? length : throw new ArithmeticException("The orientation ray length exceeds double precision.");
        }

        private bool? CastParity(Point3d start, Vector3d direction, double length)
        {
            var ray = new Line3d(start, direction);
            var result = _body.IntersectCurve(ray, tolerance, new(0, length), tolerance);
            if (result.Overlaps.Length != 0)
                return null;
            var hits = 0;
            var foundOrigin = false;
            foreach (var point in result.Points)
            {
                if (point.Representative.CurvePoint.OffsetFrom(start).Length <= tolerance)
                    foundOrigin = true;
                else
                    hits++;
            }
            return foundOrigin ? hits % 2 != 0 : null;
        }

        private void OrientComponent(BrepFaceUse seed)
        {
            _incidence ??= new(_body);
            var sides = _incidence.Collect(seed);
            if (HasBothSides(sides))
                sides = _incidence.Collect(seed, limitNormalAngle: true);
            if (HasBothSides(sides))
            {
                _maybeNotClosed = true;
                return;
            }

            var same = sides.Count(side =>
            {
                var reversed = side.IsReversed ^ _regionFlips.Contains(side.Face);
                var preferred = side != seed && preferredSwaps?.Contains(side.Face) == true;
                return reversed == preferred;
            });
            var flipReversed = sides.Count - same <= same;
            foreach (var side in sides)
            {
                var index = side.Face.Index;
                if (_processed[index] && side != seed)
                    continue;
                _processed[index] = true;
                if (side.IsReversed == flipReversed)
                    _flipped.Add(side.Face);
            }
        }

        private static bool HasBothSides(List<BrepFaceUse> sides) =>
            sides.Select(side => side.Face).Distinct().Count() != sides.Count;
    }

    private sealed class FaceSideIncidence
    {
        private const double MaximumNormalAngle = Math.PI * (11d / 12);
        private readonly Brep _body;
        private readonly Dictionary<BrepFaceUse, List<BoundaryUse>> _bySide = [];
        private readonly List<BoundaryUse>?[] _byEdge;

        internal FaceSideIncidence(Brep body)
        {
            _body = body;
            _byEdge = new List<BoundaryUse>?[body.Edges.Length];
            var shellBySide = new Dictionary<BrepFaceUse, BrepShellId>();
            for (var i = 0; i < body.Shells.Length; i++)
                foreach (var side in body.Shells[i].Faces)
                    shellBySide.Add(side, new(i));

            var occurrence = 0;
            for (var i = 0; i < body.Faces.Length; i++)
                foreach (var loop in body.Faces[i].Loops)
                    foreach (var trim in body.GetLoop(loop).Edges)
                    {
                        Add(new(new(i), false), trim, occurrence);
                        Add(new(new(i), true), trim, occurrence);
                        occurrence++;
                    }

            void Add(BrepFaceUse side, BrepEdgeUse trim, int id)
            {
                if (!shellBySide.TryGetValue(side, out var shell))
                    return;
                var use = new BoundaryUse(side, shell, trim, id);
                (_byEdge[trim.Edge.Index] ??= []).Add(use);
                if (!_bySide.TryGetValue(side, out var uses))
                    _bySide.Add(side, uses = []);
                uses.Add(use);
            }
        }

        internal List<BrepFaceUse> Collect(BrepFaceUse seed, bool limitNormalAngle = false)
        {
            var visited = new HashSet<BrepFaceUse> { seed };
            var pending = new Stack<BrepFaceUse>();
            pending.Push(seed);
            var sides = new List<BrepFaceUse> { seed };
            while (pending.TryPop(out var side))
            {
                if (!_bySide.TryGetValue(side, out var uses))
                    continue;
                foreach (var use in uses)
                    if (GetRadialPartner(use) is { } next && (!limitNormalAngle || HasCompatibleNormals(use, next)) &&
                        visited.Add(next.Side))
                    {
                        sides.Add(next.Side);
                        pending.Push(next.Side);
                    }
            }
            return sides;
        }

        private BoundaryUse? GetRadialPartner(BoundaryUse use)
        {
            var candidates = _byEdge[use.Trim.Edge.Index]!.Where(candidate =>
                candidate.Occurrence != use.Occurrence && candidate.Shell == use.Shell &&
                candidate.IsReversed != use.IsReversed).ToArray();
            if (candidates.Length <= 1)
                return candidates.Length == 0 ? null : candidates[0];

            var tangent = EvaluateTangent(use.Trim.Edge, .5);
            if (!TryFrame(use, .5, tangent, out var normal, out var inward))
                return null;
            BoundaryUse? partner = null;
            var closest = double.PositiveInfinity;
            foreach (var other in candidates)
            {
                if (!TryFrame(other, .5, tangent, out _, out var otherInward))
                    continue;
                var angle = Math.Atan2(normal.Dot(otherInward), inward.Dot(otherInward));
                if (angle < -1e-12)
                    angle += Math.Tau;
                if (angle < closest)
                {
                    partner = other;
                    closest = angle;
                }
            }
            return partner;
        }

        private bool HasCompatibleNormals(BoundaryUse first, BoundaryUse second)
        {
            ReadOnlySpan<double> samples = [0, .5, 1];
            foreach (var fraction in samples)
            {
                var tangent = EvaluateTangent(first.Trim.Edge, fraction);
                if (!TryFrame(first, fraction, tangent, out var normal, out _) ||
                    !TryFrame(second, fraction, tangent, out var other, out _) ||
                    normal.Dot(other) < Math.Cos(MaximumNormalAngle))
                    return false;
            }
            return true;
        }

        private Vector3d EvaluateTangent(BrepEdgeId edgeId, double fraction)
        {
            var edge = _body.GetEdge(edgeId);
            var derivative = edge.Curve.EvaluateJet(edge.Interval.Evaluate(fraction),
                fraction == 1 ? SplineKnotSide.Left : SplineKnotSide.Right).FirstDerivative;
            return derivative.TryNormalizeDirection(out var tangent) ? tangent : default;
        }

        private bool TryFrame(BoundaryUse use, double fraction, Vector3d tangent, out Vector3d normal, out Vector3d inward) =>
            _body.TryGetRadialFrame(use.Side, use.Trim, fraction, tangent, out normal, out inward);

        private readonly record struct BoundaryUse(BrepFaceUse Side, BrepShellId Shell, BrepEdgeUse Trim, int Occurrence)
        {
            public bool IsReversed => Trim.IsReversed != Side.IsReversed;
        }
    }
}
