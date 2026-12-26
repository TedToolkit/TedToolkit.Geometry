// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic tracks and trim ranges in solidcore/src/hlr/silhouette.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A projected silhouette from one freeform face or a set of faces sharing an analytic support.</summary>
/// <param name="Face">The freeform face or the first face of the support set in snapshot order.</param>
/// <param name="Geometry">The curve in projection-frame coordinates.</param>
public sealed record BrepProjectedFaceSilhouette(BrepFaceId Face, PlanarCurvePiece Geometry)
{
    /// <summary>Gets the sampled chord deviation in model units, or null for analytic geometry.</summary>
    /// <remarks>The deviation measures chord midpoints on the spatial source before projection.</remarks>
    public double? MaximumSampledDeviation { get; init; }
}

/// <summary>The orthographic silhouettes and the faces whose silhouette search was unsupported.</summary>
/// <param name="Curves">The retained silhouette geometry before occlusion.</param>
/// <param name="UnsupportedFaces">The curved or unreadable faces excluded from the search.</param>
public sealed record BrepProjectedFaceSilhouettes(ImmutableArray<BrepProjectedFaceSilhouette> Curves,
    ImmutableArray<BrepFaceId> UnsupportedFaces);

internal readonly record struct SpatialSilhouetteTrack(ProjectedCurveTrack Source, BrepFaceId Face,
    ImmutableArray<BrepFaceId> IncidentFaces, double? SampledDeviation, bool IsCertifiedSphere = false);

public sealed partial class Brep
{
    /// <summary>Projects the trimmed orthographic silhouettes of cylinders, cones, spheres, and ring tori.</summary>
    /// <param name="frame">The finite orthonormal projection frame whose Z axis points toward the observer.</param>
    /// <param name="cancellationToken">Cancels support recognition and silhouette clipping.</param>
    /// <returns>Analytic or sampled geometry with trimmed ranges and the IDs of unsupported faces.</returns>
    /// <remarks>Faces on the same analytic support share a silhouette. The closed face region includes the trim boundary.
    /// The curves include hidden portions. Planar faces contribute no interior silhouettes. Oblique views of tori
    /// return piecewise-linear splines.</remarks>
    /// <exception cref="ArgumentException">The projection frame is invalid.</exception>
    /// <exception cref="ArithmeticException">The analytic clipping search or projected coordinates exceed available precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepProjectedFaceSilhouettes ProjectFaceSilhouettes(Frame3d frame, CancellationToken cancellationToken = default) =>
        ProjectFaceSilhouettes(frame, includeFreeform: false, cancellationToken);

    /// <summary>Projects trimmed orthographic silhouettes with optional freeform spline contours.</summary>
    /// <param name="frame">The finite orthonormal projection frame whose Z axis points toward the observer.</param>
    /// <param name="includeFreeform">Whether to trace contours of unrecognized spline supports in their UV charts.</param>
    /// <param name="cancellationToken">Cancels support recognition, contour tracing, and clipping.</param>
    /// <returns>Analytic or sampled geometry and the IDs of unsupported faces.</returns>
    /// <remarks>Freeform contours use sign changes in a bounded chart grid. Tangent zeros and components smaller
    /// than a grid cell can be missed. The result includes hidden portions.</remarks>
    /// <inheritdoc cref="ProjectFaceSilhouettes(Frame3d, CancellationToken)" path="/exception"/>
    public BrepProjectedFaceSilhouettes ProjectFaceSilhouettes(Frame3d frame, bool includeFreeform, CancellationToken cancellationToken) =>
        ProjectFaceSilhouettes(frame, includeFreeform, cancellationToken, spatialTracks: null);

    internal ImmutableArray<BrepFaceId> AddSpatialSilhouetteTracks(Frame3d frame, bool includeFreeform, List<SpatialSilhouetteTrack> tracks,
        CancellationToken cancellationToken, OrthographicTrimBoundary?[]? trims = null, bool trace = true) =>
        ProjectFaceSilhouettes(frame, includeFreeform, cancellationToken, tracks, trims, trace).UnsupportedFaces;

    private BrepProjectedFaceSilhouettes ProjectFaceSilhouettes(Frame3d frame, bool includeFreeform, CancellationToken cancellationToken,
        List<SpatialSilhouetteTrack>? spatialTracks, OrthographicTrimBoundary?[]? trims = null, bool trace = true)
    {
        var output = new SilhouetteOutput(spatialTracks);
        var sets = PrepareSilhouetteSets(frame, includeFreeform, cancellationToken, output.Unsupported, trims, trace);
        foreach (var set in sets)
        {
            cancellationToken.ThrowIfCancellationRequested();
            set(output, cancellationToken);
        }
        return new([.. output.Curves.OrderBy(curve => curve.Face.Index)], [.. output.Unsupported.OrderBy(face => face.Index)]);
    }

    internal sealed class SilhouetteOutput(List<SpatialSilhouetteTrack>? tracks)
    {
        internal List<SpatialSilhouetteTrack>? Tracks { get; } = tracks;
        internal List<BrepProjectedFaceSilhouette> Curves { get; } = [];
        internal List<BrepFaceId> Unsupported { get; } = [];
    }

    internal delegate void TraceSilhouetteSet(SilhouetteOutput output, CancellationToken cancellationToken);

    internal List<TraceSilhouetteSet> PrepareSilhouetteSets(Frame3d frame, bool includeFreeform, CancellationToken cancellationToken,
        List<BrepFaceId> unsupported, OrthographicTrimBoundary?[]? trims, bool trace)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!frame.Origin.IsFinite || !frame.IsValid())
            throw new ArgumentException("The projection frame must be finite and orthonormal.", nameof(frame));

        var sets = new List<SilhouetteSupport>();
        var work = new List<TraceSilhouetteSet>();
        for (var index = 0; index < _faces.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(index);
            var face = _faces[index];
            if (face.Plane is not null || face.ProceduralBlend is null && face.Surface.IsPlanar())
                continue;
            try
            {
                if (face.ProceduralBlend is not null || face.SurfaceLabel is TorusFaceLabel torus && torus.MinorRadius >= torus.MajorRadius)
                {
                    unsupported.Add(id);
                    continue;
                }
                var analytic = ReadAnalyticFootSupport(face)?.Surface ?? face.Surface.RecognizeAnalyticSupport(torusClearance: 0);
                FaceUvRegion? region = null;
                OrthographicConeChart? coneChart = null;
                if (analytic is ConeSurface3d cone)
                {
                    region = new(this, face);
                    if (!OrthographicConeChart.TryPrepare(face.Surface, cone, region.Domain, out coneChart))
                        analytic = null;
                }
                if (ReadSilhouetteAxis(analytic) is not { } axis)
                {
                    if (includeFreeform && trace)
                    {
                        var chart = region ?? new FaceUvRegion(this, face);
                        work.Add((output, token) =>
                        {
                            try
                            {
                                var pieces = ProjectFreeformSilhouettes(id, face.Surface, chart, frame, token, output.Tracks);
                                if (output.Tracks is null)
                                    output.Curves.AddRange(pieces);
                            }
                            catch (ArithmeticException)
                            {
                                output.Unsupported.Add(id);
                            }
                        });
                    }
                    else if (!includeFreeform)
                        unsupported.Add(id);
                    continue;
                }
                if (!trace)
                    continue;
                region ??= new(this, face);
                var bounds = face.Surface.GetControlNetBounds();
                var boundary = ReadSilhouetteBoundary(face, cancellationToken);
                var size = bounds.Size.Length;
                var reach = 1e-9 * (1 + size) + 1e-15 * bounds.MaximumMagnitude;
                var set = sets.Find(candidate => candidate.Axis.AgreesWith(axis, size));
                // Nearby supports can share a trace. Analytic accuracy requires the same certified sphere.
                var isCertifiedSphere = analytic is SphereSurface3d && (set is null || set.Axis == axis) &&
                    face is { SurfaceLabel: null or SphereFaceLabel, ProceduralSweep: null, ScrewSweepDefinition: null, DraftedSurface: null };
                var part = new SilhouettePart(id, face.Surface, region, bounds, boundary, reach, trims?[index], isCertifiedSphere, coneChart);
                if (set is null)
                    sets.Add(new(axis, [part]));
                else
                    set.Parts.Add(part);
            }
            catch (ArithmeticException)
            {
                unsupported.Add(id);
            }
        }

        // Retain the preexisting order of freeform charts followed by shared analytic supports.
        foreach (var set in sets)
            work.Add((output, token) => TraceSupport(set, frame, output, token));
        return work;
    }

    private static void TraceSupport(SilhouetteSupport set, Frame3d frame, SilhouetteOutput output, CancellationToken cancellationToken)
    {
        var spatialTracks = output.Tracks;
        var traces = set.Trace(frame.ZAxis, cancellationToken).ToArray();
        var parts = new List<SilhouettePart>(set.Parts.Count);
        var rangesByTrack = Array.ConvertAll(traces, _ => new List<ParameterInterval>());
        foreach (var part in set.Parts)
        {
            var clips = Array.ConvertAll(traces, track => part.Clip(track, cancellationToken));
            if (Array.Exists(clips, clip => clip is null))
            {
                // Keep every track from an independently resolved face and discard this face's partial result.
                output.Unsupported.Add(part.Face);
                continue;
            }
            parts.Add(part);
            for (var i = 0; i < clips.Length; i++)
                if (clips[i] is { } resolved)
                    rangesByTrack[i].AddRange(resolved);
        }
        if (parts.Count == 0)
            return;
        var incident = spatialTracks is null ? default : parts.Select(part => part.Face).ToImmutableArray();
        var isCertifiedSphere = spatialTracks is not null && parts.TrueForAll(part => part.IsCertifiedSphere);
        var owner = parts[0].Face;
        for (var index = 0; index < traces.Length; index++)
        {
            var track = traces[index];
            var candidate = track.Curve;
            var ranges = rangesByTrack[index];
            ranges.Sort(static (a, b) => a.Min.CompareTo(b.Min));
            var resolution = 1e-12 * (candidate.DomainEnd - candidate.DomainStart);
            var merged = new List<ParameterInterval>();
            foreach (var range in ranges)
            {
                if (merged.Count > 0 && range.Min <= merged[^1].Max + resolution)
                    merged[^1] = new(merged[^1].Min, Math.Max(merged[^1].Max, range.Max));
                else
                    merged.Add(range);
            }
            if (candidate is Circle3d && merged.Count > 1 &&
                merged[0].Min == candidate.DomainStart && merged[^1].Max == candidate.DomainEnd)
            {
                merged[^1] = new(merged[^1].Min, merged[0].Max + Math.Tau);
                merged.RemoveAt(0);
            }
            foreach (var range in merged)
            {
                var min = range.Min;
                var max = range.Max;
                if (max - min <= resolution)
                    continue;
                var piece = candidate switch
                {
                    Circle3d circle => ProjectSilhouetteCircle(circle, min, max, frame),
                    Polyline3d chords => ProjectSilhouetteChords(chords, min, max, frame),
                    _ => MakeSilhouetteLine(ToSilhouettePlane(frame, candidate.Evaluate(min)),
                        ToSilhouettePlane(frame, candidate.Evaluate(max))),
                };
                if (piece is not null)
                {
                    if (spatialTracks is null)
                        output.Curves.Add(new(owner, piece) { MaximumSampledDeviation = track.SampledDeviation });
                    else
                    {
                        if (max > candidate.DomainEnd)
                        {
                            spatialTracks.Add(new(new(candidate, new(min, candidate.DomainEnd)), owner, incident,
                                track.SampledDeviation, isCertifiedSphere));
                            spatialTracks.Add(new(new(candidate, new(candidate.DomainStart, max - Math.Tau)), owner, incident,
                                track.SampledDeviation, isCertifiedSphere));
                        }
                        else
                            spatialTracks.Add(new(new(candidate, range), owner, incident, track.SampledDeviation, isCertifiedSphere));
                    }
                }
            }
        }
    }

    private Point3d[] ReadSilhouetteBoundary(BrepFace face, CancellationToken cancellationToken)
    {
        var (vertices, edges) = GetFaceBoundary(face);
        var points = new List<Point3d>();
        foreach (var vertex in vertices)
            points.Add(GetVertex(vertex).Point);
        foreach (var id in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            if (edge.Curve is not { } curve)
                continue;
            for (var i = 0; i <= 32; i++)
                points.Add(curve.Evaluate(double.Lerp(edge.Interval.Min, edge.Interval.Max, i / 32d)));
        }
        return points.ToArray();
    }

    private static Point2d ToSilhouettePlane(Frame3d frame, Point3d point)
    {
        var local = frame.ToLocal(point);
        if (!(double.IsFinite(local.X) && double.IsFinite(local.Y)))
            throw new ArithmeticException("The projected silhouette exceeds double precision.");
        return new(local.X, local.Y);
    }

    internal static PlanarCurvePiece? ProjectSilhouetteCircle(Circle3d circle, double min, double max, Frame3d frame)
    {
        var center = ToSilhouettePlane(frame, circle.Center);
        var radial = ToSilhouettePlane(frame, circle.Evaluate(min)).OffsetFrom(center);
        var alignment = circle.Frame.ZAxis.Dot(frame.ZAxis);
        if (Math.Abs(alignment) > .5)
        {
            var angle = Math.Atan2(radial.Y, radial.X);
            return PlanarOutline.TidySilhouette(
                [new PlanarCurvePiece.Segment(new ProfileArc(center, circle.Radius, angle, Math.CopySign(max - min, alignment)))]).Single();
        }

        var x = circle.Frame.XAxis;
        var y = circle.Frame.YAxis;
        Vector2d a = new(x.Dot(frame.XAxis), x.Dot(frame.YAxis));
        Vector2d b = new(y.Dot(frame.XAxis), y.Dot(frame.YAxis));
        var projectedAxis = a.LengthSquared >= b.LengthSquared ? a : b;
        if (!projectedAxis.TryUnitize(out var direction))
            return null;
        var cosine = a.Dot(direction);
        var sine = b.Dot(direction);
        var extreme = WrapSilhouetteAngle(Math.Atan2(sine, cosine));
        var low = Math.Min(At(min), At(max));
        var high = Math.Max(At(min), At(max));
        var radius = circle.Radius * double.Hypot(cosine, sine);
        if (ContainsAngle(extreme))
            high = radius;
        var opposite = WrapSilhouetteAngle(extreme + Math.PI);
        if (ContainsAngle(opposite))
            low = -radius;
        return MakeSilhouetteLine(new(center.X + direction.X * low, center.Y + direction.Y * low),
            new(center.X + direction.X * high, center.Y + direction.Y * high));

        double At(double t) => circle.Radius * (cosine * Math.Cos(t) + sine * Math.Sin(t));
        bool ContainsAngle(double t) => min <= t && t <= max || min <= t + Math.Tau && t + Math.Tau <= max;
    }

    private static double WrapSilhouetteAngle(double angle)
    {
        var wrapped = angle % Math.Tau;
        return wrapped < 0 ? wrapped + Math.Tau : wrapped;
    }

    internal static PlanarCurvePiece? ProjectSilhouetteChords(Polyline3d curve, double min, double max, Frame3d frame)
    {
        var points = ImmutableArray.CreateBuilder<Point2d>();
        points.Add(ToSilhouettePlane(frame, curve.Evaluate(min)));
        for (var i = (int)Math.Floor(min) + 1; i < max; i++)
        {
            var point = ToSilhouettePlane(frame, curve.Points[i]);
            if (point != points[^1])
                points.Add(point);
        }
        var last = ToSilhouettePlane(frame, curve.Evaluate(max));
        if (last != points[^1])
            points.Add(last);
        if (points.Count < 2)
            return null;
        var knots = new double[points.Count + 2];
        for (var i = 1; i <= points.Count; i++)
            knots[i] = i - 1;
        knots[^1] = points.Count - 1;
        return new PlanarCurvePiece.Spline(1, [.. knots], points.ToImmutable(), []);
    }

    private static PlanarCurvePiece? MakeSilhouetteLine(Point2d first, Point2d last) =>
        first == last ? null : new PlanarCurvePiece.Segment(new ProfileLine(first, last));

    private static SilhouetteAxis? ReadSilhouetteAxis(ISurface3d? support) => support switch
    {
        CylinderSurface3d cylinder => new(cylinder.Frame.Origin, cylinder.Frame.ZAxis, cylinder.Radius, 0),
        ConeSurface3d cone => new(cone.Frame.Origin.Along(cone.Frame.ZAxis, -cone.RadiusAtOrigin / cone.Slope),
            cone.Frame.ZAxis.Scale(Math.Sign(cone.Slope)), 0, Math.Abs(cone.HalfAngleRadians)),
        SphereSurface3d sphere => new(sphere.Frame.Origin, default, sphere.Radius, 0),
        TorusSurface3d torus => new(torus.Frame.Origin, torus.Frame.ZAxis, torus.MajorRadius, 0, torus.MinorRadius, torus.TubeStartRadians),
        _ => null,
    };

    private static Vector3d SilhouettePerpendicular(Vector3d direction)
    {
        var cross = direction.Cross(Math.Abs(direction.X) < .9 ? new(1, 0, 0) : new(0, 1, 0));
        return cross.TryNormalizeDirection(out var unit) ? unit : throw new ArithmeticException("Invalid silhouette axis.");
    }

    private readonly record struct SilhouetteTrack(ICurve3d Curve, double? SampledDeviation = null);

    private readonly record struct SilhouetteAxis(Point3d Origin, Vector3d Axis, double Radius, double HalfAngle,
        double TubeRadius = 0, double TubeStart = 0)
    {
        internal bool AgreesWith(SilhouetteAxis other, double size, double angularTolerance = 1e-13)
        {
            if ((Axis == default) != (other.Axis == default) || (HalfAngle == 0) != (other.HalfAngle == 0) ||
                (TubeRadius == 0) != (other.TubeRadius == 0) ||
                Math.Abs(HalfAngle - other.HalfAngle) > angularTolerance || Axis.Cross(other.Axis).Length > angularTolerance ||
                HalfAngle != 0 && Axis.Dot(other.Axis) <= 0)
                return false;
            var tolerance = angularTolerance * (1 + size + Math.Max(Radius, other.Radius)) +
                1e-15 * Math.Max(Origin.MaximumMagnitude, other.Origin.MaximumMagnitude);
            var offset = other.Origin.OffsetFrom(Origin);
            var distance = Axis != default && HalfAngle == 0 && TubeRadius == 0 ? offset.Cross(Axis).Length : offset.Length;
            return distance <= tolerance && Math.Abs(Radius - other.Radius) <= tolerance &&
                Math.Abs(TubeRadius - other.TubeRadius) <= tolerance;
        }
    }

    private sealed record SilhouetteSupport(SilhouetteAxis Axis, List<SilhouettePart> Parts)
    {
        internal IEnumerable<SilhouetteTrack> Trace(Vector3d direction, CancellationToken cancellationToken)
        {
            var (origin, axis, radius, halfAngle, tube, phase) = Axis;
            if (tube > 0)
            {
                foreach (var track in TraceToroidalSilhouettes(origin, axis, radius, tube, Parts.Count == 1 ? phase : 0,
                    direction, cancellationToken))
                    yield return track;
                yield break;
            }
            if (axis == default)
            {
                var x = SilhouettePerpendicular(direction);
                if (Frame3d.TryCreate(origin, x, direction.Cross(x), out var frame))
                    yield return new(new Circle3d(frame, radius));
                yield break;
            }

            var lower = double.PositiveInfinity;
            var upper = double.NegativeInfinity;
            foreach (var part in Parts)
            {
                // Project the bounding box onto the axis, then let the trim test restrict the candidate.
                var box = part.Bounds;
                var middle = box.Midpoint.OffsetFrom(origin).Dot(axis);
                var size = box.Size;
                var half = (Math.Abs(axis.X) * size.X + Math.Abs(axis.Y) * size.Y + Math.Abs(axis.Z) * size.Z) / 2;
                lower = Math.Min(lower, middle - half);
                upper = Math.Max(upper, middle + half);
            }
            if (!(upper > lower && double.IsFinite(upper - lower)))
                yield break;

            if (halfAngle == 0)
            {
                if (axis.Cross(direction).TryNormalizeDirection(out var offset))
                    foreach (var sign in new[] { 1d, -1d })
                    {
                        var basePoint = origin.Along(offset, radius * sign);
                        yield return new(new LineSegment3d(basePoint.Along(axis, lower), basePoint.Along(axis, upper)));
                    }
                yield break;
            }

            var first = SilhouettePerpendicular(axis);
            var second = axis.Cross(first);
            var d1 = direction.Dot(first);
            var d2 = direction.Dot(second);
            var rho = double.Hypot(d1, d2);
            if (rho <= 1e-12 || upper <= 0)
                yield break;
            var cosine = Math.Tan(halfAngle) * direction.Dot(axis) / rho;
            if (Math.Abs(cosine) > 1)
                yield break;
            var azimuth = Math.Atan2(d2, d1);
            var opening = Math.Acos(cosine);
            var (sin, cos) = Math.SinCos(halfAngle);
            foreach (var sign in new[] { 1d, -1d })
            {
                var (s, c) = Math.SinCos(azimuth + sign * opening);
                var generator = axis.Scale(cos).Add(first.Scale(sin * c)).Add(second.Scale(sin * s));
                yield return new(new LineSegment3d(origin.Along(generator, Math.Max(0, lower) / cos),
                    origin.Along(generator, upper / cos)));
            }
        }
    }

    private sealed record SilhouettePart(BrepFaceId Face, BSplineSurface Surface, FaceUvRegion Region, Bounds3d Bounds,
        Point3d[] Boundary, double Reach, OrthographicTrimBoundary? Trim, bool IsCertifiedSphere, OrthographicConeChart? ConeChart)
    {
        internal List<ParameterInterval>? Clip(SilhouetteTrack track, CancellationToken cancellationToken)
        {
            const int intervals = 256;
            var curve = track.Curve;
            var modelReach = Reach + 2 * (track.SampledDeviation.GetValueOrDefault() + (Trim?.ChordError ?? 0));
            var min = curve.DomainStart;
            var max = curve.DomainEnd;
            var parameters = new List<double>(intervals + 1 + Boundary.Length);
            for (var i = 0; i <= intervals; i++)
                parameters.Add(double.Lerp(min, max, i / (double)intervals));
            foreach (var point in Boundary)
            {
                var t = curve switch
                {
                    LineSegment3d line => ProjectToLine(line, point),
                    Circle3d circle => ProjectToCircle(circle, point),
                    Polyline3d polyline => ProjectToChords(polyline, point),
                    _ => double.NaN,
                };
                if (t > min && t < max && curve.Evaluate(t).OffsetFrom(point).Length <= .02 * Bounds.Size.Length)
                    parameters.Add(t);
            }
            parameters.Sort();

            var ranges = new List<ParameterInterval>();
            var before = min;
            if (Contains(before) is not { } inside)
                return null;
            var start = min;
            foreach (var t in parameters)
            {
                if (t == before)
                    continue;
                if (Contains(t) is not { } current)
                    return null;
                if (current != inside)
                {
                    var lo = before;
                    var hi = t;
                    for (var i = 0; i < 40; i++)
                    {
                        var middle = double.Lerp(lo, hi, .5);
                        if (Contains(middle) is not { } middleInside)
                            return null;
                        if (middleInside == inside)
                            lo = middle;
                        else
                            hi = middle;
                    }
                    var cut = double.Lerp(lo, hi, .5);
                    if (current)
                        start = cut;
                    else
                        ranges.Add(new(start, cut));
                }
                (before, inside) = (t, current);
            }
            if (inside)
                ranges.Add(new(start, max));
            return ranges;

            bool? Contains(double t)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var position = curve.Evaluate(t);
                if (ConeChart is { } cone)
                {
                    if (!Bounds.Contains(position, Reach))
                        return false;
                    Span<SurfacePointDrop> witnesses = stackalloc SurfacePointDrop[OrthographicConeChart.MaximumWitnessCount];
                    try
                    {
                        if (!cone.TryFindWitnesses(position, Reach, witnesses, out var count))
                            return null;
                        foreach (var witness in witnesses[..count])
                            if (Region.Contains(witness.Parameters, Reach, witness.Point) ||
                                Trim is { } coneTrim && coneTrim.IsNear(position, Reach))
                                return true;
                        return false;
                    }
                    catch (ArithmeticException)
                    {
                        return null;
                    }
                }
                return Bounds.Contains(position, modelReach) &&
                    Surface.TryDropPoint(position, out var drop, Region.Domain, SurfacePointDropMode.OnSurface, modelReach) &&
                    (Region.Contains(drop.Parameters, Reach, drop.Point) || Trim is { } trim && trim.IsNear(position, Reach));
            }
        }

        private static double ProjectToLine(LineSegment3d line, Point3d p)
        {
            var vector = line.End.OffsetFrom(line.Start);
            return p.OffsetFrom(line.Start).Dot(vector) / vector.LengthSquared;
        }

        private static double ProjectToCircle(Circle3d circle, Point3d p)
        {
            var local = circle.Frame.ToLocal(p);
            var angle = Math.Atan2(local.Y, local.X);
            return angle < 0 ? angle + Math.Tau : angle;
        }

        private static double ProjectToChords(Polyline3d curve, Point3d point)
        {
            var closest = double.NaN;
            var distance = double.PositiveInfinity;
            var points = curve.Points;
            for (var i = 0; i + 1 < points.Length; i++)
            {
                var candidate = new LineSegment3d(points[i], points[i + 1]).ClosestPointTo(point);
                if (candidate.Distance < distance)
                    (closest, distance) = (i + candidate.Parameter, candidate.Distance);
            }
            return closest;
        }
    }
}
