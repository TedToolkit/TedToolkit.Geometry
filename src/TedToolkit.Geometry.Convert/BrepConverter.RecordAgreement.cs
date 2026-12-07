// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/eval/agreement.rs and solidcore-ops/src/record_check.rs::agreement.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert;

/// <summary>Identifies a geometric mismatch in a portable B-rep.</summary>
public enum BrepRecordGeometryIssue
{
    /// <summary>A required point, curve, surface, or pole classification could not be evaluated.</summary>
    Unevaluable = 1,
    /// <summary>The edge curve start misses the stored start vertex.</summary>
    EdgeStartGap,
    /// <summary>The edge curve end misses the stored end vertex.</summary>
    EdgeEndGap,
    /// <summary>The intrinsic trim start lifts off its associated edge or vertex.</summary>
    TrimStartGap,
    /// <summary>The trim midpoint lifts off its associated edge or vertex.</summary>
    TrimMiddleGap,
    /// <summary>The intrinsic trim end lifts off its associated edge or vertex.</summary>
    TrimEndGap,
    /// <summary>A point loop's vertex lies off the face support.</summary>
    VertexLoopGap,
    /// <summary>Consecutive trims change periodic representatives away from a pole.</summary>
    PeriodicJump,
    /// <summary>A loop encloses negligible UV area relative to its extent.</summary>
    EmptyLoop,
    /// <summary>The largest loop winds clockwise and no loop winds counterclockwise.</summary>
    OuterLoopWinding,
    /// <summary>More than one loop winds counterclockwise.</summary>
    InnerLoopWinding,
}

/// <summary>Represents the first sampled geometric mismatch in a portable B-rep.</summary>
/// <param name="Issue">The failing condition.</param>
/// <param name="EdgeIndex">The spatial edge's index when applicable.</param>
/// <param name="FaceIndex">The face's index when applicable.</param>
/// <param name="LoopIndex">The loop's position within the face, when applicable.</param>
/// <param name="TrimIndex">The trim's position within that loop, when applicable.</param>
/// <param name="Measured">The measured distance, parameter jump, or signed UV area when available.</param>
/// <param name="Limit">The comparison tolerance in the same units as the measurement.</param>
/// <param name="Axis">The periodic parameter axis for a jump.</param>
/// <param name="Detail">The reason an evaluation could not be completed, when available.</param>
public readonly record struct BrepRecordGeometryMismatch(BrepRecordGeometryIssue Issue, int? EdgeIndex = null, int? FaceIndex = null,
    int? LoopIndex = null, int? TrimIndex = null, double? Measured = null, double? Limit = null,
    SurfaceParameterAxis? Axis = null, string? Detail = null);

public static partial class BrepConverter
{
    private const int AgreementAreaSamples = 16;

    /// <summary>Checks the sampled agreement between a portable B-rep's geometry and its topology.</summary>
    /// <param name="record">The portable record to inspect in its original table order.</param>
    /// <param name="cancellationToken">Cancels evaluation between edges, faces, and trims.</param>
    /// <returns>The first mismatch, or <see langword="null"/> when the sampled checks pass.</returns>
    /// <remarks>Checks the edge endpoints, three lifts per trim, the periodic join between consecutive trims,
    /// sampled UV loop area and direction, and vertex loops. Distances use the stored edge and vertex tolerances.
    /// Trims with matching domains use the spatial parameter. Other managed trims use the corresponding
    /// fraction of their own domain. A successful result covers the sampled checks.</remarks>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    /// <exception cref="ArgumentException">The record fails structural validation.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static BrepRecordGeometryMismatch? CheckRecordGeometry(BrepRecord record, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(record);
        cancellationToken.ThrowIfCancellationRequested();
        record.ValidateStructure();
        var points = new (Point3d Start, Point3d Middle, Point3d End)[record.Edges.Length];
        for (var i = 0; i < points.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = record.Edges[i];
            var location = new BrepRecordGeometryMismatch(BrepRecordGeometryIssue.Unevaluable, EdgeIndex: i);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                return location with { Detail = "The edge requires both endpoint vertices." };
            try
            {
                var curve = ReadCurve(edge.Curve);
                var a = curve.Evaluate(edge.Start);
                var m = curve.Evaluate(double.Lerp(edge.Start, edge.End, .5));
                var b = curve.Evaluate(edge.End, SplineKnotSide.Left);
                if (!(a.IsFinite && m.IsFinite && b.IsFinite))
                    return location with { Detail = "An edge sample has no finite Cartesian point." };
                var first = record.Vertices[start];
                var last = record.Vertices[end];
                if (MeasureAgreementGap(location, BrepRecordGeometryIssue.EdgeStartGap, a.OffsetFrom(Read(first.Point)).Length,
                        edge.Tolerance + first.Tolerance) is { } firstGap)
                    return firstGap;
                if (MeasureAgreementGap(location, BrepRecordGeometryIssue.EdgeEndGap, b.OffsetFrom(Read(last.Point)).Length,
                        edge.Tolerance + last.Tolerance) is { } lastGap)
                    return lastGap;
                points[i] = (a, m, b);
            }
            catch (Exception error) when (IsAgreementEvaluationFailure(error))
            {
                return location with { Detail = error.Message };
            }
        }
        for (var i = 0; i < record.Faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (CheckAgreementFace(record, i, points, cancellationToken) is { } failure)
                return failure;
        }
        return null;
    }

    private static BrepRecordGeometryMismatch? CheckAgreementFace(BrepRecord record, int faceIndex,
        (Point3d Start, Point3d Middle, Point3d End)[] points, CancellationToken cancellationToken)
    {
        var face = record.Faces[faceIndex];
        var location = new BrepRecordGeometryMismatch(BrepRecordGeometryIssue.Unevaluable, FaceIndex: faceIndex);
        ISurface3d support;
        try
        {
            support = face.Plane is { } plane ? SurfaceConverter.ReadPlane(plane) :
                new PeriodicSplineSurface3d(SurfaceConverter.ReadSpline(face.Surface!)).WithBoundaryContinuation();
        }
        catch (Exception error) when (IsAgreementEvaluationFailure(error))
        {
            return location with { Detail = error.Message };
        }
        var areas = new List<(int Loop, double Area)>();
        for (var i = 0; i < face.Loops.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = record.Loops[face.Loops[i]];
            var atLoop = location with { LoopIndex = i };
            if (loop.Vertex is { } index)
            {
                var vertex = record.Vertices[index];
                var point = Read(vertex.Point);
                try
                {
                    SurfacePointDrop drop = default;
                    var found = support is PlanarSurface3d plane ? plane.TryDropPoint(point, out drop) :
                        ((BSplineSurface)((PeriodicSplineSurface3d)support).Spline).TryDropPoint(point, out drop);
                    if (MeasureAgreementGap(atLoop, BrepRecordGeometryIssue.VertexLoopGap,
                            found ? drop.Distance : double.PositiveInfinity, vertex.Tolerance) is { } failure)
                        return failure;
                }
                catch (Exception error) when (IsAgreementEvaluationFailure(error))
                {
                    return atLoop with { Detail = error.Message };
                }
                continue;
            }
            if (CheckAgreementLoop(record, loop, support, points, atLoop, out var area, cancellationToken) is { } mismatch)
                return mismatch;
            areas.Add((i, area));
        }
        var counterclockwise = areas.Where(entry => entry.Area > 0).ToArray();
        if (areas.Count > 0 && counterclockwise.Length == 0)
        {
            var outer = areas.MinBy(entry => (entry.Area, -entry.Loop));
            return location with { Issue = BrepRecordGeometryIssue.OuterLoopWinding, LoopIndex = outer.Loop, Measured = outer.Area, Limit = 0 };
        }
        if (counterclockwise.Length > 1)
        {
            var inner = counterclockwise.MinBy(entry => entry.Area);
            return location with { Issue = BrepRecordGeometryIssue.InnerLoopWinding, LoopIndex = inner.Loop, Measured = inner.Area, Limit = 0 };
        }
        return null;
    }

    private static BrepRecordGeometryMismatch? CheckAgreementLoop(BrepRecord record, LoopRecord loop, ISurface3d support,
        (Point3d Start, Point3d Middle, Point3d End)[] points, BrepRecordGeometryMismatch location, out double area,
        CancellationToken cancellationToken)
    {
        area = 0;
        var uses = new AgreementTrim[loop.Trims.Length];
        for (var i = 0; i < uses.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = loop.Trims[i];
            var atTrim = location with { TrimIndex = i, EdgeIndex = trim.Edge };
            try
            {
                var uv = ReadTrim(trim).ParameterCurve;
                var edge = trim.Edge is { } index ? record.Edges[index] : null;
                var start = trim.IsReversed ? edge?.EndVertex : edge?.StartVertex;
                var vertex = record.Vertices[(start ?? trim.SingularVertex)!.Value];
                var sample = trim.Edge is { } id ? points[id] : (Read(vertex.Point), Read(vertex.Point), Read(vertex.Point));
                var domain = new ParameterInterval(uv.DomainStart, uv.DomainEnd);
                var spatial = edge is null ? domain : new ParameterInterval(edge.Start, edge.End);
                var tolerance = 1e-9 * Math.Max(1, spatial.MaximumMagnitude);
                var use = new AgreementTrim(uv, spatial, domain, domain.HasSameBounds(spatial, tolerance),
                    trim.IsReversed, vertex.Tolerance);
                var a = use.Evaluate(0);
                var m = use.Evaluate(.5);
                var b = use.Evaluate(1);
                var reach = edge?.Tolerance ?? vertex.Tolerance;
                if ((CheckLift(a, sample.Item1, BrepRecordGeometryIssue.TrimStartGap) ??
                    CheckLift(m, sample.Item2, BrepRecordGeometryIssue.TrimMiddleGap) ??
                    CheckLift(b, sample.Item3, BrepRecordGeometryIssue.TrimEndGap)) is { } failure)
                    return failure;
                uses[i] = use with { Start = use.Reversed ? b : a, End = use.Reversed ? a : b };

                BrepRecordGeometryMismatch? CheckLift(Point2d uvPoint, Point3d modeled, BrepRecordGeometryIssue issue) =>
                    MeasureAgreementGap(atTrim, issue, support.Evaluate(uvPoint.X, uvPoint.Y).OffsetFrom(modeled).Length, reach);
            }
            catch (Exception error) when (IsAgreementEvaluationFailure(error))
            {
                return atTrim with { Detail = error.Message };
            }
        }
        if (support is PeriodicSplineSurface3d spline)
        {
            for (var i = 0; i < uses.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var use = uses[i];
                var last = uses[i == 0 ? uses.Length - 1 : i - 1].End;
                var atTrim = location with { TrimIndex = i, EdgeIndex = loop.Trims[i].Edge };
                try
                {
                    if (!spline.TryClassifyCollapsedIsocurvesNear(use.Start.X, use.Start.Y, out var poles, use.StartTolerance))
                        return atTrim with { Detail = "The trim junction's pole classification could not be measured." };
                    var gapU = Math.Abs(use.Start.X - last.X);
                    var gapV = Math.Abs(use.Start.Y - last.Y);
                    if (spline.IsPeriodicU && (poles & SurfaceSingularDirections.U) == 0 && gapU >= .5 * spline.DomainU.Length)
                        return atTrim with { Issue = BrepRecordGeometryIssue.PeriodicJump, Axis = SurfaceParameterAxis.U,
                            Measured = gapU, Limit = .5 * spline.DomainU.Length };
                    if (spline.IsPeriodicV && (poles & SurfaceSingularDirections.V) == 0 && gapV >= .5 * spline.DomainV.Length)
                        return atTrim with { Issue = BrepRecordGeometryIssue.PeriodicJump, Axis = SurfaceParameterAxis.V,
                            Measured = gapV, Limit = .5 * spline.DomainV.Length };
                }
                catch (Exception error) when (IsAgreementEvaluationFailure(error))
                {
                    return atTrim with { Detail = error.Message };
                }
            }
        }

        try
        {
            var origin = uses[0].Start;
            var previous = origin;
            var bounds = new Bounds2d(origin, origin);
            foreach (var use in uses)
            {
                cancellationToken.ThrowIfCancellationRequested();
                for (var i = 0; i < AgreementAreaSamples; i++)
                {
                    var fraction = (double)i / AgreementAreaSamples;
                    var point = use.Evaluate(use.Reversed ? 1 - fraction : fraction);
                    area += previous.OffsetFrom(origin).Cross(point.OffsetFrom(origin));
                    bounds = bounds.Include(point);
                    previous = point;
                }
            }
            area *= .5;
            var extent = Math.Max(bounds.Width, bounds.Height);
            var minimum = 1e-9 * extent * extent;
            return Math.Abs(area) > minimum && double.IsFinite(area) ? null :
                location with { Issue = BrepRecordGeometryIssue.EmptyLoop, Measured = area, Limit = minimum };
        }
        catch (Exception error) when (IsAgreementEvaluationFailure(error))
        {
            return location with { Detail = error.Message };
        }
    }

    private readonly record struct AgreementTrim(ICurve3d Curve, ParameterInterval Spatial, ParameterInterval Domain, bool IsMatched,
        bool Reversed, double StartTolerance)
    {
        internal Point2d Start { get; init; }
        internal Point2d End { get; init; }

        internal Point2d Evaluate(double fraction)
        {
            var parameter = IsMatched ? Domain.Clamp(double.Lerp(Spatial.Min, Spatial.Max, fraction)) :
                double.Lerp(Domain.Min, Domain.Max, fraction);
            var uv = Curve.Evaluate(parameter, parameter == Domain.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!uv.IsFinite)
                throw new ArithmeticException("A parameter curve sample is nonfinite.");
            return new(uv.X, uv.Y);
        }
    }

    private static BrepRecordGeometryMismatch? MeasureAgreementGap(BrepRecordGeometryMismatch location, BrepRecordGeometryIssue issue,
        double distance, double limit) =>
        double.IsFinite(distance) && distance <= limit ? null : location with { Issue = issue, Measured = distance, Limit = limit };

    private static bool IsAgreementEvaluationFailure(Exception error) =>
        error is ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException;
}
