// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts intersect/api_intersectors.rs and topology/brep/p1.rs::brep_intersect_faces.

namespace TedToolkit.Geometry;

/// <summary>Represents a spatial section with paired traces on two trimmed faces.</summary>
/// <param name="FirstFace">The source face in the first snapshot.</param>
/// <param name="SecondFace">The source face in the second snapshot.</param>
/// <param name="Curve">The spatial curve supporting the section.</param>
/// <param name="Interval">The active parameters shared by the spatial curve and both traces.</param>
/// <param name="FirstParameters">The trace on the first face, evaluated over <paramref name="Interval"/>.</param>
/// <param name="SecondParameters">The trace on the second face, evaluated over <paramref name="Interval"/>.</param>
/// <param name="IsCoincidentBoundary">Whether this section bounds coincident portions of the two supports.</param>
public sealed record BrepBoundaryCurve(BrepFaceId FirstFace, BrepFaceId SecondFace, ICurve3d Curve, ParameterInterval Interval,
    ICurve2d FirstParameters, ICurve2d SecondParameters, bool IsCoincidentBoundary);

/// <summary>Represents an isolated point between two trimmed faces with its paired UV witnesses.</summary>
/// <param name="FirstFace">The source face in the first snapshot.</param>
/// <param name="SecondFace">The source face in the second snapshot.</param>
/// <param name="Point">The representative spatial position.</param>
/// <param name="FirstParameters">The UV witness on the first face.</param>
/// <param name="SecondParameters">The UV witness on the second face.</param>
public readonly record struct BrepFacePairPoint(BrepFaceId FirstFace, BrepFaceId SecondFace, Point3d Point,
    Point2d FirstParameters, Point2d SecondParameters);

/// <summary>Represents the section curves and isolated contacts of a trimmed face or body query.</summary>
public sealed class BrepBoundaryIntersection
{
    private readonly BrepBoundaryCurve[] _curves;
    private readonly BrepFacePairPoint[] _points;

    internal BrepBoundaryIntersection(BrepBoundaryCurve[] curves, BrepFacePairPoint[] points) => (_curves, _points) = (curves, points);

    /// <summary>Gets the curves in face-pair traversal order.</summary>
    public ReadOnlySpan<BrepBoundaryCurve> Curves => _curves;

    /// <summary>Gets isolated point contacts per face pair, in traversal order.</summary>
    public ReadOnlySpan<BrepFacePairPoint> Points => _points;
}

public sealed partial class Brep
{
    private static readonly double[] BoundaryDuplicateStations = [0, 1, .456, .687, .231, .744, .355, .899];

    /// <summary>Intersects every trimmed face in this snapshot with the trimmed faces of another snapshot.</summary>
    /// <param name="other">The second snapshot, which can be this snapshot for a self query.</param>
    /// <param name="tolerance">The positive finite model-space tolerance. Defaults to this body's tolerance.</param>
    /// <param name="cancellationToken">Cancels the face queries and duplicate removal.</param>
    /// <returns>The intersection curves and isolated points per face pair. Separate snapshots can produce an empty result.</returns>
    /// <remarks>Repeated directed curves retain their first contributing face pair. Point contacts retain each contributing pair.</remarks>
    /// <exception cref="ArgumentNullException">The second snapshot is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section cannot be resolved to the available precision.</exception>
    /// <exception cref="NotSupportedException">A face pair requires an unsupported support or trim correspondence.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BrepBoundaryIntersection IntersectBoundary(Brep other, double? tolerance = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(other);
        var zone = ResolveBoundaryIntersectionTolerance(tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        var curves = new List<BrepBoundaryCurve>();
        var points = new List<BrepFacePairPoint>();
        if (_faces.Length == 0 || other._faces.Length == 0)
            return new([], []);

        var firstBounds = ReadBounds(this);
        var secondBounds = ReferenceEquals(this, other) ? firstBounds : ReadBounds(other);
        for (var i = 0; i < firstBounds.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = firstBounds[i];
            for (var j = 0; j < secondBounds.Length; j++)
            {
                var b = secondBounds[j];
                if (a.Min.X <= b.Max.X && b.Min.X <= a.Max.X && a.Min.Y <= b.Max.Y && b.Min.Y <= a.Max.Y &&
                    a.Min.Z <= b.Max.Z && b.Min.Z <= a.Max.Z)
                    ProtoTopologyManager.CollectFacePairGeometry(this, new(i), other, new(j), zone, curves, points, cancellationToken);
            }
        }
        return new(RemoveDuplicateBoundaryCurves(curves, cancellationToken), points.ToArray());

        Bounds3d[] ReadBounds(Brep body)
        {
            var bounds = new Bounds3d[body._faces.Length];
            for (var i = 0; i < bounds.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                bounds[i] = body.GetFaceBounds(new(i), modelTolerance: zone);
            }
            return bounds;
        }
    }

    /// <summary>Intersects two selected trimmed faces, including faces of the same snapshot.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="other">The snapshot owning <paramref name="otherFace"/>.</param>
    /// <param name="otherFace">The face in the second snapshot.</param>
    /// <param name="tolerance">The positive finite model-space tolerance. Defaults to this body's tolerance.</param>
    /// <param name="cancellationToken">Cancels intersection and trim classification.</param>
    /// <returns>The trimmed intersection curves and isolated contacts.</returns>
    /// <inheritdoc cref="IntersectBoundary(Brep, double?, CancellationToken)" path="/exception"/>
    public BrepBoundaryIntersection IntersectBoundary(BrepFaceId face, Brep other, BrepFaceId otherFace, double? tolerance = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(other);
        var zone = ResolveBoundaryIntersectionTolerance(tolerance);
        _ = RequireFaceForQuery(face);
        _ = other.RequireFaceForQuery(otherFace);
        var curves = new List<BrepBoundaryCurve>();
        var points = new List<BrepFacePairPoint>();
        ProtoTopologyManager.CollectFacePairGeometry(this, face, other, otherFace, zone, curves, points, cancellationToken);
        return new(RemoveDuplicateBoundaryCurves(curves, cancellationToken), points.ToArray());
    }

    private double ResolveBoundaryIntersectionTolerance(double? tolerance)
    {
        var zone = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        return zone > 0 && double.IsFinite(zone) ? zone : throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private static BrepBoundaryCurve[] RemoveDuplicateBoundaryCurves(List<BrepBoundaryCurve> curves, CancellationToken cancellationToken)
    {
        var selected = new List<BrepBoundaryCurve>();
        var samples = new List<Point3d[]>();
        foreach (var curve in curves)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var points = Array.ConvertAll(BoundaryDuplicateStations,
                station => curve.Curve.Evaluate(curve.Interval.Evaluate(station), station == 1 ? SplineKnotSide.Left : SplineKnotSide.Right));
            if (samples.Any(existing => SameStations(points, existing)))
                continue;
            selected.Add(curve);
            samples.Add(points);
        }
        return selected.ToArray();

        static bool SameStations(Point3d[] a, Point3d[] b)
        {
            for (var i = 0; i < a.Length; i++)
                if (!(a[i].OffsetFrom(b[i]).Length <= 1e-12))
                    return false;
            return true;
        }
    }
}
