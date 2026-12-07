// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts sweep/directed.rs::project_along and the linear projection sweep in surface/surface/p7.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents a projected curve, the face that receives it, and its paired parameter traces.</summary>
/// <param name="Face">The receiving face in the queried snapshot.</param>
/// <param name="Curve">The bounded projected curve in model space.</param>
/// <param name="FaceParameters">The receiving face's UV trace stored in XY.</param>
/// <param name="ProjectionParameters">The source spline parameter and signed projection distance in XY.</param>
public sealed record BrepProjectedCurve(BrepFaceId Face, ICurve3d Curve, BSplineCurve FaceParameters, BSplineCurve ProjectionParameters);

public sealed partial class Brep
{
    /// <summary>Projects a bounded curve onto trimmed faces along a direction.</summary>
    /// <param name="curve">The bounded spatial curve. Projection parameters refer to its spline form.</param>
    /// <param name="direction">The finite direction, normalized internally. Its length must exceed 1e-12.</param>
    /// <param name="distance">The optional finite nonzero signed distance from the source. With <see langword="null"/>,
    /// the projection reaches the selected faces in both directions.</param>
    /// <param name="faces">The selected face IDs in traversal order. An empty selection visits all faces.</param>
    /// <param name="tolerance">The finite positive model-space tolerance, defaulting to the body's tolerance.</param>
    /// <param name="cancellationToken">Cancels the sweep and face queries.</param>
    /// <returns>The projected curves and both parameter traces, ordered by receiving face.</returns>
    /// <remarks>Several portions of a face can receive a projection from the same source parameter.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The direction or the source profile cannot form a projection sweep.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance, tolerance, source extent or a face ID is invalid.</exception>
    /// <exception cref="NotSupportedException">A curve or face support cannot be represented or intersected.</exception>
    /// <exception cref="ArithmeticException">The projected geometry exceeds the available precision.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BrepProjectedCurve[] ProjectCurve(ICurve3d curve, Vector3d direction, double? distance = null,
        ReadOnlySpan<BrepFaceId> faces = default, double? tolerance = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!direction.TryNormalizeDirection(out var unit) || !(direction.Length > 1e-12))
            throw new ArgumentException("The projection direction must be finite and longer than 1e-12.", nameof(direction));
        if (distance is { } supplied && (!double.IsFinite(supplied) || supplied == 0))
            throw new ArgumentOutOfRangeException(nameof(distance));
        var zone = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        if (!double.IsNormal(zone) || zone <= 0)
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        foreach (var face in faces)
            _ = RequireFaceForQuery(face);
        if (_faces.Length == 0)
            return [];

        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!range.IsBounded || !(range.Length > 0 && double.IsFinite(range.Length)))
            throw new ArgumentOutOfRangeException(nameof(curve), "The source curve must have a finite active interval.");
        var profile = BrepCurveGeometry.ToBoundedSpline(curve, range, zone);
        var count = faces.IsEmpty ? _faces.Length : faces.Length;
        ParameterInterval reach;
        if (distance is { } fixedDistance)
            reach = new(0, fixedDistance);
        else
        {
            var source = Bounds3d.Empty;
            foreach (var point in profile.ControlPoints)
                source = source.Include(point);
            var target = Bounds3d.Empty;
            for (var i = 0; i < count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = faces.IsEmpty ? new BrepFaceId(i) : faces[i];
                target = target.Union(GetFaceBounds(face, modelTolerance: zone));
            }
            var halfWidth = Math.Max(2 * source.Union(target).Size.Length, zone);
            if (!double.IsFinite(halfWidth) || !double.IsFinite(2 * halfWidth))
                throw new ArithmeticException("The projection reach exceeds double precision.");
            reach = new(-halfWidth, halfWidth);
        }

        var sweep = BSplineSurface.CreateParameterizedExtrusion(profile, unit, reach);
        var projected = new List<BrepProjectedCurve>();
        for (var i = 0; i < count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = faces.IsEmpty ? new BrepFaceId(i) : faces[i];
            var hit = IntersectFaceSurface(face, sweep, sweep.ActiveSurfaceBounds, zone, cancellationToken);
            foreach (var section in hit.Sections)
                projected.Add(new(face, section.Curve, section.FaceParameters, section.ToolParameters));
        }
        return projected.ToArray();
    }
}
