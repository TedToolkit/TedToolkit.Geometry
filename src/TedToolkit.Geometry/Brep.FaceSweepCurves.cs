// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts project_curves, face_section, and drop_curves in solidcore-ops/src/sweep.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Returns the bounded spline sections attributed to a selected face by a body plane intersection.</summary>
    /// <param name="face">The face ID in this body.</param>
    /// <param name="plane">The cutting plane with finite origin and a normal longer than 1e-12.</param>
    /// <param name="tolerance">The model-space tolerance in the range [1e-9, 1e3).</param>
    /// <param name="cancellationToken">Cancels the body intersection and spline conversion.</param>
    /// <returns>The sections in body traversal order, or an empty array when this face contributes none.</returns>
    /// <inheritdoc cref="IntersectPlane" path="/exception"/>
    public BSplineCurve[] GetFacePlaneSections(BrepFaceId face, Plane3d plane, double tolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        ValidateFaceSweepTolerance(tolerance);
        _ = RequireFaceForQuery(face);
        if (!(plane.Normal.Length > 1e-12))
            throw new ArgumentException("The section plane normal must be longer than 1e-12.", nameof(plane));
        var curves = new List<BSplineCurve>();
        foreach (var section in IntersectPlane(plane, tolerance, cancellationToken))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (section.Face == face)
                curves.Add(FaceSweepSpline(section.Curve, tolerance));
        }
        return curves.ToArray();
    }

    /// <summary>Projects bounded curves along parallel lines and trims their images to one face, including its holes.</summary>
    /// <param name="face">The receiving face ID in this body.</param>
    /// <param name="curves">The bounded source curves in processing order.</param>
    /// <param name="direction">The finite direction, longer than 1e-12. The search extends in both senses.</param>
    /// <param name="tolerance">The model-space tolerance in the range [1e-9, 1e3).</param>
    /// <param name="cancellationToken">Cancels projection, face clipping, and spline conversion.</param>
    /// <returns>The bounded projected splines in source curve order, or an empty array when there are no images.</returns>
    /// <inheritdoc cref="ProjectCurve" path="/exception"/>
    public BSplineCurve[] ProjectCurvesOnFace(BrepFaceId face, ReadOnlySpan<ICurve3d> curves, Vector3d direction,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ValidateFaceSweepTolerance(tolerance);
        _ = RequireFaceForQuery(face);
        if (!direction.TryNormalizeDirection(out _) || !(direction.Length > 1e-12))
            throw new ArgumentException("The projection direction must be finite and longer than 1e-12.", nameof(direction));
        cancellationToken.ThrowIfCancellationRequested();
        Span<BrepFaceId> selection = [face];
        var result = new List<BSplineCurve>();
        foreach (var curve in curves)
            foreach (var hit in ProjectCurve(curve, direction, faces: selection, tolerance: tolerance, cancellationToken: cancellationToken))
            {
                cancellationToken.ThrowIfCancellationRequested();
                result.Add(FaceSweepSpline(hit.Curve, tolerance));
            }
        return result.ToArray();
    }

    /// <summary>Drops bounded spatial curves normally onto a face's untrimmed parameter rectangle and lifts their UV pieces into model space.</summary>
    /// <param name="face">The receiving face ID in this body.</param>
    /// <param name="curves">The bounded source curves in processing order.</param>
    /// <param name="tolerance">The model-space tolerance in the range [1e-9, 1e3).</param>
    /// <param name="cancellationToken">Cancels between source curves and lifted pieces.</param>
    /// <returns>The bounded spatial splines in source curve order, or an empty array when no curve lands in the rectangle.</returns>
    /// <remarks>The face's trim loops have no effect on the drop. The drop retains pieces even when the distance from the source exceeds the tolerance.</remarks>
    /// <exception cref="ArgumentException">A source curve is null or its bounds are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A drop or lift cannot be fitted within the tolerance.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BSplineCurve[] DropCurvesOnFace(BrepFaceId face, ReadOnlySpan<ICurve3d> curves, double tolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        ValidateFaceSweepTolerance(tolerance);
        var target = RequireFaceForQuery(face);
        cancellationToken.ThrowIfCancellationRequested();
        var domain = target.Surface.ActiveSurfaceBounds;
        var plane = target.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(target.Surface, relativeTolerance: 0);
        var result = new List<BSplineCurve>();
        foreach (var curve in curves)
        {
            cancellationToken.ThrowIfCancellationRequested();
            ArgumentNullException.ThrowIfNull(curve);
            var drops = plane is null ? target.Surface.DropAndTrimCurve(curve, tolerance, surfaceDomain: domain) :
                plane.DropCurve(curve, domain, tolerance);
            foreach (var drop in drops)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var uv = drop.Trace.ParameterCurve;
                if (plane is null)
                {
                    result.Add(target.Surface.LiftCurve(uv, tolerance, surfaceDomain: domain).Curve);
                    continue;
                }
                var points = uv.ControlPoints.ToArray();
                for (var i = 0; i < points.Length; i++)
                    points[i] = plane.Evaluate(points[i].X, points[i].Y);
                result.Add(BSplineCurve.FromControlNet(uv.Degree, points, uv.Knots, uv.Weights));
            }
        }
        return result.ToArray();
    }

    private static void ValidateFaceSweepTolerance(double tolerance)
    {
        if (!(tolerance >= 1e-9 && tolerance < 1e3))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private static BSplineCurve FaceSweepSpline(ICurve3d curve, double tolerance) =>
        BrepCurveGeometry.ToBoundedSpline(curve, new(curve.DomainStart, curve.DomainEnd), tolerance);
}
