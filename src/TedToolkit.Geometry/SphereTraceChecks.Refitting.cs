// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fit_monotone_sweep in SolidCore's intersect/surface_intersector/sphere_span.rs.

namespace TedToolkit.Geometry;

/// <summary>The outcome of shortening spherical longitude handles.</summary>
public enum SphereTraceRefitStatus
{
    /// <summary>All required changes were certified.</summary>
    Certified,
    /// <summary>A changed span's lift could not be certified within tolerance.</summary>
    LiftNotCertified,
    /// <summary>A changed span could still turn back along longitude.</summary>
    LongitudeNotCertified,
    /// <summary>Shortening an incident handle would create a zero derivative at a joint or end.</summary>
    DegenerateHandle,
    /// <summary>The input control arrays are of unequal length or do not describe joined cubic spans.</summary>
    InvalidChain,
}

/// <summary>The status and certified UV controls of a spherical longitude refit.</summary>
/// <param name="Status">The outcome of the refit.</param>
/// <param name="Parameters">The resulting UV control chain on success. Empty on refusal.</param>
/// <param name="RefittedSpans">The count of spans whose longitude handles required correction.</param>
/// <param name="UpperBound">The certified lift gap of the largest changed span. Zero when no span changed.</param>
public readonly record struct SphereTraceRefit(SphereTraceRefitStatus Status, ReadOnlyMemory<Point2d> Parameters = default,
    int RefittedSpans = 0, double UpperBound = 0);

public static partial class SphereTraceChecks
{
    private const double HandleShare = 1 - 1d / 1024;

    /// <summary>Shortens longitude handles in a chain of paired cubic Bézier spans.</summary>
    /// <param name="sphere">A form built from a <see cref="SphereFaceLabel"/>.</param>
    /// <param name="space">Finite spatial controls of joined polynomial cubic spans. Each adjacent pair shares one endpoint.</param>
    /// <param name="uv">The equally sized finite control chain in spline coordinates, with the same parameter on each paired span.</param>
    /// <param name="tolerance">The finite nonnegative lift error allowed on each changed span.</param>
    /// <param name="cancellationToken">Cancels fitting or certification between spans.</param>
    /// <returns>A new UV control chain with its lift bound on success, or the reason for refusal.</returns>
    /// <remarks>A joint's two longitude handles share a scale factor. Every endpoint, the spatial guide and all latitude controls are preserved.</remarks>
    /// <exception cref="ArgumentException">The form is nonspherical or a control point is nonfinite.</exception>
    /// <exception cref="ArgumentNullException">The form is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SphereTraceRefit RefitLongitude(SurfaceSplineForm sphere, ReadOnlySpan<Point3d> space,
        ReadOnlySpan<Point2d> uv, double tolerance, CancellationToken cancellationToken = default)
    {
        var frame = ReadSphereFrame(sphere);
        ValidateImageTolerance(tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        if (space.Length != uv.Length || uv.Length < 4 || (uv.Length - 1) % 3 != 0)
            return new(SphereTraceRefitStatus.InvalidChain);
        for (var i = 0; i < uv.Length; i++)
            if (!uv[i].IsFinite || !space[i].IsFinite)
                throw new ArgumentException("The control chains must contain only finite points.");

        var latitude = sphere.Spline.ActiveSurfaceBounds.V;
        var spans = (uv.Length - 1) / 3;
        var fitted = new bool[spans];
        var factors = new double[spans + 1];
        Array.Fill(factors, 1);
        var result = uv.ToArray();
        for (var pass = 0; pass <= spans; pass++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var changed = false;
            for (var i = 0; i < spans; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var at = 3 * i;
                if (CheckLongitudeCore(frame, latitude, space.Slice(at, 4), [], result.AsSpan(at, 4)) != SphereTraceLongitude.MayTurnBack)
                    continue;
                if (fitted[i])
                    return new(SphereTraceRefitStatus.LongitudeNotCertified);
                var delta = uv[at + 3].X - uv[at].X;
                factors[i] = Math.Min(factors[i], LimitHandle(uv[at + 1].X - uv[at].X, delta));
                factors[i + 1] = Math.Min(factors[i + 1], LimitHandle(uv[at + 3].X - uv[at + 2].X, delta));
                fitted[i] = changed = true;
            }
            if (!changed)
                break;

            for (var i = 0; i < factors.Length; i++)
            {
                var factor = factors[i];
                if (factor == 1)
                    continue;
                var joint = 3 * i;
                if (i > 0)
                    result[joint - 1] = WithShorterHandle(uv[joint], uv[joint - 1], factor);
                if (i < spans)
                    result[joint + 1] = WithShorterHandle(uv[joint], uv[joint + 1], factor);
            }
        }

        for (var i = 0; i < factors.Length; i++)
        {
            if (factors[i] != 0)
                continue;
            var joint = 3 * i;
            if (i > 0 && result[joint - 1] == result[joint] || i < spans && result[joint + 1] == result[joint])
                return new(SphereTraceRefitStatus.DegenerateHandle);
        }

        var bound = 0d;
        var refitted = 0;
        for (var i = 0; i < spans; i++)
        {
            if (factors[i] == 1 && factors[i + 1] == 1)
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            var xyz = space.Slice(3 * i, 4);
            var trim = result.AsSpan(3 * i, 4);
            var bezier = new BSplineCurve(3, xyz, [0, 0, 0, 0, 1, 1, 1, 1]);
            var image = CheckImageCore(sphere.Spline, bezier, trim, tolerance);
            if (image.UpperBound is not { } upper)
                return new(SphereTraceRefitStatus.LiftNotCertified);
            if (CheckLongitudeCore(frame, latitude, xyz, [], trim) == SphereTraceLongitude.MayTurnBack)
                return new(SphereTraceRefitStatus.LongitudeNotCertified);
            bound = Math.Max(bound, upper);
            if (fitted[i])
                refitted++;
        }
        return new(SphereTraceRefitStatus.Certified, result, refitted, bound);
    }

    internal static bool TryConditionSpanLongitude(Frame3d frame, ParameterInterval latitude, BSplineCurve span, Span<Point2d> uv)
    {
        if (CheckLongitudeCore(frame, latitude, span.ControlPoints, span.Weights, uv) != SphereTraceLongitude.MayTurnBack)
            return true;
        var delta = uv[3].X - uv[0].X;
        uv[1] = WithShorterHandle(uv[0], uv[1], LimitHandle(uv[1].X - uv[0].X, delta));
        uv[2] = WithShorterHandle(uv[3], uv[2], LimitHandle(uv[3].X - uv[2].X, delta));
        return uv[1] != uv[0] && uv[2] != uv[3] &&
            CheckLongitudeCore(frame, latitude, span.ControlPoints, span.Weights, uv) == SphereTraceLongitude.Monotone;
    }

    private static double LimitHandle(double offset, double delta)
    {
        if (offset == 0)
            return 1;
        if (offset > 0 && delta > 0 || offset < 0 && delta < 0)
            return Math.Min(1, HandleShare * Math.Abs(delta) / Math.Abs(offset));
        return 0;
    }

    private static Point2d WithShorterHandle(Point2d joint, Point2d handle, double factor) =>
        factor == 1 ? handle : handle with { X = double.Lerp(joint.X, handle.X, factor) };
}
