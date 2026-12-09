// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the singular step-off decision in solidcore/src/intersect/surface_drop_curve.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Represents the bounded closest-point outcomes of a singular departure.</summary>
    internal enum SingularStepOffResult
    {
        /// <summary>The closest-point search supplies a witness within its distance limit.</summary>
        Found,
        /// <summary>The closest witness was too far and every padded initial patch was excluded.</summary>
        ProvedEmpty,
        /// <summary>The bounded search produced neither a witness nor an exclusion certificate.</summary>
        Unproved,
    }

    /// <summary>Classifies a closest-point search before a singular boundary departure.</summary>
    /// <param name="target">The finite source sample just inside the working span.</param>
    /// <param name="domain">The validated search rectangle.</param>
    /// <param name="maximumDistance">The positive, finite model-space limit.</param>
    /// <param name="preference">The current branch's optional surface-parameter preference.</param>
    /// <param name="drop">The selected closest witness when the result is found.</param>
    /// <param name="cancellationToken">The token that cancels the search and certificate scan.</param>
    /// <returns>The classification of the bounded departure.</returns>
    /// <exception cref="OperationCanceledException">The caller requested cancellation.</exception>
    internal SingularStepOffResult SolveSingularStepOff(Point3d target, Bounds2d domain, double maximumDistance,
        Point2d? preference, out SurfacePointDrop drop, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        drop = default;
        var limit = maximumDistance + SurfaceEffectiveZero;
        try
        {
            var scale = GetDropScale(target);
            var search = new DropSearch(this, target, domain, SurfacePointQuery.Closest, scale, 0, preference,
                cancellationToken: cancellationToken);
            if (!search.Run(out var closest))
                return SingularStepOffResult.Unproved;
            cancellationToken.ThrowIfCancellationRequested();
            if (closest.Distance <= limit)
            {
                drop = closest;
                return SingularStepOffResult.Found;
            }

            return InitialStepOffBoxesExclude(target, domain, limit, scale, cancellationToken)
                ? SingularStepOffResult.ProvedEmpty
                : SingularStepOffResult.Unproved;
        }
        catch (ArithmeticException)
        {
            return SingularStepOffResult.Unproved;
        }
    }

    private bool InitialStepOffBoxesExclude(Point3d target, Bounds2d domain, double limit, double scale,
        CancellationToken cancellationToken)
    {
        // The native empty answer requires box pruning before a leaf solve. Refining the hull or
        // using a separating plane here could turn a searched-but-empty leaf into a skip.
        var padding = ((Interval)Brep.DefaultTolerance / scale).High;
        if (!double.IsFinite(padding))
            return false;
        var expansion = new Interval(-padding, padding);
        var spansU = ReadSpans(_knotsU, DegreeU, domain.U);
        var spansV = ReadSpans(_knotsV, DegreeV, domain.V);
        if (spansU.Length == 0 || spansV.Length == 0)
            return false;
        foreach (var (_, spanU) in spansU)
        foreach (var (_, spanV) in spansV)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var cell = new Bounds2d(_knotsU[spanU], _knotsV[spanV], _knotsU[spanU + 1], _knotsV[spanV + 1]);
            var controls = ExtractSectionControls(this, cell, spanU, spanV, target, scale);
            var (x, y, z) = ReadDistanceControl(controls[0]);
            foreach (var control in controls.AsSpan(1))
            {
                var point = ReadDistanceControl(control);
                x = x.Hull(point.X);
                y = y.Hull(point.Y);
                z = z.Hull(point.Z);
            }
            var lower = ReadDistanceLength((Gap(x + expansion), Gap(y + expansion), Gap(z + expansion)));
            if (!((lower * scale).Low > limit))
                return false;
        }
        return true;

        static double Gap(Interval coordinate) => Math.Max(0, Math.Max(coordinate.Low, -coordinate.High));
    }

    private sealed partial class CurveDropTrace
    {
        private const double SingularStepOffFraction = .001;

        private Point2d? ReadBoundedSingularStart(ParameterInterval span, Point2d? seed)
        {
            var parameter = span.Evaluate(SingularStepOffFraction);
            if (!(span.Min < parameter && parameter < span.Max))
                throw new ArithmeticException("The singular surface curve drop cannot step inside the source interval.");
            var status = surface.SolveSingularStepOff(curve.Evaluate(parameter), bounds, tolerance, seed, out var drop,
                cancellationToken);
            return status switch
            {
                SingularStepOffResult.Found => drop.Parameters,
                SingularStepOffResult.ProvedEmpty => null,
                _ => throw new ArithmeticException("The singular surface curve drop found no foot point."),
            };
        }
    }
}
