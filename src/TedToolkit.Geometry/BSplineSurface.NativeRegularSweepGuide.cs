// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular boundary-to-boundary branch of intersect/surface_tracer.rs,
// intersect/surface_silhouette.rs and geom/geom_utility/p1.rs::vec_lin_comb_two_vectors.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    // The caller supplies the natural-boundary seed and HCR tolerances in the local +Z chart.
    // Refusal leaves discovery, nonlinear correction, and singular sections to their owning routines.
    internal bool TryTraceNativeRegularSweepGuide(Point2d seed, Bounds2d domain, double approximateTolerance,
        double angleTolerance, [NotNullWhen(true)] out SurfaceSilhouetteSegment? guide, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        guide = null;
        if (!Weights.IsEmpty || domain != ActiveSurfaceBounds || !domain.Contains(seed) ||
            !HasContinuousPartials(KnotsU, DegreeU, domain.U) || !HasContinuousPartials(KnotsV, DegreeV, domain.V))
            return false;
        ValidateSilhouetteTraceArguments(domain, approximateTolerance, angleTolerance);
        return new NativeRegularSweepGuideMarch(this, domain, approximateTolerance, angleTolerance, cancellationToken)
            .TryTrace(seed, out guide);
    }

    private sealed class NativeRegularSweepGuideMarch(BSplineSurface surface, Bounds2d domain, double approximateTolerance,
        double angleTolerance, CancellationToken cancellationToken)
    {
        private const double EffectiveZero = 1e-12;
        private const double SquareRootEffectiveZero = 1e-6;
        private const int DeviationSites = 5;

        private enum StepStatus { Accepted, Refused, AtBoundary, NeedsOtherSolver }

        private readonly record struct Station(double Parameter, Point2d Uv, Point3d Position, Vector2d UvTangent,
            Vector3d Tangent)
        {
            public Station Reverse() => this with { UvTangent = -UvTangent, Tangent = Tangent.Scale(-1) };
        }

        private readonly record struct Step(StepStatus Status, Station Next = default, bool Clipped = false,
            double Angle = 0, double Deviation = 0);

        internal bool TryTrace(Point2d seed, [NotNullWhen(true)] out SurfaceSilhouetteSegment? guide)
        {
            guide = null;
            if (!OnBoundary(seed) || !TryReadStation(seed, default, out var current))
                return false;
            if (!Contains(seed.Along(current.UvTangent, SquareRootEffectiveZero), SquareRootEffectiveZero / 100_000))
                current = current.Reverse();

            var stations = new List<Station> { current };
            var size = Math.Min(domain.Width, domain.Height) * 1e-2;
            for (var count = 0; count <= 1000; count++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var step = Advance(current, size);
                if (step.Status is StepStatus.AtBoundary or StepStatus.NeedsOtherSolver)
                    return false;

                // trace_curve_base halves the proposed local step on rejection, then doubles
                // while the preceding step is both comfortable and unclipped.
                var reduced = false;
                while (step.Status == StepStatus.Refused)
                {
                    size /= 2;
                    if (size < SquareRootEffectiveZero)
                        return false;
                    reduced = true;
                    step = Advance(current, size);
                }
                if (step.Status != StepStatus.Accepted)
                    return false;

                if (!reduced && !step.Clipped && step.Deviation < approximateTolerance / 8 && step.Angle < angleTolerance / 2)
                {
                    while (!step.Clipped)
                    {
                        var previous = step;
                        size *= 2;
                        step = Advance(current, size);
                        if (step.Status == StepStatus.NeedsOtherSolver)
                            return false;
                        if (step.Status != StepStatus.Accepted || step.Next.Parameter <= previous.Next.Parameter + EffectiveZero)
                        {
                            size /= 2;
                            step = previous;
                            break;
                        }
                    }
                }

                current = step.Next;
                stations.Add(current);
                if (OnBoundary(current.Uv))
                    return TryWrite(stations, out guide);
            }
            return false;
        }

        private Step Advance(Station current, double proposed)
        {
            var size = ClipNativeSweepStep(domain, current.Uv, current.UvTangent, proposed);
            var clipped = size < proposed - EffectiveZero * proposed;
            if (!double.IsFinite(size) || Math.Abs(size) < EffectiveZero)
                return new(StepStatus.AtBoundary);
            var guess = domain.Clamp(current.Uv.Along(current.UvTangent, size));
            if (!TryReadStation(guess, current.Tangent, out var next))
                return new(StepStatus.NeedsOtherSolver);

            // The pinned LocalPointSolve returns the clamped guess itself when |N dot Z|
            // is below 100 effective zero. Both the predicted and actual UV displacements
            // then use that same point in the source step-clock correction.
            var predicted = guess.OffsetFrom(current.Uv);
            var actual = next.Uv.OffsetFrom(current.Uv);
            if (actual.Length < EffectiveZero || predicted.Length < EffectiveZero)
                return new(StepStatus.AtBoundary);
            size *= actual.Length / predicted.Length;
            next = next with { Parameter = current.Parameter + size };
            var angle = NativeAngle(current.Tangent, next.Tangent);
            if (angle > angleTolerance && size > EffectiveZero * 100 || current.UvTangent.Dot(actual) < 0)
                return new(StepStatus.Refused);

            var deviationSquared = 0d;
            for (var i = 1; i <= DeviationSites; i++)
            {
                var fraction = i / (DeviationSites + 1d);
                var chart = Hermite(Embed(current.Uv), Embed(current.UvTangent * size),
                    Embed(next.Uv), Embed(next.UvTangent * size), fraction);
                var uv = domain.Clamp(new Point2d(chart.X, chart.Y));
                var point = Hermite(current.Position.OffsetFrom(default), current.Tangent.Scale(size),
                    next.Position.OffsetFrom(default), next.Tangent.Scale(size), fraction);
                var jet = surface.ReadNativeSweepPolynomialJet(uv);
                if (!IsRegularGuess(jet))
                    return new(StepStatus.NeedsOtherSolver);
                var squared = point.Subtract(jet.Position.OffsetFrom(default)).LengthSquared;
                deviationSquared = Math.Max(deviationSquared, squared);
                if (deviationSquared > approximateTolerance * approximateTolerance)
                    return new(StepStatus.Refused);
            }
            return new(StepStatus.Accepted, next, clipped, angle, Math.Sqrt(deviationSquared));
        }

        private bool TryReadStation(Point2d uv, Vector3d previous, out Station station)
        {
            station = default;
            var jet = surface.ReadNativeSweepPolynomialJet(uv);
            if (!IsRegularGuess(jet) || !jet.TryGetCurvature(out var curvature) ||
                Math.Abs(curvature.MinimumPrincipalCurvature) < SquareRootEffectiveZero ||
                Math.Abs(curvature.MaximumPrincipalCurvature) < SquareRootEffectiveZero)
                return false;

            var du = jet.DerivativeU;
            var dv = jet.DerivativeV;
            var normalU = jet.DerivativeUU.Cross(dv).Add(du.Cross(jet.DerivativeUV));
            var normalV = jet.DerivativeUV.Cross(dv).Add(du.Cross(jet.DerivativeVV));
            var tangent = du.Scale(normalV.Z).Add(dv.Scale(-normalU.Z));
            if (tangent.Dot(previous) < 0)
                tangent = tangent.Scale(-1);
            if (!tangent.TryUnitize(out tangent))
                return false;

            if (!TryDropNativeSweepVector(du, dv, tangent, out var uvTangent))
                return false;
            station = new(0, uv, jet.Position, uvTangent, tangent);
            return station.UvTangent.LengthSquared > 0 && double.IsFinite(station.UvTangent.LengthSquared);
        }

        private static bool IsRegularGuess(SurfaceDerivatives3d jet) =>
            jet.DerivativeU.Cross(jet.DerivativeV).TryUnitize(out var normal) && Math.Abs(normal.Z) < EffectiveZero * 100;

        private bool Contains(Point2d uv, double tolerance) => uv.X >= domain.U.Min - tolerance && uv.X <= domain.U.Max + tolerance &&
            uv.Y >= domain.V.Min - tolerance && uv.Y <= domain.V.Max + tolerance;

        private bool OnBoundary(Point2d uv) => Math.Abs(uv.X - domain.U.Min) <= EffectiveZero ||
            Math.Abs(uv.X - domain.U.Max) <= EffectiveZero || Math.Abs(uv.Y - domain.V.Min) <= EffectiveZero ||
            Math.Abs(uv.Y - domain.V.Max) <= EffectiveZero;

        private static Vector3d Embed(Point2d point) => new(point.X, point.Y, 0);
        private static Vector3d Embed(Vector2d vector) => new(vector.X, vector.Y, 0);

        // curve/hermite_curve.rs::new/evaluate_point uses this Horner order.
        private static Vector3d Hermite(Vector3d a, Vector3d da, Vector3d b, Vector3d db, double t)
        {
            var second = a.Scale(-3).Subtract(da.Scale(2)).Add(b.Scale(3)).Subtract(db);
            var third = a.Scale(2).Add(da).Subtract(b.Scale(2)).Add(db);
            return a.Add(da.Add(second.Add(third.Scale(t)).Scale(t)).Scale(t));
        }

        private static double NativeAngle(Vector3d a, Vector3d b)
        {
            var dot = a.Dot(b);
            var squared = dot * dot / a.LengthSquared / b.LengthSquared;
            if (squared < .81)
                return Math.Acos(Math.CopySign(Math.Sqrt(squared), dot));
            var sine = Math.Sqrt(a.Cross(b).LengthSquared / a.LengthSquared / b.LengthSquared);
            var angle = Math.Asin(sine);
            return dot < 0 ? Math.PI - angle : angle;
        }

        private bool TryWrite(List<Station> stations, [NotNullWhen(true)] out SurfaceSilhouetteSegment? guide)
        {
            guide = null;
            if (stations.Count < 2 || stations.Count == 2 &&
                Math.Sqrt(stations[1].Position.OffsetFrom(stations[0].Position).LengthSquared) < approximateTolerance)
                return false;

            var length = 3 * (stations.Count - 1) + 1;
            var positions = new Point3d[length];
            var parameters = new Point2d[length];
            var knots = new double[length + 4];
            positions[0] = stations[0].Position;
            parameters[0] = stations[0].Uv;
            for (var i = 1; i < stations.Count; i++)
            {
                var first = stations[i - 1];
                var last = stations[i];
                var size = last.Parameter - first.Parameter;
                if (!(size > 0 && double.IsFinite(size)))
                    return false;
                var offset = (i - 1) * 3 + 1;
                positions[offset] = first.Position.Along(first.Tangent.Scale(size).Divide(3), 1);
                positions[offset + 1] = last.Position.Along(last.Tangent.Scale(size).Divide(3), -1);
                positions[offset + 2] = last.Position;
                var firstRate = first.UvTangent * size;
                var lastRate = last.UvTangent * size;
                parameters[offset] = new(first.Uv.X + firstRate.X / 3, first.Uv.Y + firstRate.Y / 3);
                parameters[offset + 1] = new(last.Uv.X - lastRate.X / 3, last.Uv.Y - lastRate.Y / 3);
                parameters[offset + 2] = last.Uv;
                knots.AsSpan(offset + 3, i == stations.Count - 1 ? 4 : 3).Fill(last.Parameter);
            }
            guide = new(new BSplineCurve(3, positions, knots), new BSplineCurve2d(3, parameters, knots));
            return true;
        }
    }
}
