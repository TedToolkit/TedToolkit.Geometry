// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts intersect/surface_drop_lib/p1.rs::test_span_accuracy and p2.rs::{add_span_with_policy,flush_curve_with_policy}.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private IReadOnlyList<ParameterInterval> BuildNativeDropCache(BSplineCurve spline, double approximationTolerance)
        {
            // curve/curve/p5.rs::build_curve_cache counts the expanded knot vector.
            var chordHeight = spline.ApproximateLength(5) / Math.Min(250, 30.0 * (spline.Knots.Length - 1));
            var options = new CurveSubdivisionOptions(ChordHeightTolerance: chordHeight,
                TurningAngleTolerance: 15 * Math.PI / 180, MinimumParameterRatio: .0001,
                ApproximationTolerance: approximationTolerance, KeepFullTree: true, ComputeParentData: true);
            return spline.CreateSubdivision(options, cancellationToken: cancellationToken).Spans
                .Select(span => span.Interval).ToArray();
        }

        private sealed class NativeRegularSeamWriter(CurveDropTrace owner, BSplineSurface surface,
            ICurve3d source, Bounds2d domain, double tolerance, Vector2d uvTolerance, CancellationToken cancellationToken,
            bool followKnotLines = false)
            : NativeSeamCurveWriter
        {
            private readonly List<Point3d> _controls = [];
            private readonly List<double> _knots = [];
            private readonly List<CurveOnSurface> _curves = [];
            private readonly SurfaceDropBoundaryRepair _repair = new(surface, domain, cancellationToken);

            public override bool HasSpan => _knots.Count > 1;

            public override bool HasFlushedCurve => _curves.Count != 0;

            public override void ExtendLastKnot(double parameter) => _knots[^1] = parameter;

            public override NativeSeamPoint? FindKnotLineCrossing(NativeSeamPoint start, NativeSeamPoint end) =>
                followKnotLines ? owner.ReadRegularNativeKnotCrossing(start, end) : null;

            public override void FixBoundaryTangents(ref NativeSeamPoint start, ref NativeSeamPoint end)
            {
                var a = new Sample(start.Parameter, start.Uv, start.Rate, start.Distance, start.Deviation, start.GoodDrop == true);
                var b = new Sample(end.Parameter, end.Uv, end.Rate, end.Distance, end.Deviation, end.GoodDrop == true);
                owner.FixSeamBoundaryTangents(ref a, ref b, uvTolerance);
                start = start with { Rate = a.Rate };
                end = end with { Rate = b.Rate };
            }

            public override NativeScheduledAccuracy TestAccuracy(NativeSeamPoint start, NativeSeamPoint end)
            {
                var width = end.Parameter - start.Parameter;
                var maxDistance = 0d;
                var maxDeviation = 0d;
                if (width < Math.Abs(width) / 1000)
                    return new(true, maxDistance, maxDeviation);

                for (var i = 1; i <= 3; i++)
                {
                    var fraction = i / 4d;
                    var uv = HermiteAt(start, end, width, fraction);
                    var clamped = owner.Clamp(uv);
                    if (!domain.Contains(uv, NativeScheduleZero) &&
                        surface.EvaluateForTrim(uv).Point.OffsetFrom(surface.Evaluate(clamped.X, clamped.Y)).Length > tolerance)
                        return new(false, maxDistance, maxDeviation);

                    var reference = source.EvaluateJet(start.Parameter + fraction * width, SplineKnotSide.Right);
                    var (point, du, dv) = surface.EvaluateWithDerivatives(clamped.X, clamped.Y);
                    var sideU = du.Dot(reference.FirstDerivative) >= 0 ? SplineKnotSide.Right : SplineKnotSide.Left;
                    var sideV = dv.Dot(reference.FirstDerivative) >= 0 ? SplineKnotSide.Right : SplineKnotSide.Left;
                    if (sideU == SplineKnotSide.Left || sideV == SplineKnotSide.Left)
                        (point, du, dv) = surface.EvaluateWithDerivatives(clamped.X, clamped.Y, sideU, sideV);

                    var cross = du.Cross(dv);
                    Vector3d normal;
                    if (cross.LengthSquared < NativeScheduleZero * NativeScheduleZero)
                    {
                        if (!surface.TryEvaluateNormal(clamped.X, clamped.Y, out normal, sideU, sideV))
                            return new(false, maxDistance, maxDeviation);
                    }
                    else
                        normal = cross.Divide(Math.Sqrt(cross.LengthSquared));
                    var signedDistance = reference.Position.OffsetFrom(point).Dot(normal) / normal.LengthSquared;
                    var deviation = point.Along(normal, signedDistance).OffsetFrom(reference.Position).Length;
                    if (!(deviation < tolerance * Math.Max(Math.Abs(signedDistance), 1)))
                        return new(false, maxDistance, maxDeviation);
                    maxDistance = Math.Max(maxDistance, Math.Abs(signedDistance));
                    maxDeviation = Math.Max(maxDeviation, deviation);
                }
                return new(true, maxDistance, maxDeviation);

                static Point2d HermiteAt(NativeSeamPoint start, NativeSeamPoint end, double width, double t) =>
                    new(Coordinate(start.Uv.X, start.Rate.X * width, end.Uv.X, end.Rate.X * width, t),
                        Coordinate(start.Uv.Y, start.Rate.Y * width, end.Uv.Y, end.Rate.Y * width, t));

                static double Coordinate(double a, double b, double other, double otherRate, double t)
                {
                    var c = -3 * a - 2 * b + 3 * other - otherRate;
                    var d = 2 * a + b - 2 * other + otherRate;
                    return a + t * (b + t * (c + t * d));
                }
            }

            public override double Add(NativeSeamPoint start, NativeSeamPoint end, double remainingDeviation)
            {
                var delta = end.Parameter - start.Parameter;
                var movement = 0d;
                if (_knots.Count != 0 && (delta < NativeScheduleZero ||
                    Math.Abs(_knots[^1] - start.Parameter) > NativeScheduleZero ||
                    ToPoint(start.Uv).OffsetFrom(_controls[^1]).Length > NativeScheduleZero))
                    movement = EmitCurve(remainingDeviation);

                if (delta < NativeScheduleZero)
                    return movement;

                if (_knots.Count == 0)
                {
                    _knots.Add(start.Parameter);
                    _controls.Add(ToPoint(owner.Clamp(start.Uv)));
                }
                _knots.Add(end.Parameter);
                _controls.Add(new(start.Uv.X + (start.Rate.X * delta) / 3, start.Uv.Y + (start.Rate.Y * delta) / 3, 0));
                _controls.Add(new(end.Uv.X - (end.Rate.X * delta) / 3, end.Uv.Y - (end.Rate.Y * delta) / 3, 0));
                _controls.Add(ToPoint(owner.Clamp(end.Uv)));
                if (_controls.Count >= 10_000)
                    throw new ArithmeticException("The ordinary surface drop exceeds the control point limit.");
                return movement;
            }

            public override (CurveOnSurface[] Curves, double Spent) Flush(double remainingDeviation)
            {
                var spent = EmitCurve(remainingDeviation);
                return ([.. _curves], spent);
            }

            private double EmitCurve(double remainingDeviation)
            {
                if (_knots.Count == 0)
                    return 0;
                if (!_repair.TryRepair(CollectionsMarshal.AsSpan(_controls), CollectionsMarshal.AsSpan(_knots), uvTolerance,
                        remainingDeviation, out var controls, out var spent))
                    throw new ArithmeticException("The ordinary surface drop could not bound the UV boundary movement.");

                var knots = new double[controls.Length + 4];
                knots.AsSpan(0, 4).Fill(_knots[0]);
                for (var i = 1; i < _knots.Count; i++)
                    knots.AsSpan(3 * i + 1, 3).Fill(_knots[i]);
                knots[^1] = _knots[^1];
                _curves.Add(new(surface, BSplineCurve.FromControlNet(3, controls, knots), domain));
                _controls.Clear();
                _knots.Clear();
                return spent;
            }
        }

        // intersect/surface_drop_lib/knot_lines.rs::crossed and p3.rs::knot_line_crossing.
        // A genuine crease is left to the same span accuracy test as a noncrossing span.
        private NativeSeamPoint? ReadRegularNativeKnotCrossing(NativeSeamPoint start, NativeSeamPoint end)
        {
            DropKnotLine? crossed = null;
            var first = double.PositiveInfinity;
            foreach (var line in _dropKnotLines)
            {
                var before = line.Offset(start.Uv);
                var after = line.Offset(end.Uv);
                if (!(before < 0 && after > 0 || before > 0 && after < 0))
                    continue;
                var fraction = -before / (after - before);
                if (!(fraction < first))
                    continue;
                crossed = line;
                first = fraction;
            }
            if (crossed is not { } knot)
                return null;

            var lower = (Parameter: start.Parameter, Offset: knot.Offset(start.Uv));
            var upper = (Parameter: end.Parameter, Offset: knot.Offset(end.Uv));
            var knots = knot.AlongU ? surface.KnotsU : surface.KnotsV;
            var zero = DropKnotDomainZero * (knots[^1] - knots[0]);
            bool? movedLower = null;
            for (var i = 0; i < 128; i++)
            {
                var parameter = (lower.Parameter * upper.Offset - upper.Parameter * lower.Offset) /
                    (upper.Offset - lower.Offset);
                if (!(lower.Parameter < parameter && parameter < upper.Parameter))
                    parameter = .5 * (lower.Parameter + upper.Parameter);
                if (!(lower.Parameter < parameter && parameter < upper.Parameter))
                    return null;

                var status = TryNextNativeSeamPoint(start, parameter, closedU: true, out var point);
                var onLine = knot.AlongU ? point.OnKnotLineU : point.OnKnotLineV;
                if (onLine)
                    return status == NativePointStatus.Success ? point : null;
                var offset = knot.Offset(point.Uv);
                if (status is NativePointStatus.BadSurfacePoint or NativePointStatus.NoFoot ||
                    !double.IsFinite(offset) || Math.Abs(offset) <= zero)
                    return null;

                // Illinois false position halves the offset of an end retained twice in a row.
                var onLowerSide = (offset < 0) == (lower.Offset < 0);
                if (onLowerSide)
                {
                    lower = (parameter, offset);
                    if (movedLower == true)
                        upper.Offset *= .5;
                }
                else
                {
                    upper = (parameter, offset);
                    if (movedLower == false)
                        lower.Offset *= .5;
                }
                movedLower = onLowerSide;
            }
            return null;
        }
    }
}
