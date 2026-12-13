// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Fits the rational section in blend/fillet_section/section.rs over signed offset stations.

using Interval = TedToolkit.Geometry.RoundedInterval;
using RoundedVector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed class NearFocalRoundCharts(Frame3d frame, PlanarSurface3d plane, Point3d sphereCenter,
        CurveTaylorSpan meridian, double cylinderRadius, double sphereRadius, double radius, double tolerance)
    {
        private readonly Interval _medialTube = (Interval)cylinderRadius - radius;
        private readonly Interval _medialSphere = (Interval)sphereRadius + radius;

        internal static NearFocalRoundCharts? Create(BrepFace tubeFace, PlanarSurface3d plane, CylinderFaceLabel tube,
            SphereFaceLabel sphere, BSplineCurve curved, BSplineCurve flat, double radius, double tolerance)
        {
            var axis = tube.Frame;
            var reach = tolerance / 8;
            var meridian = tubeFace.Surface.CreateIsoCurveAtV(tubeFace.Surface.ActiveSurfaceBounds.V.Midpoint);
            var angularRange = new ParameterInterval(meridian.DomainStart, meridian.DomainEnd);
            if (CurveTaylorSpan.Read(meridian, angularRange, axis.Origin, 0) is not [var radial] ||
                Math.Abs(axis.ToLocal(plane.Origin).Y - tube.Radius) > reach ||
                !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var planeNormal) ||
                planeNormal.Cross(axis.YAxis).Length * radius > reach ||
                !flat.IsClamped || flat.ControlPoints.Length != flat.Degree + 1 || !curved.IsClamped)
                return null;

            var weights = curved.Weights;
            for (var i = 1; i < weights.Length; i++)
                if (weights[i] != weights[0])
                    return null;
            var angular = curved.ControlPoints;
            var transverse = flat.ControlPoints.ToArray().Select(point => axis.ToLocal(plane.Evaluate(point.X, point.Y)).X).ToArray();
            if (!(angular[0].X == angularRange.Max && angular[^1].X == angularRange.Min && Math.Abs(transverse[^1]) <= reach))
                return null;
            for (var i = 1; i < angular.Length; i++)
                if (!(angular[i].X < angular[i - 1].X))
                    return null;
            for (var i = 1; i < transverse.Length; i++)
                if (!(transverse[i] > transverse[i - 1]))
                    return null;
            foreach (var point in meridian.ControlPoints)
            {
                var local = axis.ToLocal(point);
                if (local.X < -reach || local.Y < -reach || local.X > tube.Radius + reach || local.Y > tube.Radius + reach)
                    return null;
            }
            var start = axis.ToLocal(meridian.ControlPoints[0]);
            var end = axis.ToLocal(meridian.ControlPoints[^1]);
            return Math.Abs(start.X - tube.Radius) <= reach && Math.Abs(start.Y) <= reach &&
                Math.Abs(end.X) <= reach && Math.Abs(end.Y - tube.Radius) <= reach
                ? new(axis, plane, axis.ToLocal(sphere.Frame.Origin), radial, tube.Radius, sphere.Radius, radius, tolerance) : null;
        }

        internal NearFocalRoundPatch? Build(BrepEdgeId guide, BrepFaceId id, BSplineCurve source, BrepFace outside,
            BrepFace pocket, bool cylindrical, CancellationToken token)
        {
            var range = new ParameterInterval(source.DomainStart, source.DomainEnd);
            var spans = CurveTaylorSpan.Read(source, range, default, 0);
            if (spans.Length is 0 or > 4095 || spans[0].Domain.Min != range.Min || spans[^1].Domain.Max != range.Max)
                return null;

            var formLimit = tolerance / 4;
            var points = new List<Point3d>();
            var weights = new List<double>();
            var knots = new List<double> { range.Min, range.Min, range.Min, range.Min };
            var ideal = new List<RoundedSplineControl[]>();
            var maximumError = 0d;
            var halvings = 0;
            foreach (var span in spans)
                if (!Append(span, span.Domain.Min, span.Domain.Max))
                    return null;
            knots.Add(range.Max);

            var roundingError = AuditControls(ideal, points, weights);
            var total = ((Interval)maximumError + roundingError).High;
            if (!(total <= formLimit))
                return null;
            var form = new BSplineSurface(3, 2, points.ToArray(), knots.ToArray(), [0, 0, 0, 1, 1, 1], weights.ToArray());
            return TryPrepareNearFocalTrim(form.CreateIsoCurveAtV(0), outside, tolerance, token, out var outer, out var outerLift) &&
                TryPrepareNearFocalTrim(form.CreateIsoCurveAtV(1), pocket, tolerance, token, out var inner, out var innerLift)
                ? new(guide, id, form, outer, inner, total, outerLift, innerLift) : null;

            bool Append(CurveTaylorSpan span, double a, double b)
            {
                token.ThrowIfCancellationRequested();
                if (TrySection(span, a, a, cylindrical, out var head) && TrySection(span, b, b, cylindrical, out var end) &&
                    TrySection(span, a, b, cylindrical, out var whole) &&
                    HermiteRoundPatch.TryCreate(head, end, whole, (Interval)b - a, formLimit / 2, out var patch, out var error))
                {
                    if (ideal.Count >= 4095)
                        return false;
                    var skip = ideal.Count == 0 ? 0 : 3;
                    ideal.Add(patch);
                    maximumError = Math.Max(maximumError, error);
                    foreach (var control in patch.AsSpan(skip))
                    {
                        var local = (new RoundedVector(control.X, control.Y, control.Z) / control.Weight).Midpoint;
                        var point = frame.ToWorld(new Point3d(local.X, local.Y, local.Z));
                        var weight = RoundedVector.Middle(control.Weight);
                        if (!point.IsFinite || !(weight > 0 && double.IsFinite(weight)))
                            return false;
                        points.Add(point);
                        weights.Add(weight);
                    }
                    knots.AddRange([b, b, b]);
                    return true;
                }

                var middle = double.Lerp(a, b, .5);
                if (!(a < middle && middle < b) || halvings >= 3 * spans.Length + 128)
                    return false;
                halvings++;
                return Append(span, a, middle) && Append(span, middle, b);
            }
        }

        private double AuditControls(List<RoundedSplineControl[]> ideal, List<Point3d> points, List<double> weights)
        {
            // Both intervals incident at a shared row compare against the same stored controls. Positive weights bound
            // the interpolated homogeneous residual by the worst control residual over each entire piece.
            var error = 0d;
            var origin = RoundedVector.From(frame.Origin);
            var ex = RoundedVector.From(frame.XAxis);
            var ey = RoundedVector.From(frame.YAxis);
            var ez = RoundedVector.From(frame.ZAxis);
            for (var i = 0; i < ideal.Count; i++)
            {
                var minimumWeight = ideal[i].Min(control => control.Weight.Low);
                for (var j = 0; j < ideal[i].Length; j++)
                {
                    var offset = RoundedVector.From(points[i * 9 + j]) - origin;
                    var point = new RoundedVector(offset.Dot(ex), offset.Dot(ey), offset.Dot(ez));
                    var weight = (Interval)weights[i * 9 + j];
                    var original = ideal[i][j];
                    var difference = point * weight - new RoundedVector(original.X, original.Y, original.Z);
                    var discrepancy = (RoundedVector.SquareRoot(difference.SquaredLength) +
                        RoundedVector.SquareRoot(point.SquaredLength) * (weight - original.Weight).Magnitude) / minimumWeight;
                    error = Math.Max(error, discrepancy.High);
                }
            }
            return error;
        }

        private bool TrySection(CurveTaylorSpan clock, double a, double b, bool cylindrical, out HomogeneousRoundSection section)
        {
            section = default;
            if (!clock.TryRead(a, b, out var uv))
                return false;
            IntervalTaylor x, y;
            IntervalTaylorVector normal;
            if (cylindrical)
            {
                if (!meridian.TryRead(uv.X[0], uv.X[0], out var radial))
                    return false;
                var rx = Compose(Dot(radial, frame.XAxis) / (Interval)cylinderRadius, uv.X);
                var ry = Compose(Dot(radial, frame.YAxis) / (Interval)cylinderRadius, uv.X);
                (x, y) = (rx * _medialTube, ry * _medialTube);
                normal = new(rx, ry, default);
            }
            else
            {
                var zero = plane.Origin.OffsetFrom(frame.Origin).Dot(frame.XAxis);
                x = (Interval)zero + uv.X * (Interval)plane.AxisU.Dot(frame.XAxis) + uv.Y * (Interval)plane.AxisV.Dot(frame.XAxis);
                y = _medialTube;
                normal = new(default, (Interval)1, default);
            }

            var sx = x - (Interval)sphereCenter.X;
            var sy = y - (Interval)sphereCenter.Y;
            var discriminant = (IntervalTaylor)_medialSphere.Square() - sx.Square() - sy.Square();
            if (!(discriminant[0].Low > 0))
                return false;
            var axial = discriminant.Sqrt();
            var ball = new IntervalTaylorVector(x, y, (Interval)sphereCenter.Z + axial);
            var zeroTaylor = default(IntervalTaylor);
            var innerNormal = new IntervalTaylorVector(zeroTaylor - sx, zeroTaylor - sy, zeroTaylor - axial) / (IntervalTaylor)_medialSphere;
            var outer = ball + normal * (Interval)radius;
            var inner = ball + innerNormal * (Interval)radius;
            // Both radius vectors are orthogonal to the exact center path. Construct the shared circular section
            // directly from them so the small signed tube radius is retained in every order of the jet.
            var halfAngleSquared = ((Interval)1 + normal.Dot(innerNormal)) / (Interval)2;
            if (!(halfAngleSquared[0].Low > 0))
                return false;
            var weight = halfAngleSquared.Sqrt();
            var middle = ball * weight + (normal + innerNormal) * (Interval)radius / (weight * (Interval)2);
            section = new(outer, middle, inner, weight);
            return true;
        }

        private static IntervalTaylor Compose(IntervalTaylor value, IntervalTaylor parameter)
        {
            var delta = parameter.WithConstant(default);
            var composed = (IntervalTaylor)value[IntervalTaylor.Count - 1];
            for (var k = IntervalTaylor.Count - 2; k >= 0; k--)
                composed = composed * delta + (IntervalTaylor)value[k];
            return composed;
        }

        private static IntervalTaylor Dot(IntervalTaylorVector a, Vector3d b) =>
            a.X * (Interval)b.X + a.Y * (Interval)b.Y + a.Z * (Interval)b.Z;
    }
}
