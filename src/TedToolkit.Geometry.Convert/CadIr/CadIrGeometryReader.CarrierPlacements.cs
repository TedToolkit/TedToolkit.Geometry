// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts similarity admission in solidcore-cadir/src/geometry.rs.

using System.Text.Json;
using static TedToolkit.Geometry.Record.CadIr.CadIrGeometryModel;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryReader
{
    private sealed partial class RegionAssembly
    {
        private const int MaximumPlacements = 16;
        private const double MachineEpsilon = 2.220446049250313e-16;
        private const double SimilarityTolerance = 64 * MachineEpsilon;

        private readonly record struct CurveCarrier(ICurve3d Curve, ParameterInterval Interval, double Deviation, double Roundoff);

        private readonly record struct CarrierFit(double Tolerance, double Reach)
        {
            internal CarrierFit Through(CarrierPlacement placement)
            {
                var inverseScale = (1 + placement.Slack) / placement.Scale;
                return new(Tolerance * inverseScale, (Reach + Tolerance + placement.Move) * inverseScale);
            }
        }

        private readonly record struct CarrierPlacement(Transform3d Transform, double Scale, double Slack)
        {
            internal double Move => Norm(Transform.Origin);

            internal double Certify(double reach, double inner, double tolerance)
            {
                var rounding = Scale * (1 + Slack) * inner + Slack * (reach + Move);
                if (!(rounding <= tolerance))
                    throw new NotSupportedException("CADIR carrier placement roundoff can exceed the model-space tolerance.");
                return rounding;
            }

            internal ICurve3d Place(ICurve3d curve) => curve switch
            {
                BSplineCurve spline => PlaceSpline(spline),
                Circle3d circle => new Circle3d(PlaceFrame(circle.Frame), circle.Radius * Scale),
                Ellipse3d ellipse => new Ellipse3d(PlaceFrame(ellipse.Frame), ellipse.XRadius * Scale, ellipse.YRadius * Scale),
                _ => throw new NotSupportedException("The CADIR curve has no supported placed form."),
            };

            internal ISurface3d Place(ISurface3d surface) => surface switch
            {
                PlanarSurface3d plane => new PlanarSurface3d(Transform.Transform(plane.Origin),
                    Direction(plane.AxisU), Direction(plane.AxisV)),
                BSplineSurface spline => spline.Transform(Transform),
                CylinderSurface3d cylinder => new CylinderSurface3d(PlaceFrame(cylinder.Frame), cylinder.Radius * Scale),
                ConeSurface3d cone => new ConeSurface3d(PlaceFrame(cone.Frame), cone.RadiusAtOrigin * Scale, cone.HalfAngleRadians),
                SphereSurface3d sphere => new SphereSurface3d(PlaceFrame(sphere.Frame), sphere.Radius * Scale),
                TorusSurface3d torus => new TorusSurface3d(PlaceFrame(torus.Frame), torus.MajorRadius * Scale, torus.MinorRadius * Scale,
                    torus.TubeStartRadians),
                _ => throw new NotSupportedException("The CADIR surface has no supported placed form."),
            };

            private Vector3d Direction(Vector3d vector) => Transform.Transform(vector).Divide(Scale);

            private Frame3d PlaceFrame(Frame3d frame) =>
                Frame3d.TryCreate(Transform.Transform(frame.Origin), Direction(frame.XAxis), Direction(frame.YAxis), out var placed) ?
                    placed : throw new ArithmeticException("A CADIR carrier placement produced an unrepresentable frame.");

            private BSplineCurve PlaceSpline(BSplineCurve spline)
            {
                var controls = spline.ControlPoints;
                var points = new Point3d[controls.Length];
                for (var i = 0; i < points.Length; i++)
                {
                    points[i] = Transform.Transform(controls[i]);
                    if (!points[i].IsFinite)
                        throw new ArithmeticException("A CADIR carrier placement produced a nonfinite control point.");
                }
                return BSplineCurve.CreateUnclamped(spline.Degree, points, spline.Knots, spline.Weights);
            }
        }

        private static CarrierPlacement ReadCarrierPlacement(JsonElement geometry, int depth)
        {
            if (depth >= MaximumPlacements)
                throw new NotSupportedException("The CADIR carrier exceeds the maximum placement depth.");
            if (ReadArray(geometry, "transform") is not [var rowX, var rowY, var rowZ])
                throw new JsonException("The CADIR carrier placement requires three affine rows.");
            var x = ReadRow(rowX);
            var y = ReadRow(rowY);
            var z = ReadRow(rowZ);
            var first = new Vector3d(x[0], y[0], z[0]);
            var second = new Vector3d(x[1], y[1], z[1]);
            var third = new Vector3d(x[2], y[2], z[2]);
            var scale = first.Length;
            if (!(scale > 0 && double.IsFinite(scale)))
                throw new NotSupportedException("The CADIR carrier placement requires a positive uniform scale.");
            var nx = first.Divide(scale);
            var ny = second.Divide(scale);
            var nz = third.Divide(scale);
            var lengthError = Math.Max(Math.Abs(ny.Length - 1), Math.Abs(nz.Length - 1));
            var dotError = Math.Max(Math.Abs(nx.Dot(ny)), Math.Max(Math.Abs(nx.Dot(nz)), Math.Abs(ny.Dot(nz))));
            var uneven = Math.Max(lengthError, dotError);
            if (!(uneven <= SimilarityTolerance))
                throw new NotSupportedException("The CADIR carrier placement shears or scales unevenly.");
            if (!(nx.Cross(ny).Dot(nz) > 0))
                throw new NotSupportedException("The CADIR carrier placement mirrors its basis.");

            // This rate bounds the frame replacement and evaluation error per unit of model-space reach.
            var slack = 32 * uneven + SimilarityTolerance;
            return new(new(new(x[3], y[3], z[3]), first, second, third), scale, slack);

            static double[] ReadRow(JsonElement row) =>
                row.ValueKind == JsonValueKind.Array && row.GetArrayLength() == 4 ? [.. row.EnumerateArray().Select(ReadNumber)] :
                    throw new JsonException("A CADIR carrier placement row requires four finite coefficients.");
        }

        private static double CurveReach(ICurve3d curve) => curve switch
        {
            BSplineCurve spline => ControlReach(spline.ControlPoints),
            Circle3d circle => Norm(circle.Center) + circle.Radius,
            Ellipse3d ellipse => Norm(ellipse.Center) + Math.Max(ellipse.XRadius, ellipse.YRadius),
            _ => double.PositiveInfinity,
        };

        private static double SurfaceReach(ISurface3d surface, CarrierFit fit) => surface switch
        {
            PlanarSurface3d plane => fit.Reach + 2 * Norm(plane.Origin),
            BSplineSurface spline => ControlReach(spline.ControlPoints),
            CylinderSurface3d cylinder => fit.Reach + 2 * Norm(cylinder.Frame.Origin) + cylinder.Radius,
            ConeSurface3d cone => fit.Reach + 2 * Norm(cone.Frame.Origin) + cone.RadiusAtOrigin,
            SphereSurface3d sphere => Norm(sphere.Frame.Origin) + sphere.Radius,
            TorusSurface3d torus => Norm(torus.Frame.Origin) + torus.MajorRadius + torus.MinorRadius,
            _ => double.PositiveInfinity,
        };

        private static double ControlReach(ReadOnlySpan<Point3d> points)
        {
            var reach = 0d;
            foreach (var point in points)
                reach = Math.Max(reach, Norm(point));
            return reach;
        }

        private static double Norm(Point3d point) => double.Hypot(double.Hypot(point.X, point.Y), point.Z);
    }
}
