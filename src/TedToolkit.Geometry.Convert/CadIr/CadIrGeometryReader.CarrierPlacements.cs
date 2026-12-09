// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts similarity admission in solidcore-cadir/src/geometry.rs.

using System.Text.Json;
using static TedToolkit.Geometry.Record.CadIr.CadIrGeometryModel;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryReader
{
    private static double MeasureDocumentPlacementExtent(JsonElement points, CancellationToken cancellationToken)
    {
        var extent = 0d;
        if (points.ValueKind == JsonValueKind.Undefined)
            return extent;
        try
        {
            foreach (var row in points.EnumerateArray())
            {
                cancellationToken.ThrowIfCancellationRequested();
                var p = ReadCoordinate(row, "position");
                // Model::of uses Vec3::length on every authored point, including other bodies and
                // unreferenced points. Keep its direct square-sum rounding for this placement gate.
                extent = Math.Max(extent, Math.Sqrt(p.X * p.X + p.Y * p.Y + p.Z * p.Z));
            }
        }
        catch (JsonException)
        {
            // A malformed unused point prevents proving a document extent. Independent
            // carriers still use their own reach, and ReadVertex validates any referenced point.
            return double.PositiveInfinity;
        }
        return extent;
    }

    private sealed partial class RegionAssembly
    {
        private const int MaximumPlacements = 16;
        private const double MachineEpsilon = 2.220446049250313e-16;
        private const double SimilarityTolerance = 64 * MachineEpsilon;

        private readonly record struct CurveCarrier(ICurve3d Curve, ParameterInterval Interval, double Deviation, double Roundoff,
            NativeLineBasis? NativeLine = null, Point3d? NativeOpenConicOrigin = null);

        // The represented unit step is for SolidCore's placement proof. The bounded edge
        // retains its own spline controls and intrinsic parameter interval.
        private readonly record struct NativeLineBasis(Point3d Start, Point3d End)
        {
            internal NativeLineBasis Place(Transform3d transform)
            {
                var start = MapNativePoint(transform, Start);
                var step = MapNativeVector(transform, End.OffsetFrom(Start));
                return new(start, new(start.X + step.X, start.Y + step.Y, start.Z + step.Z));
            }

            internal (double Reach, double DirectionRoundoff) Measure(double extent)
            {
                var from = NativeLength(Start.OffsetFrom(default));
                var to = NativeLength(End.OffsetFrom(default));
                var direction = NativeLength(End.OffsetFrom(Start));
                var off = 2 * MachineEpsilon * to;
                var rounding = direction > off ? off * (extent + from) / (direction - off) : double.PositiveInfinity;
                return (extent + Math.Max(from, to), rounding);
            }
        }

        private static Point3d MapNativePoint(Transform3d transform, Point3d point)
        {
            // The pinned row products are summed before adding translation.
            var mapped = MapNativeVector(transform, point.OffsetFrom(default));
            var origin = transform.Origin;
            return new(mapped.X + origin.X, mapped.Y + origin.Y, mapped.Z + origin.Z);
        }

        private static Vector3d MapNativeVector(Transform3d transform, Vector3d vector)
        {
            var x = transform.XAxis;
            var y = transform.YAxis;
            var z = transform.ZAxis;
            return new(x.X * vector.X + y.X * vector.Y + z.X * vector.Z,
                x.Y * vector.X + y.Y * vector.Y + z.Y * vector.Z,
                x.Z * vector.X + y.Z * vector.Y + z.Z * vector.Z);
        }

        private static double NativeLength(Vector3d v) => Math.Sqrt(v.X * v.X + v.Y * v.Y + v.Z * v.Z);

        private CarrierFit PlacementFitFor(string kind, CarrierFit localFit) =>
            kind == "transformed" ? new(model.Tolerance, placementExtent.Value) : localFit;

        private readonly record struct CarrierFit(double Tolerance, double Reach)
        {
            internal CarrierFit Through(CarrierPlacement placement)
            {
                var inverseScale = placement.InverseScaleAllowance;
                return new(Tolerance * inverseScale, (Reach + Tolerance + placement.Move) * inverseScale);
            }
        }

        private readonly record struct CarrierPlacement(Transform3d Transform, double Scale, double Slack)
        {
            internal double Move => Norm(Transform.Origin);
            internal double InverseScaleAllowance => (1 + Slack) / Scale;

            internal double Certify(double reach, double inner, double tolerance, double carrierRoundoff = 0)
            {
                var rounding = Scale * (1 + Slack) * inner + Slack * (reach + Move) + carrierRoundoff;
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
                // A solved horn or spindle is a revolution of its meridian circle.
                PlacedRevolutionSurface3d { Profile: Circle3d circle } revolution when revolution.Placement == Transform3d.Identity =>
                    new PlacedRevolutionSurface3d(Place(circle), Transform.Transform(revolution.AxisOrigin),
                        Direction(revolution.AxisDirection), Transform3d.Identity, revolution.ProfileParameterFirst),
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
            PlanarSurface3d plane => fit.Reach + Norm(plane.Origin),
            BSplineSurface spline => ControlReach(spline.ControlPoints),
            CylinderSurface3d cylinder => fit.Reach + Norm(cylinder.Frame.Origin) + 2 * Math.Abs(cylinder.Radius),
            ConeSurface3d cone => fit.Reach + Norm(cone.Frame.Origin) + 2 * Math.Abs(cone.RadiusAtOrigin),
            SphereSurface3d sphere => Norm(sphere.Frame.Origin) + sphere.Radius,
            TorusSurface3d torus => Norm(torus.Frame.Origin) + torus.MajorRadius + torus.MinorRadius,
            // Rotation preserves distance to the axis point. The triangle inequality supplies the same reach as SolidCore.
            PlacedRevolutionSurface3d { Profile: Circle3d circle } revolution when revolution.Placement == Transform3d.Identity =>
                2 * Norm(revolution.AxisOrigin) + CurveReach(circle),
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
